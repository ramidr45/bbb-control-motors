/*
 * motor_pid.c - commande de vitesse du moteur DC en boucle fermee (PID)
 * BeagleBone Black, noyau PREEMPT_RT, maquette moteur.
 *
 *   potentiometre (ADC AIN3)      -> periode de consigne Tc (us)  -> inter_lin -> pwmC
 *   module noyau /proc/SpeedM_dev -> periode mesuree     Tm (us)  -> inter_lin -> pwmM
 *   pid_update(pwmC, pwmM, dt)    -> rapport cyclique (ns) -> PWM P9_14 -> L298N -> moteur
 *
 * inter_lin(), pid_update(), kbhit() et KP/KI/KD : bibliotheque du prof (libcustomlib.a).
 * La periode du codeur vient du module noyau speed_measure.ko (seance precedente).
 *
 * Boucle de commande : thread SCHED_FIFO 80, periode 50 ms (clock_nanosleep absolu).
 *
 * Usage : sudo ./motor_pid [options]      'q' pour arreter (PWM coupee)
 *   -a N    canal ADC du potentiometre (defaut 3 = AIN3, P9_38)
 *   -t ms   periode de la boucle (defaut 50)
 *   -d us|ns  unite du dt passe a pid_update (defaut us, voir README)
 *   -D s    duree (defaut 0 = sans fin)
 *   -l f    journal CSV pour gnuplot
 *   -B      ne pas toucher a P9_16 (PWM1B, sens du pont)
 *   -f N    filtrage de la consigne : moyenne de 4 lectures ADC puis filtre
 *           passe-bas de constante N periodes de boucle (defaut 4 = 200 ms ;
 *           -f 1 = pas de filtre)
 *   -o      boucle OUVERTE : duty = inter_lin(consigne), sans PID ni retour de
 *           mesure (la mesure est seulement affichee et journalisee, pour comparer)
 *   -m N    etalonnage : valeur adc lue en butee haute du potentiometre
 *           (defaut 4095). La course reelle [0, N] est ramenee a [0, 4095].
 *   -z N    zone morte : si adc < N, moteur arrete (duty 0). Defaut 100 ;
 *           -z 0 = pas d'arret (vitesse min de la table du prof, duty ~22 %)
 */
#define _GNU_SOURCE
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <limits.h>
#include <dirent.h>
#include <signal.h>
#include <time.h>
#include <sched.h>
#include <stdatomic.h>
#include <sys/mman.h>
#include "customlib.h"

/*
 * Gains du PID (fichier in_main_code_put.txt du prof).
 * Dans libcustomlib.a, KP/KI/KD occupent 8 octets (int64_t) : on les declare
 * donc en int64_t (le fichier du prof indique int32_t, ce qui n'ecrit que la
 * moitie basse de la variable).
 */
extern int64_t KP, KI, KD;

/* plage de vitesse (periode du codeur en us), fichier du prof */
static const int maxS = 47854;	/* vitesse min = periode max */
static const int minS = 11613;	/* vitesse max = periode min */

#ifndef PWM_CLASS_DIR
#define PWM_CLASS_DIR "/sys/class/pwm"
#endif
#ifndef IIO_DIR
#define IIO_DIR "/sys/bus/iio/devices"
#endif
#define PWM_DEV_TAG   "48302200"	/* EHRPWM1 : P9_14 (A) et P9_16 (B) */
#define PWM_PERIOD_NS 10000000		/* 10 ms : y_tab de inter_lin va jusqu'a 1e7 */
#ifndef ENC_PROC
#define ENC_PROC      "/proc/SpeedM_dev"
#endif
#define RT_PRIO       80
#define ADC_MAX       4095

struct sample {
	double t_ms;
	int adc, Tc, Tm;
	long pwmC, pwmM, duty;
	long lat_us, exec_us;
};

#define RING 1024
static struct sample ring[RING];
static atomic_uint r_head, r_tail;
static atomic_int running = 1;
static atomic_int stopped_by_safety;
static volatile sig_atomic_t stop_req;

static int adc_ch = 3, period_ms = 50, dt_in_us = 1, keep_b = 0, filt_n = 4, dead_adc = 100, adc_max = ADC_MAX, open_loop = 0;
static int adc_fd = -1, duty_fd = -1;
static char pwm_dir_a[PATH_MAX], pwm_dir_b[PATH_MAX];
static atomic_long lat_max_us, exec_max_us;

/* ------------------------------ E/S ------------------------------ */
static int write_str(const char *dir, const char *file, const char *val)
{
	char path[PATH_MAX + 32];
	int fd, e;
	ssize_t n;

	snprintf(path, sizeof(path), "%s/%s", dir, file);
	fd = open(path, O_WRONLY | O_CLOEXEC);
	if (fd < 0)
		return -1;
	n = write(fd, val, strlen(val));
	e = errno;
	close(fd);
	errno = e;
	return n < 0 ? -1 : 0;
}

static int read_long(int fd, long long *v)
{
	char buf[64];
	ssize_t n = pread(fd, buf, sizeof(buf) - 1, 0);

	if (n <= 0)
		return -1;
	buf[n] = '\0';
	*v = atoll(buf);
	return 0;
}

static int adc_init(void)
{
	char path[PATH_MAX];

	for (int d = 0; d < 4; d++) {
		snprintf(path, sizeof(path), "%s/iio:device%d/in_voltage%d_raw",
			 IIO_DIR, d, adc_ch);
		adc_fd = open(path, O_RDONLY | O_CLOEXEC);
		if (adc_fd >= 0) {
			printf("ADC  : %s\n", path);
			return 0;
		}
	}
	fprintf(stderr, "ADC  : in_voltage%d_raw introuvable (overlay BB-ADC ?)\n", adc_ch);
	return -1;
}

static int pwm_channel_init(const char *chip, int ch, char *dir, size_t dirsz)
{
	char val[32], path[PATH_MAX + 32];

	snprintf(dir, dirsz, "%.*s/pwm%d", (int)(dirsz - 16), chip, ch);
	if (access(dir, F_OK) != 0) {
		snprintf(val, sizeof(val), "%d", ch);
		if (write_str(chip, "export", val) < 0 && errno != EBUSY)
			return -1;
	}
	snprintf(path, sizeof(path), "%s/duty_cycle", dir);
	for (int i = 0; i < 50 && access(path, W_OK) != 0; i++)
		usleep(20000);
	write_str(dir, "duty_cycle", "0");
	snprintf(val, sizeof(val), "%d", PWM_PERIOD_NS);
	if (write_str(dir, "period", val) < 0)
		return -1;
	write_str(dir, "duty_cycle", "0");
	return write_str(dir, "enable", "1");
}

static int pwm_init(void)
{
	char chip[PATH_MAX + 32] = "", real[PATH_MAX], path[PATH_MAX + 32];
	struct dirent *de;
	DIR *d = opendir(PWM_CLASS_DIR);

	while (d && (de = readdir(d)) != NULL) {
		if (strncmp(de->d_name, "pwmchip", 7) != 0)
			continue;
		snprintf(path, sizeof(path), "%s/%s", PWM_CLASS_DIR, de->d_name);
		if (realpath(path, real) && strstr(real, PWM_DEV_TAG)) {
			snprintf(chip, sizeof(chip), "%s", path);
			break;
		}
	}
	if (d)
		closedir(d);
	if (!chip[0]) {
		fprintf(stderr, "PWM  : EHRPWM1 introuvable (overlay BB-EHRPWM1-P9_14-P9_16 ?)\n");
		return -1;
	}
	if (pwm_channel_init(chip, 0, pwm_dir_a, sizeof(pwm_dir_a)) < 0) {
		perror("PWM  : P9_14");
		return -1;
	}
	/* P9_16 = PWM1B a 0 % : seconde entree du pont a l'etat bas (sens fixe) */
	if (!keep_b && pwm_channel_init(chip, 1, pwm_dir_b, sizeof(pwm_dir_b)) < 0)
		perror("PWM  : P9_16 (on continue)");
	snprintf(path, sizeof(path), "%s/duty_cycle", pwm_dir_a);
	duty_fd = open(path, O_WRONLY | O_CLOEXEC);
	if (duty_fd < 0) {
		perror("PWM  : duty_cycle");
		return -1;
	}
	printf("PWM  : %s (P9_14), periode %d ns%s\n", pwm_dir_a, PWM_PERIOD_NS,
	       keep_b ? "" : ", P9_16 a 0 %");
	return 0;
}

static void pwm_set(long duty)
{
	char buf[24];
	int n = snprintf(buf, sizeof(buf), "%ld", duty);

	if (pwrite(duty_fd, buf, n, 0) < 0) {
		/* pas d'affichage dans le thread temps reel */
	}
}

/* periode du codeur en us, lue dans le module noyau ("DT HT" en ns) */
static int enc_period_us(void)
{
	char buf[64];
	unsigned long long dt = 0, ht = 0;
	int fd = open(ENC_PROC, O_RDONLY | O_CLOEXEC);
	ssize_t n = fd >= 0 ? read(fd, buf, sizeof(buf) - 1) : -1;

	if (fd >= 0)
		close(fd);
	if (n <= 0)
		return -1;
	buf[n] = '\0';
	if (sscanf(buf, "%llu %llu", &dt, &ht) < 1 || dt == 0)
		return INT_MAX;			/* aucun front encore : moteur arrete */
	dt /= 1000;
	return dt > INT_MAX ? INT_MAX : (int)dt;
}

static int clampi(int v, int lo, int hi)
{
	return v < lo ? lo : v > hi ? hi : v;
}

static long long ts_ns(const struct timespec *t)
{
	return (long long)t->tv_sec * 1000000000LL + t->tv_nsec;
}

/* ------------------------ boucle temps reel ------------------------ */
static void *control_thread(void *arg)
{
	struct timespec next, now, t_end, start;
	long long prev_ns = 0, period_ns = (long long)period_ms * 1000000LL;
	long long slow_since = 0;
	int adc_f = -1;

	(void)arg;
	clock_gettime(CLOCK_MONOTONIC, &next);
	start = next;

	while (atomic_load(&running)) {
		next.tv_nsec += period_ns % 1000000000LL;
		next.tv_sec += period_ns / 1000000000LL;
		if (next.tv_nsec >= 1000000000L) {
			next.tv_nsec -= 1000000000L;
			next.tv_sec++;
		}
		clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
		clock_gettime(CLOCK_MONOTONIC, &now);
		long long now_ns = ts_ns(&now);
		long lat = (long)((now_ns - ts_ns(&next)) / 1000);

		/* 1. consigne : formule du prof, adc 0 -> maxS (lent), 4095 -> minS (rapide).
		 *    Le moteur et la PWM bruitent l'ADC : moyenne de 4 lectures, puis
		 *    filtre passe-bas du 1er ordre (constante filt_n periodes). */
		long long a = 0, sum = 0;
		int nread = 0;
		for (int i = 0; i < 4; i++)
			if (read_long(adc_fd, &a) == 0) {
				sum += a;
				nread++;
			}
		int adc_raw = nread ? (int)(sum / nread) : 0;
		if (adc_f < 0)
			adc_f = adc_raw * 16;		/* 1re lecture : pas de transitoire */
		adc_f += (adc_raw * 16 - adc_f) / filt_n;	/* virgule fixe x16 */
		int adc = adc_f / 16;
		/* etalonnage : butee haute reelle (adc_max) -> pleine echelle */
		int adc_s = adc_max != ADC_MAX ? (int)((long)adc * ADC_MAX / adc_max) : adc;
		if (adc_s > ADC_MAX)
			adc_s = ADC_MAX;
		int Tc = (((minS - maxS) * adc_s) >> 12) + maxS;

		/* 2. mesure : periode du codeur par le module noyau */
		int Tm = enc_period_us();

		/* 3. passage en "PWM equivalente" (caracteristique statique) puis PID.
		 *    inter_lin renvoie -1 hors table : on borne la periode avant. */
		long pwmC = inter_lin(clampi(Tc, minS, maxS));
		long pwmM = inter_lin(clampi(Tm < 0 ? maxS : Tm, minS, maxS));
		long long dt_ns = prev_ns ? now_ns - prev_ns : period_ns;
		prev_ns = now_ns;
		/* en zone morte (moteur volontairement arrete), le PID recoit une erreur
		 * nulle : son integrale ne se charge pas pendant l'arret */
		long duty;

		if (open_loop)
			duty = pwmC;	/* boucle ouverte : la table seule, la mesure est ignoree */
		else
			duty = (long)pid_update(pwmC, adc_s < dead_adc ? pwmC : pwmM,
						dt_in_us ? dt_ns / 1000 : dt_ns);

		/* zone morte : potentiometre en butee basse -> arret du moteur.
		 * (la table du prof commence a 2,16 ms = 21,6 % : sans cela le
		 * moteur ne s'arrete jamais). */
		if (adc_s < dead_adc)
			duty = 0;

		/* la bibliotheque borne a 1e8 ns : on borne a la periode PWM */
		if (duty > PWM_PERIOD_NS)
			duty = PWM_PERIOD_NS;
		if (duty < 0)
			duty = 0;

		/* securite : plus de rotation mesuree alors que la PWM est > 90 % pendant 2 s
		 * (capteur debranche, moteur bloque) -> on coupe */
		if (Tm > 3 * maxS && duty > PWM_PERIOD_NS * 9 / 10) {
			if (!slow_since)
				slow_since = now_ns;
			else if (now_ns - slow_since > 2000000000LL) {
				pwm_set(0);
				atomic_store(&stopped_by_safety, 1);
				atomic_store(&running, 0);
				break;
			}
		} else {
			slow_since = 0;
		}

		pwm_set(duty);

		clock_gettime(CLOCK_MONOTONIC, &t_end);
		long exe = (long)((ts_ns(&t_end) - now_ns) / 1000);
		if (lat > atomic_load(&lat_max_us))
			atomic_store(&lat_max_us, lat);
		if (exe > atomic_load(&exec_max_us))
			atomic_store(&exec_max_us, exe);

		unsigned int h = atomic_load(&r_head);
		struct sample *s = &ring[h % RING];

		s->t_ms = (now_ns - ts_ns(&start)) / 1e6;
		s->adc = adc;
		s->Tc = Tc;
		s->Tm = Tm;
		s->pwmC = pwmC;
		s->pwmM = pwmM;
		s->duty = duty;
		s->lat_us = lat;
		s->exec_us = exe;
		atomic_store(&r_head, h + 1);
	}
	return NULL;
}

static void on_signal(int sig)
{
	(void)sig;
	stop_req = 1;
}

int main(int argc, char **argv)
{
	int opt, duration = 0, err;
	const char *log_name = NULL;
	FILE *log = NULL;
	struct sched_param sp = { .sched_priority = RT_PRIO };
	pthread_attr_t a;
	pthread_t th;
	struct timespec t0, t;

	while ((opt = getopt(argc, argv, "a:t:d:D:l:f:z:m:oBh")) != -1) {
		switch (opt) {
		case 'a': adc_ch = atoi(optarg); break;
		case 't': period_ms = atoi(optarg); break;
		case 'd': dt_in_us = strcmp(optarg, "ns") != 0; break;
		case 'D': duration = atoi(optarg); break;
		case 'l': log_name = optarg; break;
		case 'B': keep_b = 1; break;
		case 'f': filt_n = atoi(optarg); break;
		case 'z': dead_adc = atoi(optarg); break;
		case 'm': adc_max = atoi(optarg); break;
		case 'o': open_loop = 1; break;
		default:
			fprintf(stderr, "usage : sudo %s [-a canal_adc] [-t periode_ms] [-d us|ns] "
				"[-D duree_s] [-l journal.csv] [-f filtre] [-z zone_morte] [-m adc_max] [-o] [-B]\n", argv[0]);
			return 1;
		}
	}
	if (adc_ch < 0 || adc_ch > 7 || period_ms < 5 || period_ms > 1000 || filt_n < 1 || adc_max < 50 || adc_max > ADC_MAX) {
		fprintf(stderr, "parametres hors limites\n");
		return 1;
	}

	/* gains du prof (in_main_code_put.txt) */
	KP = 61000;
	KI = 19000;
	KD = 2190;

	signal(SIGINT, on_signal);
	signal(SIGTERM, on_signal);
	if (mlockall(MCL_CURRENT | MCL_FUTURE) < 0)
		perror("mlockall");
	if (access(ENC_PROC, R_OK) != 0) {
		fprintf(stderr, "%s absent : charge le module (sudo insmod speed_measure.ko)\n", ENC_PROC);
		return 1;
	}
	if (adc_init() < 0 || pwm_init() < 0)
		return 1;
	if (log_name) {
		log = fopen(log_name, "w");
		if (!log) {
			perror(log_name);
			return 1;
		}
		fprintf(log, "# t_ms adc Tc_us Tm_us pwmC_ns pwmM_ns duty_ns latence_us exec_us\n");
	}

	pthread_attr_init(&a);
	pthread_attr_setschedpolicy(&a, SCHED_FIFO);
	pthread_attr_setschedparam(&a, &sp);
	pthread_attr_setinheritsched(&a, PTHREAD_EXPLICIT_SCHED);
	err = pthread_create(&th, &a, control_thread, NULL);
	if (err == EPERM) {
		fprintf(stderr, "ATTENTION : SCHED_FIFO refuse (sudo). Boucle NON temps reel.\n");
		err = pthread_create(&th, NULL, control_thread, NULL);
	}
	if (err) {
		fprintf(stderr, "pthread_create : %s\n", strerror(err));
		pwm_set(0);
		return 1;
	}

	if (open_loop)
		printf("BOUCLE OUVERTE : duty = inter_lin(consigne), mesure non utilisee. boucle %d ms.\n",
		       period_ms);
	else
		printf("BOUCLE FERMEE, PID : KP=%lld KI=%lld KD=%lld, boucle %d ms, dt en %s.\n",
		       (long long)KP, (long long)KI, (long long)KD, period_ms, dt_in_us ? "us" : "ns");
	printf("Filtre %d, arret si adc < %d, butee haute adc = %d. Version 5. 'q' pour arreter.\n",
	       filt_n, dead_adc, adc_max);
	clock_gettime(CLOCK_MONOTONIC, &t0);

	while (atomic_load(&running) && !stop_req) {
		struct sample last = { 0 };
		int have = 0;

		/* vide le tampon : journal CSV + derniere valeur pour l'affichage */
		while (atomic_load(&r_tail) != atomic_load(&r_head)) {
			last = ring[atomic_load(&r_tail) % RING];
			have = 1;
			if (log)
				fprintf(log, "%.1f %d %d %d %ld %ld %ld %ld %ld\n", last.t_ms, last.adc,
					last.Tc, last.Tm == INT_MAX ? -1 : last.Tm, last.pwmC, last.pwmM,
					last.duty, last.lat_us, last.exec_us);
			atomic_fetch_add(&r_tail, 1);
		}
		if (have)
			printf("\radc=%4d  consigne T=%5d us  mesure T=%6d us  duty=%5.1f %%  lat max=%3ld us ",
			       last.adc, last.Tc, last.Tm == INT_MAX ? -1 : last.Tm,
			       100.0 * last.duty / PWM_PERIOD_NS, atomic_load(&lat_max_us));
		fflush(stdout);

		if (kbhit() == 'q')		/* kbhit() de la bibliotheque du prof */
			break;
		clock_gettime(CLOCK_MONOTONIC, &t);
		if (duration && t.tv_sec - t0.tv_sec >= duration)
			break;
		usleep(200000);
	}

	atomic_store(&running, 0);
	pthread_join(th, NULL);
	pwm_set(0);
	write_str(pwm_dir_a, "enable", "0");
	if (log)
		fclose(log);

	printf("\n%sArret : PWM coupee. Latence de reveil max %ld us, temps de calcul max %ld us.\n",
	       atomic_load(&stopped_by_safety) ?
	       "ARRET SECURITE : plus de rotation mesuree avec PWM > 90 % pendant 2 s.\n" : "",
	       atomic_load(&lat_max_us), atomic_load(&exec_max_us));
	return 0;
}
