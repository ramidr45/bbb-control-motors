/*
 * pwm_ramp.c - generateur de test pour le module speed_measure.ko
 *
 * Genere sur P9_14 (EHRPWM1A) une PWM dont le rapport cyclique monte
 * de 10 % a 100 % par pas de 10 %, un pas toutes les 100 ms, puis revient
 * a 10 % et recommence. Le signal est reinjecte sur P9_11 (fil + 1 kOhm).
 *
 * A la fin de chaque pas, juste avant de changer la consigne, le thread
 * temps reel lit /proc/SpeedM_dev ("DT HT") : on compare la consigne
 * au rapport cyclique mesure par le module noyau (HT / DT).
 *
 * Usage : sudo ./pwm_ramp [-f freq_Hz] [-s pas_ms] [-n cycles]
 *         defaut : 100 Hz (periode 10 ms, comme le codeur), 100 ms, 5 cycles (0 = sans fin, 'q' pour arreter)
 */
#define _GNU_SOURCE
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <limits.h>
#include <dirent.h>
#include <signal.h>
#include <termios.h>
#include <time.h>
#include <sched.h>
#include <stdatomic.h>
#include <sys/mman.h>
#include <sys/select.h>

#define PWM_CLASS_DIR "/sys/class/pwm"
#define PWM_DEV_TAG   "48302200"	/* EHRPWM1 -> P9_14 / P9_16 */
#define PWM_CHANNEL   0			/* 0 = PWM1A = P9_14 */
#define ENC_PROC      "/proc/SpeedM_dev"
#define DUTY_MIN      10
#define DUTY_MAX      100
#define DUTY_STEP     10
#define RT_PRIO       80
#define TOL_PM        10		/* tolerance de validation : 1,0 % */

struct sample {
	int cycle, consigne;		/* consigne en %                  */
	long duty_pm;			/* duty mesure (pour mille), -1 = pas de module */
	long freq_mhz;			/* frequence mesuree (mHz)        */
	unsigned long long dt_ns, ht_ns;	/* valeurs brutes du module */
};

#define RING 256
static struct sample ring[RING];
static atomic_uint r_head, r_tail;

static atomic_int running = 1;
static volatile sig_atomic_t stop_req;
static char pwm_dir[PATH_MAX];
static int pwm_fd = -1;
static long period_ns, step_ns;
static int n_cycles = 5;

/* ----------------------------- PWM ------------------------------ */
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

static int pwm_init(void)
{
	char chip[PATH_MAX + 32] = "", real[PATH_MAX], path[PATH_MAX + 32], val[32];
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
		fprintf(stderr, "PWM : EHRPWM1 introuvable (overlay BB-EHRPWM1-P9_14-P9_16 ?)\n");
		return -1;
	}
	snprintf(pwm_dir, sizeof(pwm_dir), "%.*s/pwm%d",
		 (int)(sizeof(pwm_dir) - 16), chip, PWM_CHANNEL);
	if (access(pwm_dir, F_OK) != 0) {
		snprintf(val, sizeof(val), "%d", PWM_CHANNEL);
		if (write_str(chip, "export", val) < 0 && errno != EBUSY) {
			perror("PWM : export");
			return -1;
		}
	}
	snprintf(path, sizeof(path), "%s/duty_cycle", pwm_dir);
	for (int i = 0; i < 50 && access(path, W_OK) != 0; i++)
		usleep(20000);

	write_str(pwm_dir, "duty_cycle", "0");
	snprintf(val, sizeof(val), "%ld", period_ns);
	if (write_str(pwm_dir, "period", val) < 0) {
		perror("PWM : period");
		return -1;
	}
	if (write_str(pwm_dir, "enable", "1") < 0) {
		perror("PWM : enable");
		return -1;
	}
	pwm_fd = open(path, O_WRONLY | O_CLOEXEC);
	if (pwm_fd < 0) {
		perror("PWM : duty_cycle");
		return -1;
	}
	return 0;
}

static void pwm_set_percent(int pct)
{
	char buf[24];
	int n = snprintf(buf, sizeof(buf), "%ld", period_ns / 100 * pct);

	if (pwrite(pwm_fd, buf, n, 0) < 0) {
		/* pas d'affichage dans le thread temps reel */
	}
}

/* ---------------------- lecture du module ----------------------- */
static void enc_read(struct sample *s)
{
	char buf[128];
	int fd = open(ENC_PROC, O_RDONLY | O_CLOEXEC);
	ssize_t n = fd >= 0 ? read(fd, buf, sizeof(buf) - 1) : -1;

	if (fd >= 0)
		close(fd);
	s->duty_pm = -1;
	if (n <= 0)
		return;
	buf[n] = '\0';
	if (sscanf(buf, "%llu %llu", &s->dt_ns, &s->ht_ns) != 2 || s->dt_ns == 0)
		return;
	s->duty_pm = (long)((s->ht_ns * 1000 + s->dt_ns / 2) / s->dt_ns);
	if (s->duty_pm > 1000)
		s->duty_pm = 1000;
	s->freq_mhz = (long)((1000000000000ULL + s->dt_ns / 2) / s->dt_ns);
}

/* -------------------- thread temps reel ------------------------- */
static void ts_add(struct timespec *t, long ns)
{
	t->tv_nsec += ns;
	while (t->tv_nsec >= 1000000000L) {
		t->tv_nsec -= 1000000000L;
		t->tv_sec++;
	}
}

static void *ramp_thread(void *arg)
{
	struct timespec next;
	int duty = DUTY_MIN, cycle = 1;

	(void)arg;
	clock_gettime(CLOCK_MONOTONIC, &next);
	pwm_set_percent(duty);

	while (atomic_load(&running)) {
		ts_add(&next, step_ns);
		clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);

		/* fin du pas : mesure du module, puis consigne suivante */
		unsigned int h = atomic_load(&r_head);
		struct sample *s = &ring[h % RING];

		memset(s, 0, sizeof(*s));
		s->cycle = cycle;
		s->consigne = duty;
		enc_read(s);
		atomic_store(&r_head, h + 1);

		duty += DUTY_STEP;
		if (duty > DUTY_MAX) {
			duty = DUTY_MIN;
			if (++cycle > n_cycles && n_cycles) {
				atomic_store(&running, 0);
				break;
			}
		}
		pwm_set_percent(duty);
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
	int freq = 100, step_ms = 100, opt, tty = isatty(STDIN_FILENO), err;
	long max_err = 0, n_ok = 0, n_tot = 0;
	struct termios tio_old, tio_new;
	struct sched_param sp = { .sched_priority = RT_PRIO };
	pthread_attr_t a;
	pthread_t th;

	while ((opt = getopt(argc, argv, "f:s:n:h")) != -1) {
		switch (opt) {
		case 'f': freq = atoi(optarg); break;
		case 's': step_ms = atoi(optarg); break;
		case 'n': n_cycles = atoi(optarg); break;
		default:
			fprintf(stderr, "usage : %s [-f freq_Hz] [-s pas_ms] [-n cycles (0 = sans fin)]\n",
				argv[0]);
			return 1;
		}
	}
	if (freq < 10 || freq > 100000 || step_ms < 10 || n_cycles < 0) {
		fprintf(stderr, "parametres hors limites\n");
		return 1;
	}
	period_ns = 1000000000L / freq;
	step_ns = step_ms * 1000000L;

	signal(SIGINT, on_signal);
	signal(SIGTERM, on_signal);
	if (mlockall(MCL_CURRENT | MCL_FUTURE) < 0)
		perror("mlockall");
	if (pwm_init() < 0)
		return 1;
	if (access(ENC_PROC, R_OK) != 0)
		fprintf(stderr, "ATTENTION : %s absent, module speed_measure non charge ?\n", ENC_PROC);

	pthread_attr_init(&a);
	pthread_attr_setschedpolicy(&a, SCHED_FIFO);
	pthread_attr_setschedparam(&a, &sp);
	pthread_attr_setinheritsched(&a, PTHREAD_EXPLICIT_SCHED);
	err = pthread_create(&th, &a, ramp_thread, NULL);
	if (err == EPERM) {
		fprintf(stderr, "ATTENTION : SCHED_FIFO refuse (sudo). Thread NON temps reel.\n");
		err = pthread_create(&th, NULL, ramp_thread, NULL);
	}
	if (err) {
		fprintf(stderr, "pthread_create : %s\n", strerror(err));
		return 1;
	}

	printf("PWM P9_14 : %d Hz, pas de %d %% toutes les %d ms, %d cycle(s)%s\n",
	       freq, DUTY_STEP, step_ms, n_cycles, n_cycles ? "" : " (sans fin, 'q' pour arreter)");
	printf("cycle  consigne   mesure   frequence      DT (ns)      HT (ns)   ecart\n");

	if (tty) {
		tcgetattr(STDIN_FILENO, &tio_old);
		tio_new = tio_old;
		tio_new.c_lflag &= ~(ICANON | ECHO);
		tcsetattr(STDIN_FILENO, TCSANOW, &tio_new);
	}

	for (;;) {
		/* affichage des mesures produites par le thread temps reel */
		while (atomic_load(&r_tail) != atomic_load(&r_head)) {
			struct sample *s = &ring[atomic_load(&r_tail) % RING];

			if (s->duty_pm < 0) {
				printf("%5d  %6d %%   (module absent)\n", s->cycle, s->consigne);
			} else {
				long e = labs(s->duty_pm - s->consigne * 10);

				n_tot++;
				if (e <= TOL_PM)
					n_ok++;
				if (e > max_err)
					max_err = e;
				printf("%5d  %6d %%  %5ld.%ld %%  %6ld.%03ld Hz  %11llu  %11llu  %3ld.%ld %%%s\n",
				       s->cycle, s->consigne, s->duty_pm / 10, s->duty_pm % 10,
				       s->freq_mhz / 1000, s->freq_mhz % 1000, s->dt_ns, s->ht_ns,
				       e / 10, e % 10, s->ht_ns == s->dt_ns ? "  (signal fige a 1)" : "");
			}
			atomic_fetch_add(&r_tail, 1);
		}
		fflush(stdout);
		if (!atomic_load(&running) || stop_req)
			break;

		struct timeval tv = { 0, 50000 };
		fd_set rfds;

		FD_ZERO(&rfds);
		if (tty)
			FD_SET(STDIN_FILENO, &rfds);
		if (select(STDIN_FILENO + 1, &rfds, NULL, NULL, &tv) > 0) {
			char ch;

			if (read(STDIN_FILENO, &ch, 1) == 1 && (ch == 'q' || ch == 'Q'))
				break;
		}
	}

	atomic_store(&running, 0);
	pthread_join(th, NULL);
	pwm_set_percent(0);
	write_str(pwm_dir, "enable", "0");
	if (tty)
		tcsetattr(STDIN_FILENO, TCSANOW, &tio_old);

	if (n_tot)
		printf("\nBilan : %ld/%ld pas a moins de %d.%d %% de la consigne, ecart max %ld.%ld %% -> %s\n",
		       n_ok, n_tot, TOL_PM / 10, TOL_PM % 10, max_err / 10, max_err % 10,
		       n_ok == n_tot ? "MODULE VALIDE" : "a verifier");
	return 0;
}
