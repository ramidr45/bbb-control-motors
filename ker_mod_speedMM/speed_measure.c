#include <linux/module.h>
#include <linux/version.h>
#include <linux/platform_device.h> // Nécessaire pour le nouveau paradigme
#include <linux/gpio/consumer.h>   // Nouveau standard (gpiod)
#include <linux/interrupt.h>
#include <linux/proc_fs.h>
#include <linux/ktime.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/of.h>

/*
 * Mesure de la periode du codeur sur P9_11.
 *
 * /proc/SpeedM_dev renvoie une ligne : "DT HT"
 *   DT : periode en ns entre deux fronts montants (comme avant, en 1er,
 *        donc un programme qui lit un seul nombre fonctionne toujours)
 *   HT : duree de l'etat haut en ns (front montant -> front descendant),
 *        ajoutee pour valider le module avec la PWM de P9_14 :
 *        rapport cyclique = HT / DT.
 *
 * Corrections par rapport a la version fournie : voir les commentaires "CORRIGE".
 */

/* --- VARIABLES GLOBALES --- */
static struct gpio_desc *desc_in, *desc_out;
static int irq_num;
static u64 T1 = 0, DT = 0, HT = 0;
static DEFINE_RAW_SPINLOCK(sm_lock);	/* CORRIGE : u64 lu en 2 fois sur ARM 32 bits */

/* --- HANDLER D'INTERRUPTION --- */
static irqreturn_t SpeedM_handler(int irq, void *dev_id) {
    u64 tme = ktime_get_ns();
    int level = gpiod_get_value(desc_in);	/* 1 : front montant, 0 : descendant */
    unsigned long flags;

    raw_spin_lock_irqsave(&sm_lock, flags);
    if (level) {
        if (T1)				/* CORRIGE : pas de DT absurde au 1er front */
            DT = tme - T1;
        T1 = tme;
        // toggle la sortie
        gpiod_set_value(desc_out, !gpiod_get_value(desc_out));
    } else if (T1) {
        HT = tme - T1;
    }
    raw_spin_unlock_irqrestore(&sm_lock, flags);
    return IRQ_HANDLED;
}

/* --- INTERFACE PROC --- */
static ssize_t myread(struct file *file, char __user *ubuf, size_t count, loff_t *ppos) {
    char buf[64];
    int len;
    u64 dt, ht, since, now = ktime_get_ns();
    unsigned long flags;

    if (*ppos > 0) return 0;

    raw_spin_lock_irqsave(&sm_lock, flags);
    dt = DT;
    ht = HT;
    since = T1 ? now - T1 : 0;
    raw_spin_unlock_irqrestore(&sm_lock, flags);

    /*
     * CORRIGE : si le moteur s'arrete, il n'y a plus de fronts et DT
     * gardait sa derniere valeur (le moteur semblait encore tourner).
     * La vraie periode est au moins le temps ecoule depuis le dernier front.
     */
    if (since > dt) {
        dt = since;
        ht = gpiod_get_value(desc_in) ? since : 0;	/* signal fige a 1 ou a 0 */
    }

    len = snprintf(buf, sizeof(buf), "%llu %llu\n", dt, ht);
    if (len > count) return -EINVAL;
    if (copy_to_user(ubuf, buf, len)) return -EFAULT;
    *ppos += len;
    return len;
}

static const struct proc_ops myops = { .proc_read = myread };

/* --- FONCTION PROBE --- */
/* Elle est appelée par le noyau quand le Device Tree correspond au module */
static int SpeedM_probe(struct platform_device *pdev) {
    struct device *dev = &pdev->dev;
    int ret;
    pr_info("SpeedM_meas: Le noyau a trouve le péripherique, lancement du probe.\n");

    // 1. Récupère les GPIOs définis dans le Device Tree
    // CORRIGE : le noyau ajoute lui-meme "-gpios" : "inputcapture" cherche la
    // propriete "inputcapture-gpios" du .dts (avant : "inputcapture-gpios-gpios").
    desc_in = devm_gpiod_get(dev, "inputcapture", GPIOD_IN);
    desc_out = devm_gpiod_get(dev, "inputcaptureLED", GPIOD_OUT_LOW);

    if (IS_ERR(desc_in) || IS_ERR(desc_out)) {
        pr_err("SpeedM_meas: Impossible de recuperer les GPIOs depuis le Device Tree.\n");
        return -ENODEV;
    }

    // 2. Configuration de l'IRQ
    // CORRIGE : les deux fronts (pour HT) ; IRQF_NO_THREAD pour horodater au plus
    // tot sous PREEMPT_RT ; devm_ : liberee automatiquement au retrait du module.
    irq_num = gpiod_to_irq(desc_in);
    if (irq_num < 0) {
        pr_err("SpeedM_meas: pas d'IRQ pour P9_11.\n");
        return irq_num;
    }
    ret = devm_request_irq(dev, irq_num, SpeedM_handler,
                           IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING | IRQF_NO_THREAD,
                           "SpeedM_irq", NULL);
    if (ret) {
        pr_err("SpeedM_meas: Erreur lors de la demande d'IRQ (%d).\n", ret);
        return ret;
    }

    // 3. Création du fichier dans /proc (CORRIGE : 0444 = lisible sans sudo, resultat verifie)
    if (!proc_create("SpeedM_dev", 0444, NULL, &myops)) {
        pr_err("SpeedM_meas: creation de /proc/SpeedM_dev impossible.\n");
        return -ENOMEM;
    }

    pr_info("SpeedM_meas: pret, irq %d, lecture : cat /proc/SpeedM_dev\n", irq_num);
    return 0; // Succès !
}

/* --- FONCTION REMOVE --- */
/* CORRIGE : remove renvoie void depuis le noyau 6.11, int avant */
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 11, 0)
static void SpeedM_remove(struct platform_device *pdev) {
    remove_proc_entry("SpeedM_dev", NULL);	/* IRQ et GPIO : liberees par devm_ */
    pr_info("SpeedM_meas: Nettoyage termine.\n");
}
#else
static int SpeedM_remove(struct platform_device *pdev) {
    remove_proc_entry("SpeedM_dev", NULL);
    pr_info("SpeedM_meas: Nettoyage termine.\n");
    return 0;
}
#endif

/* --- TABLE DE CORRESPONDANCE DEVICE TREE --- */
static const struct of_device_id SpeedM_dt_ids[] = {
    { .compatible = "MP_emb,sm-pulse", }, // Doit être identique au nom dans le .dts
    { }
};
MODULE_DEVICE_TABLE(of, SpeedM_dt_ids);

/* --- DÉFINITION DU PILOTE PLATFORME --- */
static struct platform_driver SpeedM_driver = {
    .probe = SpeedM_probe,
    .remove = SpeedM_remove,
    .driver = {
        .name = "SpeedM_pulse_driver",
        .of_match_table = SpeedM_dt_ids, // Lien avec le Device Tree
    },
};

/* --- MACRO MAGIQUE (Remplace module_init et module_exit) --- */

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Enitstudent");
MODULE_DESCRIPTION("Module de mesure de la vitesse du moteur via GPIO (BeagleBone Black)");
MODULE_VERSION("1.1");
module_platform_driver(SpeedM_driver);
