# Séance « Kernel module » : acquisition du codeur sur P9_11 (BeagleBone Black)

## Objectif

Construire un **module noyau** qui mesure le signal d'un codeur incrémental sur **P9_11**, puis le valider sans moteur : une **PWM générée sur P9_14** (rapport cyclique de 10 % à 100 %, +10 % toutes les 100 ms, puis retour à 10 %) est rebouclée par un fil sur P9_11. Si le module mesure exactement la PWM générée, il est validé.

Les trois points de la séance :

| Point | Rôle | Fichier |
|---|---|---|
| Device tree | déclare au noyau P9_11 (entrée), P8_10 (sortie) et le périphérique `MP_emb,sm-pulse` | `ker_mod_speedMM/SpeedMmeas.dts` |
| H. files | en-têtes du noyau de la carte, nécessaires pour compiler un module **sur la carte** | paquet `linux-headers-$(uname -r)` |
| Compile (Makefile) | le Makefile appelle celui du noyau et produit `speed_measure.ko` | `ker_mod_speedMM/Makefile` |

Carte testée : Debian 13 Trixie, noyau `6.12.109-bone-rt-r72` (PREEMPT_RT).

## Contenu

```
seance_kernel_module/
├── ker_mod_speedMM/         module noyau + overlay device tree
│   ├── speed_measure.c
│   ├── SpeedMmeas.dts
│   └── Makefile
├── test_pwm/                générateur de rampe PWM sur P9_14 + comparaison avec le module
│   ├── pwm_ramp.c
│   └── Makefile
├── plot_erreur/             tracé gnuplot de l'erreur consigne / mesure (sur le PC)
│   ├── extraire.sh
│   ├── erreur.gp
│   ├── mesure_exemple.txt
│   └── exemple_erreur.png
├── cyclictest/              mesure de latence de la carte (3 conditions) + tracé gnuplot
│   ├── cyclic_mesures.sh
│   └── cyclictest.gp
├── moteur_pid/              régulation PID du moteur sur la maquette (libcustomlib.a du prof)
│   ├── motor_pid.c
│   ├── Makefile
│   ├── motor.gp
│   └── customlib/
├── etape0_diag.sh           état de la carte avant de commencer (ne modifie rien)
└── demo.sh                  démonstration en boucle temps réel
```

## Brochage

| Broche | Signal | Rôle |
|---|---|---|
| P9_14 | EHRPWM1A (mode 6) | sortie PWM (overlay `BB-EHRPWM1-P9_14-P9_16`) |
| P9_11 | gpio0_30 (pad 0x870, mode 7) | entrée du module : interruption sur chaque front |
| P8_10 | gpio2_4 (pad 0x898, mode 7) | sortie basculée à chaque front montant (latence à l'oscilloscope) |
| P9_1 / P9_2 | GND | masse |

**Câblage du test** : un fil entre P9_14 et P9_11 (carte éteinte). Sur le connecteur P9, en partant de la prise 5 V : P9_11 est la 6ᵉ paire (rangée impaire), P9_14 la 7ᵉ paire (rangée paire). Attention aux paires 2 et 3 (3,3 V et 5 V). Sur la maquette moteur, retirer d'abord la carte d'interface.

## Ce qui a été corrigé dans le code fourni

1. **Noms des GPIO** : le noyau ajoute lui-même `-gpios` au nom passé à `devm_gpiod_get()`. `"inputcapture"` cherche donc la propriété `inputcapture-gpios` du `.dts`. Dans la première version (`gpios-in`, `"inputcapture-gpios"`), le probe échouait toujours.
2. **Pinmux** : ajouté dans l'overlay (P9_11 entrée pull-down `0x27`, P8_10 sortie `0x0f`).
3. **Mesure de l'état haut** : `/proc/SpeedM_dev` renvoie `DT HT` (ns). `DT` = période (montant → montant), `HT` = état haut (montant → descendant), rapport cyclique = HT / DT. Sans `HT`, la rampe de rapport cyclique serait invisible, puisque la période de la PWM ne change pas.
4. **Moteur arrêté** : sans fronts, `DT` vaut au moins le temps écoulé depuis le dernier front, au lieu de rester figé.
5. **Robustesse** : premier `DT` non aberrant, verrou sur la lecture 64 bits (ARM 32 bits), IRQ en `IRQF_NO_THREAD` (horodatage au plus tôt sous PREEMPT_RT), ressources `devm_`, `remove` compatible avant et après le noyau 6.11.

## Procédure

### A. Une seule fois

**0. Diagnostic** (carte) :

```bash
cd ~/seance_kernel_module && ./etape0_diag.sh
```

**1. En-têtes du noyau.** La carte n'a pas Internet par USB : on télécharge le paquet sur le PC et on l'installe sur la carte (compilation native, pas de compilation croisée).

```bash
# PC
wget https://rcn-ee.com/repos/debian-trixie-armhf/pool/main/l/linux-upstream/linux-headers-6.12.109-bone-rt-r72_1trixie_armhf.deb
scp linux-headers-6.12.109-bone-rt-r72_1trixie_armhf.deb debian@192.168.7.2:~
# carte (dpkg et non apt : apt ne peut pas lire /home/debian)
sudo dpkg -i ~/linux-headers-6.12.109-bone-rt-r72_1trixie_armhf.deb
ls -d /lib/modules/$(uname -r)/build
```

Adapter le nom du paquet à `uname -r` si le noyau est différent.

**2. Device tree** (carte) :

```bash
cd ~/seance_kernel_module/ker_mod_speedMM
make dtbo
sudo cp SpeedMmeas.dtbo /boot/dtbs/$(uname -r)/overlays/
sudo cp /boot/uEnv.txt /boot/uEnv.txt.sauvegarde
sudo sed -i 's|^#uboot_overlay_addr6=<file6>.dtbo|uboot_overlay_addr6=SpeedMmeas.dtbo|' /boot/uEnv.txt
grep -n "addr4\|addr6" /boot/uEnv.txt      # addr4 = PWM, addr6 = SpeedMmeas, sans '#'
sudo reboot
# après redémarrage
ls /proc/device-tree/SpeedM_device
cat /proc/device-tree/chosen/overlays/SpeedMmeas; echo
```

Vérifier que `addr6` est libre dans votre `uEnv.txt` avant le `sed`.

**3. Compilation du module** (carte) :

```bash
cd ~/seance_kernel_module/ker_mod_speedMM && make
cd ../test_pwm && make
```

### B. À chaque démarrage (carte)

```bash
sudo date -s "AAAA-MM-JJ HH:MM"     # pas de pile RTC : sinon make signale "clock skew"
cd ~/seance_kernel_module
lsmod | grep -q speed_measure || sudo insmod ker_mod_speedMM/speed_measure.ko
sudo dmesg | grep -i speedm | tail -2       # "pret, irq ..."
cat /proc/SpeedM_dev                         # "DT HT"
```

### C. Démonstration en boucle (carte)

```bash
~/seance_kernel_module/demo.sh               # 'q' pour arrêter
```

Dans un second terminal SSH : `watch -n0.2 cat /proc/SpeedM_dev`.

### D. Mesure et graphique

```bash
# carte : 10 cycles, sans affichage en direct
cd ~/seance_kernel_module/test_pwm
sudo ./pwm_ramp -n 10 > /tmp/mesure.txt

# PC
sudo apt install gnuplot
cd seance_kernel_module/plot_erreur
scp debian@192.168.7.2:/tmp/mesure.txt .
./extraire.sh mesure.txt 5          # 5 = fenêtre de moyenne glissante
gnuplot erreur.gp
firefox erreur.png
```

`extraire.sh` met les mesures à l'échelle (DT et HT en ms, erreurs de rapport cyclique et de période en %) et produit `erreur.dat` (une ligne par pas, avec moyennes glissantes) et `moyenne.dat` (moyenne et écart-type par niveau de consigne). `erreur.gp` trace quatre graphes : caractéristique moyennée, erreur par niveau, erreur dans le temps, erreur de période relative (en % de 10 ms). Exemple : `plot_erreur/exemple_erreur.png`.

### E. Latence de la carte : cyclictest et histogrammes

```bash
# carte (environ 3 minutes : à vide FIFO 90, sous charge FIFO 90, sous charge sans priorité)
cd ~/seance_kernel_module/cyclictest && ./cyclic_mesures.sh 60

# PC
cd seance_kernel_module/cyclictest
scp debian@192.168.7.2:/tmp/cyc_*.txt .
gnuplot cyclictest.gp
firefox cyclictest.png
```

### F. Régulation PID du moteur sur la maquette

Chaîne : potentiomètre (ADC) → période de consigne `Tc` → `inter_lin` → `pwmC` ; module noyau → période mesurée `Tm` → `inter_lin` → `pwmM` ; `pid_update(pwmC, pwmM, dt)` → rapport cyclique sur P9_14 → L298N. Boucle `SCHED_FIFO` 80 toutes les 50 ms, P9_16 (PWM1B) à 0 %.

```bash
# carte : maquette câblée (carte d'interface en place, plus de fil P9_14 -> P9_11)
cd ~/seance_kernel_module/moteur_pid && make
sudo ./motor_pid -l /tmp/moteur.csv          # 'q' pour arrêter (PWM coupée)
# PC
scp debian@192.168.7.2:/tmp/moteur.csv . && gnuplot -e "f='moteur.csv'" motor.gp && firefox moteur.png
```

Points techniques :
- `libcustomlib.a` n'est pas compilée en `-fPIC` : l'édition de liens se fait en `-no-pie` (déjà dans le Makefile).
- Dans la bibliothèque, `KP`, `KI`, `KD` sont des `int64_t` (8 octets) : ils sont déclarés ainsi dans `motor_pid.c`.
- `inter_lin` renvoie −1 hors de la table (période < 11 613 µs ou > 47 854 µs) : la période est bornée avant l'appel.
- `pid_update` borne sa sortie à 1e8 ns, au-dessus de la période PWM (1e7 ns) : la sortie est bornée à 1e7.
- Unité de `dt` : en simulation (modèle du 1er ordre, τ = 300 ms), `dt` en ns donne une oscillation en tout-ou-rien ; `dt` en µs converge en environ 1 s. Défaut : µs (option `-d ns` pour essayer l'autre).
- Sécurité : si aucune rotation n'est mesurée alors que la PWM dépasse 90 % pendant 2 s, la PWM est coupée.
- Canal ADC du potentiomètre : option `-a` (3 par défaut). Vérifier avec `watch -n0.3 'grep . /sys/bus/iio/devices/iio:device0/in_voltage[35]_raw'`.

## Résultats obtenus

### Latence de la carte : cyclictest (60 000 réveils à 1 ms)

| Condition | Priorité | Min | Moy. | Max |
|---|---|---|---|---|
| À vide | FIFO 90 | 12 µs | 14 µs | **88 µs** |
| Sous charge (hackbench + yes) | FIFO 90 | 13 µs | 39 µs | **100 µs** |
| Sous charge (hackbench + yes) | normale (SCHED_OTHER) | 58 µs | 156 µs | **5 167 µs** |

Commandes : `sudo cyclictest -m -t1 -p90 -i1000 -D60 -q` (sans `-p90` pour la dernière ligne), charge : `hackbench -l 100000 & yes > /dev/null &`. Installation hors ligne : paquets `rt-tests` et `libnuma1` (armhf) téléchargés sur le PC depuis `deb.debian.org/debian/pool/main`, puis `sudo dpkg -i`.

- Avec PREEMPT_RT et une priorité FIFO, le pire cas reste borné (88 → 100 µs) même processeur saturé.
- Sans priorité temps réel, sur le même noyau et sous la même charge, le pire cas atteint 5,2 ms, soit environ 50 fois plus, et une partie des réveils est perdue (58 388 cycles au lieu de 60 000).

### Validation du module (PWM P9_14 rebouclée sur P9_11, 100 Hz)

- **Fonctionnement** : la mesure suit chaque pas de la consigne, cycle après cycle. `DT` ≈ 10 ms (100 Hz) quelle que soit la consigne, et l'arrêt est détecté à 100 % (plus de fronts).
- **Avec affichage en direct par SSH** : erreur de période moyenne −50 µs, écart-type 108 µs, pics à environ 190 µs.
- **Sans affichage (sortie dans un fichier, 10 cycles)** : erreur de période moyenne 3 µs, écart-type 62 µs, pics à environ 125 µs (≈ 1,25 % de la période). L'affichage SSH perturbait donc la mesure.
- **Conclusion** : `DT` est la différence de deux horodatages, chacun retardé de 0 à environ 90-100 µs (latence mesurée par cyclictest). Les pics restants du module sont donc la latence propre de la carte : le module n'ajoute pas d'erreur notable. Pour le vrai codeur (période de 11,6 à 48 ms), 120 µs représente 0,25 à 1 %.
- **Priorité 90** sur le thread d'interruption gpio0 : sans effet notable sur les écarts.

## Problèmes rencontrés

| Symptôme | Cause | Solution |
|---|---|---|
| `Temporary failure resolving` (apt) | pas d'Internet sur la carte | télécharger le `.deb` sur le PC, `scp`, `dpkg -i` |
| `Permission denied` avec `apt install ~/x.deb` | l'utilisateur `_apt` ne lit pas `/home/debian` | `sudo dpkg -i` |
| `Clock skew detected` | horloge remise à zéro au démarrage | `sudo date -s ...` |
| `Impossible de recuperer les GPIOs` | overlay non chargé ou noms `-gpios` incohérents | vérifier `/proc/device-tree/SpeedM_device` |
| `scp: stat local ...` | `scp` lancé sur la carte, ou hors du dossier du fichier | `scp` se lance **sur le PC**, depuis le dossier du fichier |
| `erreur.png` vide | `mesure.txt` absent, gnuplot a créé une image vide | refaire l'étape D dans l'ordre |
