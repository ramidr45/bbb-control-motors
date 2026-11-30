#!/bin/bash
# etape0_diag.sh - etat de la carte avant de commencer (ne modifie rien)
# Usage : ./etape0_diag.sh      puis copier toute la sortie
echo "== noyau";            uname -r; uname -v
echo "== en-tetes noyau";   ls -d /lib/modules/$(uname -r)/build 2>&1
echo "== outils";           for t in gcc make dtc; do printf "%-5s " $t; command -v $t || echo "ABSENT"; done
echo "== dossier overlays"; ls -d /boot/dtbs/$(uname -r)/overlays 2>&1
echo "== device tree de base"; tr -d '\0' < /proc/device-tree/chosen/base_dtb 2>/dev/null; echo
echo "== overlays charges"; ls /proc/device-tree/chosen/overlays/ 2>&1
echo "== uEnv.txt (overlays)"; grep -n "overlay\|cape_universal\|uname_r" /boot/uEnv.txt 2>&1
echo "== noeud SpeedM";     ls /proc/device-tree/SpeedM_device 2>&1
echo "== module";           lsmod | grep -i speed || echo "speed_measure non charge"
echo "== PWM EHRPWM1";      for c in /sys/class/pwm/pwmchip*; do readlink -f "$c" | grep -q 48302200 && echo "$c"; done
