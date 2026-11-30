#!/bin/bash
# cyclic_mesures.sh - les 3 mesures cyclictest avec histogramme (a lancer sur la carte)
#   ./cyclic_mesures.sh [duree_s]      (60 s par defaut, donc environ 3 minutes en tout)
# Resultat : /tmp/cyc_vide_rt.txt, /tmp/cyc_charge_rt.txt, /tmp/cyc_charge_normal.txt
D=${1:-60}
H=10000                      # histogramme de 0 a 9999 us (1 case = 1 us)
sudo -v || exit 1            # demande le mot de passe une seule fois, au debut
cd /tmp

echo "1/3 : a vide, SCHED_FIFO 90 ($D s)"
sudo cyclictest -m -t1 -p90 -i1000 -D$D -q -h $H > cyc_vide_rt.txt

echo "    demarrage de la charge (hackbench + yes)"
hackbench -l 100000000 > /dev/null 2>&1 &
yes > /dev/null &
sleep 3

echo "2/3 : sous charge, SCHED_FIFO 90 ($D s)"
sudo cyclictest -m -t1 -p90 -i1000 -D$D -q -h $H > cyc_charge_rt.txt

echo "3/3 : sous charge, ordonnancement normal ($D s)"
sudo cyclictest -m -t1 -i1000 -D$D -q -h $H > cyc_charge_normal.txt

killall hackbench yes 2>/dev/null
echo "    charge arretee"
echo
for f in cyc_vide_rt cyc_charge_rt cyc_charge_normal; do
	printf "%-20s " $f; grep -h "Min Lat\|Avg Lat\|Max Lat" /tmp/$f.txt | tr '\n' ' '; echo
done
