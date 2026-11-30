# compare.gp - boucle ouverte vs boucle fermee face a un freinage
# donnees : bo.csv (motor_pid -o) et bf.csv (motor_pid)
# usage   : gnuplot compare.gp        -> comparaison.png
if (!exists("bo")) bo = 'bo.csv'
if (!exists("bf")) bf = 'bf.csv'

set terminal pngcairo size 1400,900 font "Sans,10"
set output 'comparaison.png'
set datafile commentschars "#"
vit(T) = (T > 0 && T < 200000) ? 1e6 / T : 0     # vitesse = frequence du codeur (Hz)

# memes echelles pour les deux essais
stats bo using (vit($4)) name "A" nooutput
stats bf using (vit($4)) name "B" nooutput
stats bo using (vit($3)) name "C" nooutput
stats bf using (vit($3)) name "D" nooutput
vmax = A_max; if (B_max > vmax) vmax = B_max; if (C_max > vmax) vmax = C_max; if (D_max > vmax) vmax = D_max
vmax = vmax * 1.15

set multiplot layout 2,2 title "Freinage manuel de la poulie : boucle ouverte (gauche) et boucle fermée PID temps réel (droite)" font ",13"
set grid
set xlabel "temps (s)"

set title "BOUCLE OUVERTE : vitesse"
set ylabel "vitesse (Hz codeur)"
set yrange [0:vmax]
set key bottom right
plot bo using ($1/1000):(vit($3)) with lines lw 2 lc rgb "#2166ac" title "consigne", \
     bo using ($1/1000):(vit($4)) with lines lw 2 lc rgb "#d62728" title "mesure"

set title "BOUCLE FERMÉE (PID) : vitesse"
plot bf using ($1/1000):(vit($3)) with lines lw 2 lc rgb "#2166ac" title "consigne", \
     bf using ($1/1000):(vit($4)) with lines lw 2 lc rgb "#d62728" title "mesure"

set title "BOUCLE OUVERTE : commande (fixe, ne réagit pas au freinage)"
set ylabel "rapport cyclique (%)"
set yrange [0:105]
plot bo using ($1/1000):($7/1e5) with lines lw 2 lc rgb "#1b7837" title "duty P9\\_14"

set title "BOUCLE FERMÉE (PID) : commande (monte pour compenser le freinage)"
plot bf using ($1/1000):($7/1e5) with lines lw 2 lc rgb "#1b7837" title "duty P9\\_14"
unset multiplot
