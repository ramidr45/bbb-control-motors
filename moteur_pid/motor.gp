# motor.gp - reponse de la regulation PID du moteur
# donnees : journal CSV de motor_pid (option -l), par defaut moteur.csv
# usage   : gnuplot -e "f='moteur.csv'" motor.gp      -> moteur.png
if (!exists("f")) f = 'moteur.csv'

set terminal pngcairo size 1200,950 font "Sans,10"
set output 'moteur.png'
set datafile commentschars "#"

# vitesse = frequence du codeur (Hz) = 1e6 / periode (us) ; -1 = pas encore de mesure
vit(T) = (T > 0 && T < 200000) ? 1e6 / T : 0

stats f using ($8) name "L" nooutput
stats f using ($9) name "X" nooutput

set multiplot layout 3,1 title "Régulation PID du moteur (BeagleBone Black, PREEMPT\\_RT) : consigne par potentiomètre, mesure par le module noyau" font ",12"
set grid
set xlabel "temps (s)"

set title "Vitesse : fréquence du codeur (1 / période)"
set ylabel "vitesse (Hz codeur)"
set key bottom right
plot f using ($1/1000):(vit($3)) with lines lw 2 lc rgb "#2166ac" title "consigne (potentiomètre)", \
     f using ($1/1000):(vit($4)) with lines lw 2 lc rgb "#d62728" title "mesure (module noyau)"

set title "Commande : sortie du PID et caractéristique statique"
set ylabel "rapport cyclique (%)"
set yrange [0:105]
plot f using ($1/1000):($7/1e5) with lines lw 2 lc rgb "#1b7837" title "duty appliqué sur P9\\_14", \
     f using ($1/1000):($5/1e5) with lines dt 2 lc rgb "#2166ac" title "pwmC = inter\\_lin(consigne)", \
     f using ($1/1000):($6/1e5) with lines dt 3 lc rgb "#d62728" title "pwmM = inter\\_lin(mesure)"
set autoscale y

set title sprintf("Temps réel : retard de réveil de la boucle (max %.0f µs) et temps de calcul (max %.0f µs)", L_max, X_max)
set ylabel "µs"
set logscale y
plot f using ($1/1000):($8 > 0 ? $8 : 1) with impulses lc rgb "#762a83" title "retard de réveil", \
     f using ($1/1000):($9 > 0 ? $9 : 1) with points pt 7 ps 0.3 lc rgb "#e08214" title "temps de calcul"
unset multiplot
