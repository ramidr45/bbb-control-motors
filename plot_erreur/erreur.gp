# erreur.gp - erreur consigne / mesure du module speed_measure, avec mise a l'echelle et moyennage
# donnees : erreur.dat et moyenne.dat produits par extraire.sh
# usage   : gnuplot erreur.gp        -> erreur.png

set terminal pngcairo size 1200,1000 font "Sans,10"
set output 'erreur.png'

stats 'erreur.dat' using 4 name "E" nooutput
stats 'erreur.dat' using 7 name "T" nooutput
stats 'moyenne.dat' using 5 name "EM" nooutput
emax = (abs(E_min) > abs(E_max)) ? abs(E_min) : abs(E_max)
emmax = (abs(EM_min) > abs(EM_max)) ? abs(EM_min) : abs(EM_max)

set multiplot layout 2,2 title "Module noyau speed\\_measure : PWM P9\\_14 rebouclée sur P9\\_11 (100 Hz, pas de 100 ms)" font ",12"
set grid

# 1. caracteristique mesure = f(consigne), moyennee sur les cycles
set title "Caractéristique moyennée (barres : ±1 écart-type)"
set xlabel "consigne (%)"
set ylabel "mesure moyenne (%)"
set xrange [0:105]; set yrange [0:105]
set key top left
plot x with lines dt 2 lc rgb "#888888" title "idéal : mesure = consigne", \
     'moyenne.dat' using 1:3:4 with yerrorbars pt 7 ps 1 lc rgb "#d62728" title "mesure moyenne"

# 2. erreur moyenne par niveau de consigne
set title sprintf("Erreur moyennée par niveau (max %.2f %% ; brute max %.1f %%)", emmax, emax)
set xlabel "consigne (%)"
set ylabel "erreur moyenne (%)"
set xrange [0:105]; set yrange [-3:3]
set key top right
set boxwidth 4
set style fill solid 0.5
plot 'moyenne.dat' using 1:5 with boxes lc rgb "#d62728" title "erreur moyenne", \
     ''            using 1:5:6 with yerrorbars pt -1 lc rgb "black" title "±1 écart-type", \
     1 with lines dt 2 lc rgb "#555555" title "tolérance ±1 %", -1 with lines dt 2 lc rgb "#555555" notitle

# 3. erreur de rapport cyclique dans le temps + moyenne glissante
set title sprintf("Erreur par pas : moyenne %.2f %%, écart-type %.2f %%", E_mean, E_stddev)
set xlabel "temps (s)"
set ylabel "mesure - consigne (%)"
set autoscale x; set yrange [-3:3]
set key top right
plot 'erreur.dat' using ($1*0.1):4 with impulses lw 2 lc rgb "#f4a582" title "erreur brute", \
     ''           using ($1*0.1):8 with lines lw 2 lc rgb "#b2182b" title "moyenne glissante", \
     1 with lines dt 2 lc rgb "#555555" notitle, -1 with lines dt 2 lc rgb "#555555" notitle

# 4. erreur sur la periode, deja en % de la periode attendue dans erreur.dat
#    (calcul fait par extraire.sh : (DT - 10 ms) / 10 ms * 100)
set title sprintf("Erreur de période relative : moyenne %.2f %%, écart-type %.2f %%", T_mean, T_stddev)
set xlabel "temps (s)"
set ylabel "(DT - 10 ms) / 10 ms (%)"
set autoscale x; set yrange [-3:3]
set key top right
plot 'erreur.dat' using ($1*0.1):7 with impulses lw 2 lc rgb "#a6dba0" title "erreur brute (pas à 100 % exclus)", \
     ''           using ($1*0.1):9 with lines lw 2 lc rgb "#1b7837" title "moyenne glissante", \
     1 with lines dt 2 lc rgb "#555555" title "tolérance ±1 %", -1 with lines dt 2 lc rgb "#555555" notitle

unset multiplot
