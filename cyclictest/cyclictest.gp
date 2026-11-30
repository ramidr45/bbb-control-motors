# cyclictest.gp - histogrammes de latence cyclictest (3 conditions)
# donnees : cyc_vide_rt.txt, cyc_charge_rt.txt, cyc_charge_normal.txt (cyclictest -h)
# usage   : gnuplot cyclictest.gp      -> cyclictest.png

set terminal pngcairo size 1200,900 font "Sans,10"
set output 'cyclictest.png'

f1 = 'cyc_vide_rt.txt'; f2 = 'cyc_charge_rt.txt'; f3 = 'cyc_charge_normal.txt'

# latence max = plus grande case non vide de l'histogramme
stats f1 using ($2 > 0 ? $1 : 1/0) name "A" nooutput
stats f2 using ($2 > 0 ? $1 : 1/0) name "B" nooutput
stats f3 using ($2 > 0 ? $1 : 1/0) name "C" nooutput
# moyenne ponderee par le nombre de reveils
stats f1 using ($1*$2):2 name "a" nooutput
stats f2 using ($1*$2):2 name "b" nooutput
stats f3 using ($1*$2):2 name "c" nooutput

t1 = sprintf("à vide, FIFO 90 : moy %.0f µs, max %.0f µs", a_sum_x/a_sum_y, A_max)
t2 = sprintf("sous charge, FIFO 90 : moy %.0f µs, max %.0f µs", b_sum_x/b_sum_y, B_max)
t3 = sprintf("sous charge, sans priorité : moy %.0f µs, max %.0f µs", c_sum_x/c_sum_y, C_max)

set multiplot layout 2,1 title "cyclictest sur BeagleBone Black (PREEMPT\\_RT 6.12) : retard de réveil d'un thread périodique de 1 ms" font ",12"
set grid
set logscale y
set ylabel "nombre de réveils"
set yrange [0.8:*]
set style fill transparent solid 0.25 noborder

# 1. zoom sur les deux mesures temps reel (echelle lineaire)
set title "Avec priorité temps réel : la latence reste bornée, même sous charge"
set xlabel "latence (µs)"
set xrange [0:150]
set key top right
plot f1 using 1:2 with fillsteps lc rgb "#2166ac" notitle, \
     f1 using 1:2 with steps lw 2 lc rgb "#2166ac" title t1, \
     f2 using 1:2 with fillsteps lc rgb "#1b7837" notitle, \
     f2 using 1:2 with steps lw 2 lc rgb "#1b7837" title t2

# 2. les trois mesures (echelle logarithmique en latence)
set title "Comparaison avec un thread sans priorité temps réel (même noyau, même charge)"
set logscale x
set xrange [5:10000]
set xlabel "latence (µs, échelle logarithmique)"
set arrow 1 from A_max, graph 0 to A_max, graph 1 nohead dt 2 lc rgb "#2166ac"
set arrow 2 from B_max, graph 0 to B_max, graph 1 nohead dt 2 lc rgb "#1b7837"
set arrow 3 from C_max, graph 0 to C_max, graph 1 nohead dt 2 lc rgb "#b2182b"
plot f1 using 1:2 with steps lw 2 lc rgb "#2166ac" title t1, \
     f2 using 1:2 with steps lw 2 lc rgb "#1b7837" title t2, \
     f3 using 1:2 with steps lw 2 lc rgb "#b2182b" title t3

unset multiplot
