#!/bin/bash
# extraire.sh - convertit la sortie de pwm_ramp en donnees pour gnuplot
#
# usage : ./extraire.sh mesure.txt [N]      (N = fenetre de moyenne glissante, defaut 5)
#
# Produit deux fichiers :
#   erreur.dat  : une ligne par pas, valeurs mises a l'echelle (ms et %)
#                 + moyennes glissantes sur N pas
#   moyenne.dat : une ligne par niveau de consigne, moyenne et ecart-type
#                 calcules sur tous les cycles
F=${1:?usage : ./extraire.sh mesure.txt [N]}
N=${2:-5}
T_NS=10000000          # periode PWM attendue : 10 ms (100 Hz)

awk -v N=$N -v T=$T_NS '
$1 ~ /^[0-9]+$/ && $3 == "%" {
    n++
    c[n] = $2                     # consigne (%)
    dt[n] = $8; ht[n] = $9        # mesures brutes du module (ns)
    # mise a l echelle : ns -> ms pour DT/HT, erreur de periode en % de T
    m[n]  = 100 * ht[n] / dt[n]   # rapport cyclique recalcule (%)
    e[n]  = m[n] - c[n]           # erreur de rapport cyclique (%)
    edt[n] = (c[n] < 100) ? 100 * (dt[n] - T) / T : "NaN"   # (DT - T) / T en %
}
END {
    out = "erreur.dat"
    print "# pas consigne_% mesure_% erreur_% DT_ms HT_ms erreurDT_% moyGliss_erreur_% moyGliss_erreurDT_%" > out
    for (i = 1; i <= n; i++) {
        # moyenne glissante centree... causale : sur les N derniers pas
        s = 0; k = 0; s2 = 0; k2 = 0
        for (j = i - N + 1; j <= i; j++) if (j >= 1) {
            s += e[j]; k++
            if (edt[j] != "NaN") { s2 += edt[j]; k2++ }
        }
        printf "%d %d %.3f %.3f %.4f %.4f %s %.3f %s\n", i, c[i], m[i], e[i], dt[i] / 1e6, ht[i] / 1e6, \
               (edt[i] == "NaN" ? "NaN" : sprintf("%.3f", edt[i])), s / k, \
               (k2 ? sprintf("%.3f", s2 / k2) : "NaN") > out
    }
    # moyennage par niveau de consigne (sur tous les cycles)
    for (i = 1; i <= n; i++) {
        L = c[i]; nb[L]++
        sm[L] += m[i]; sm2[L] += m[i] ^ 2
        se[L] += e[i]; se2[L] += e[i] ^ 2
        if (edt[i] != "NaN") { nd[L]++; sd[L] += edt[i]; sd2[L] += edt[i] ^ 2 }
    }
    out = "moyenne.dat"
    print "# consigne_% n mesure_moy_% mesure_sigma_% erreur_moy_% erreur_sigma_% erreurDT_moy_% erreurDT_sigma_%" > out
    for (L = 10; L <= 100; L += 10) if (nb[L]) {
        mm = sm[L] / nb[L]; sigm = sqrt(max0(sm2[L] / nb[L] - mm ^ 2))
        me = se[L] / nb[L]; sige = sqrt(max0(se2[L] / nb[L] - me ^ 2))
        if (nd[L]) { md = sd[L] / nd[L]; sigd = sqrt(max0(sd2[L] / nd[L] - md ^ 2)); dd = sprintf("%.3f %.3f", md, sigd) }
        else dd = "NaN NaN"
        printf "%d %d %.3f %.3f %.3f %.3f %s\n", L, nb[L], mm, sigm, me, sige, dd > out
    }
    printf "%d pas lus, moyenne glissante sur %d pas -> erreur.dat, moyenne.dat\n", n, N > "/dev/stderr"
}
function max0(x) { return x > 0 ? x : 0 }
' "$F"
