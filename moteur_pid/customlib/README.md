# customlib (non incluse)

`motor_pid` se lie avec la bibliothèque du cours `libcustomlib.a` (fonctions `inter_lin`,
`pid_update`, `kbhit`, variables `KP`, `KI`, `KD`). Elle est fournie par l'enseignant et
n'est pas redistribuée ici.

Placez-la ainsi avant `make` :

```
moteur_pid/customlib/include/customlib.h
moteur_pid/customlib/lib/libcustomlib.a
```
