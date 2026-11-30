#!/bin/bash
# demo.sh - demonstration temps reel : PWM P9_14 -> P9_11 -> module noyau
cd "$(dirname "$0")"

# 1. module noyau charge ?
lsmod | grep -q speed_measure || sudo insmod ker_mod_speedMM/speed_measure.ko
echo "Module : $(lsmod | grep speed_measure | cut -d' ' -f1)  -> /proc/SpeedM_dev"

# 2. interruption GPIO en priorite temps reel 90
P=$(ps -eo pid,comm | awk '/irq\/[0-9]+-44e07000/{print $1}')
[ -n "$P" ] && sudo chrt -f -p 90 $P && echo "Thread IRQ gpio0 (PID $P) : $(chrt -p $P | tail -1)"

# 3. boucle temps reel sans fin ('q' pour arreter)
echo "Rampe PWM 10 % -> 100 % en boucle, 'q' pour arreter"
sudo ./test_pwm/pwm_ramp -n 0
