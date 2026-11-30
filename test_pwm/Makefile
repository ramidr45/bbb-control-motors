# generateur de test : PWM sur P9_14, rampe 10 % -> 100 % toutes les 100 ms
pwm_ramp: pwm_ramp.c
	gcc -Wall -Wextra -O2 -o $@ $< -lpthread

clean:
	rm -f pwm_ramp
