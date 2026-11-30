# commande PID du moteur, compilee sur la carte
#   make            -> motor_pid
CFLAGS  = -Wall -Wextra -O2 -Icustomlib/include
LDLIBS  = customlib/lib/libcustomlib.a -lpthread
# libcustomlib.a n'est pas compilee en code relocalisable (-fPIC) :
# gcc de Debian produit un executable PIE par defaut, ce qui echoue a l'edition
# de liens ("relocation R_ARM_THM_MOVW_ABS_NC ... recompile with -fPIC").
LDFLAGS = -no-pie

motor_pid: motor_pid.c
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $< $(LDLIBS)

clean:
	rm -f motor_pid

# toujours recompiler : apres un unzip, la date du .c peut etre plus ancienne
# que celle de l'executable et make croirait qu'il est a jour
.PHONY: clean motor_pid
