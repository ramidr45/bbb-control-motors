obj-m += speed_measure.o

# Makefile et en-tetes du noyau en cours d'execution
# (sur la carte : sudo apt install linux-headers-$(uname -r))
KDIR ?= /lib/modules/$(shell uname -r)/build

all: dtbo
	make -C $(KDIR) M=$(CURDIR) modules

dtbo: SpeedMmeas.dtbo

SpeedMmeas.dtbo: SpeedMmeas.dts
	dtc -@ -I dts -O dtb -o $@ $<

clean:
	make -C $(KDIR) M=$(CURDIR) clean
	rm -f SpeedMmeas.dtbo

.PHONY: all dtbo clean
