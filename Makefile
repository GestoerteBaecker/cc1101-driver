KDIR ?= /lib/modules/$(shell uname -r)/build
obj-m := cc1101.o
cc1101-objs+= cc1101_main.o cc1101_chrdev.o cc1101_spi.o cc1101_radio.o cc1101_config.o

all:
	make -C $(KDIR) M=$(PWD) modules

rxonly:
	make -C $(KDIR) M=$(PWD) ccflags-y="-DRXONLY" modules

clean:
	make -C $(KDIR) M=$(PWD) clean