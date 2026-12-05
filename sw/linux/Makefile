# Out-of-tree build: make KDIR=/path/to/linux
obj-m += ttusb-hcd.o spi-uctl.o

KDIR ?= /lib/modules/$(shell uname -r)/build

all:
	$(MAKE) -C $(KDIR) M=$(CURDIR) modules

clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) clean
