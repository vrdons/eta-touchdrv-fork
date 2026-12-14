MODULE := OpticalDrv

ccflags-y += -I$(src)/include -I$(src)

ifneq ($(KBUILD_EXTMOD),)
obj-m := $(MODULE).o
else
KVER ?= $(shell uname -r)
KERNELDIR ?= /lib/modules/$(KVER)/build
PWD := $(CURDIR)

.PHONY: all clean modules install new rebuild

all modules:
	$(MAKE) -C $(KERNELDIR) M=$(PWD) modules

install: modules
	$(MAKE) -C $(KERNELDIR) M=$(PWD) modules_install
	depmod -a $(KVER)

new rebuild: clean all

clean:
	$(MAKE) -C $(KERNELDIR) M=$(PWD) clean
endif
