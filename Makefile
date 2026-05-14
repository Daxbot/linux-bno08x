# SPDX-License-Identifier: GPL-2.0-only
#
# Out-of-tree Makefile for the CEVA BNO086 IMU driver.
#
# Two invocation modes are supported:
#
#   1. Native build on the target (Orin):
#          make
#          sudo make modules_install
#
#   2. Cross-compile from this repo (driven by scripts/build.sh):
#          make ARCH=arm64 -C $(ROOT)/drivers/bno086 \
#               KLIB_BUILD=$(BUILD_DIR) modules
#      with CROSS_COMPILE and INSTALL_MOD_PATH exported in the environment.
#
# When kbuild recurses into this directory it sets KERNELRELEASE; in that
# case only the obj-m fragment below is consumed.

ifneq ($(KERNELRELEASE),)

bno086-objs := bno086_core.o \
			   bno086_hal.o \
			   bno086_sh2.o \
			   bno086_shtp.o

obj-m       += bno086.o

ccflags-y   += -Wall

else

# KLIB_BUILD wins (matches summit-backports convention used by build.sh);
# fall back to KDIR, then to the running kernel's build tree.
KDIR    ?= $(if $(KLIB_BUILD),$(KLIB_BUILD),/lib/modules/$(shell uname -r)/build)
KVER    ?= $(shell uname -r)
MODDIR  ?= /lib/modules/$(KVER)/extra
PWD     := $(shell pwd)

.PHONY: all modules modules_install install uninstall reload clean help

all: modules

modules:
	$(MAKE) -C $(KDIR) M=$(PWD) modules

modules_install:
	$(MAKE) -C $(KDIR) M=$(PWD) modules_install

# install: copy our freshly-built bno086.ko into /lib/modules/$(uname -r)/extra
# and refresh the module index. /extra takes precedence over the in-tree
# location so an out-of-tree build replaces any distro-shipped copy.
# Does NOT load the module; pair with `reload` for that.
install: modules
	@echo "  INSTALL $(MODDIR)/bno086.ko"
	install -d $(DESTDIR)$(MODDIR)
	install -m 0644 $(PWD)/bno086.ko $(DESTDIR)$(MODDIR)/bno086.ko
	depmod -a $(KVER)

uninstall:
	rm -f $(DESTDIR)$(MODDIR)/bno086.ko
	depmod -a $(KVER)

# reload: unbind any DT-bound instance, remove the loaded module, install
# the new .ko, then load it. Useful for the edit-build-test loop on the
# target. Best-effort: each step keeps going if the previous one had
# nothing to do.
reload: install
	-@for d in /sys/bus/i2c/drivers/bno086/*-*; do \
		[ -e "$$d" ] || continue; \
		echo "  UNBIND  $$(basename $$d)"; \
		echo "$$(basename $$d)" > /sys/bus/i2c/drivers/bno086/unbind; \
	done
	-rmmod bno086 2>/dev/null
	modprobe bno086

clean:
	$(MAKE) -C $(KDIR) M=$(PWD) clean

help:
	@echo "Targets:"
	@echo "  all/modules       build bno086.ko"
	@echo "  install           copy bno086.ko to /lib/modules/\$$(KVER)/extra and depmod"
	@echo "  uninstall         remove the installed bno086.ko and depmod"
	@echo "  reload            unbind, rmmod, install, modprobe (run as root)"
	@echo "  modules_install   kbuild's standard modules_install (uses INSTALL_MOD_PATH)"
	@echo "  clean             remove build artifacts"
	@echo "Variables: KDIR or KLIB_BUILD (kernel build tree),"
	@echo "           KVER (default \`uname -r\`), MODDIR (default /lib/modules/\$$KVER/extra),"
	@echo "           DESTDIR, ARCH, CROSS_COMPILE, INSTALL_MOD_PATH"

endif
