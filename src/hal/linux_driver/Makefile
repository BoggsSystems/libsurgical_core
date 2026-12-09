# SurgicalCore SC-200 REV 2.2 kernel module (Trenz TE0712-02 Artix-7, PCIe Gen2 5.0 GT/s x1/x2/x4)
#
# Module parameters:
#   emulate_without_hw=1    RAM-backed BAR0/DMA emulation for CI VMs without PCIe silicon
#   expected_lanes=1|2|4    Expected negotiated width for this board build (default 4)
#   allow_degraded_link=1   Bench-only: bind despite Gen1 2.5 GT/s or narrow link
obj-m += surgical_fpga.o

KDIR ?= /lib/modules/$(shell uname -r)/build
PWD := $(shell pwd)
CC ?= cc

default:
	$(MAKE) -C $(KDIR) M=$(PWD) modules

clean:
	$(MAKE) -C $(KDIR) M=$(PWD) clean

# Host-side check that the UAPI header stays C and C++ userspace compatible
uapi-check:
	$(CC) -fsyntax-only -Wall -Wextra -x c surgical_fpga_uapi.h
	$(CXX) -fsyntax-only -Wall -Wextra -x c++ surgical_fpga_uapi.h

.PHONY: default clean uapi-check
