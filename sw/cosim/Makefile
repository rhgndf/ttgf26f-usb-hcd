# Verilator co-simulation harness for tt_um_rhgndf_usb_hcd (host + device).
#   make          native build    -> obj_dir/cosim
#   make static   static binary   -> cosim-static (for a busybox initramfs)
#   make trace    FST tracing     -> obj_dir_trace/cosim-trace (--trace out.fst)
#   make selftest build and run ./obj_dir/cosim --selftest
# SPDX-License-Identifier: Apache-2.0

VERILATOR ?= verilator
SRC_DIR   := ../../src
RTL       := $(addprefix $(SRC_DIR)/,project.v usb_regs.v spi_slave.v i2c_slave.v usb_sie.v pkt_ram.v usb_fs_phy.v) \
             $(addprefix ../../test/,sram_model.v pkt_buf_check.v)
TOP_V     := cosim_top.v
CPP       := main.cpp sim.cpp gadget.cpp selftest.cpp transport.cpp
HDR       := sim.h gadget.h selftest.h transport.h
JOBS      ?= 4
USER_CFLAGS ?=

# single-threaded model, fast X handling, no timing (no delays in the RTL)
VFLAGS := --cc --exe --top-module cosim_top --no-timing \
          --x-assign fast --x-initial fast -O3 \
          -Wno-fatal -Wno-lint -Wno-style \
          --timescale 1ns/1ps -CFLAGS "-std=c++17 -Wall $(USER_CFLAGS)"
OPT    := OPT_FAST="-O3" OPT_SLOW="-O1" OPT_GLOBAL="-O2"

all: obj_dir/cosim

# $(1)=Mdir $(2)=binary name $(3)=extra verilator flags $(4)=LDFLAGS
define vbuild
	$(VERILATOR) $(VFLAGS) $(3) --Mdir $(1) -o $(2) $(TOP_V) $(RTL) $(CPP) -LDFLAGS "$(4)"
	$(MAKE) -C $(1) -f Vcosim_top.mk -j$(JOBS) $(OPT) $(2)
endef

obj_dir/cosim: $(TOP_V) $(RTL) $(CPP) $(HDR) Makefile
	$(call vbuild,obj_dir,cosim,,-pthread)

static: cosim-static
cosim-static: $(TOP_V) $(RTL) $(CPP) $(HDR) Makefile
	$(call vbuild,obj_dir_static,cosim-static,,-static -pthread)
	cp obj_dir_static/cosim-static $@
	@file $@ 2>/dev/null || true
	@ldd $@ 2>&1 | sed 's/^/ldd: /' || true

trace: obj_dir_trace/cosim-trace
obj_dir_trace/cosim-trace: $(TOP_V) $(RTL) $(CPP) $(HDR) Makefile
	$(call vbuild,obj_dir_trace,cosim-trace,--trace-fst --trace-structs,-pthread)

selftest: obj_dir/cosim
	./obj_dir/cosim --selftest

clean:
	rm -rf obj_dir obj_dir_static obj_dir_trace cosim-static *.fst *.vcd

.PHONY: all static trace selftest clean
