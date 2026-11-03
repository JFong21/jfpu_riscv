# cocotb + pyuvm testbench for rv32i_core, simulated with Verilator.
#
#   make -C dv                         firmware suite + random programs, IMEM_SYNC=0 DMEM_SYNC=0
#   make -C dv IMEM_SYNC=1 DMEM_SYNC=1  pick the memory style, same as the top-level Makefile
#   make -C dv regress                 all four memory configs
#   make -C dv TESTCASE=RandomTest RAND_COUNT=500 RAND_SEED=1000
#   make -C dv TESTCASE=FirmwareTest TEST=recurse
#
# A failing random seed can be replayed alone with RAND_SEED=<n> RAND_COUNT=1, and
# the program it ran is in build/rand/rand_<n>.S. WAVES=1 dumps an FST.

IMEM_SYNC ?= 0
DMEM_SYNC ?= 0
export IMEM_SYNC DMEM_SYNC RAND_COUNT RAND_SEED RAND_LEN TEST TIMEOUT_CYCLES

REPO := $(abspath ..)

SIM             ?= verilator
TOPLEVEL_LANG   := verilog
TOPLEVEL        := rv32i_tb_top
MODULE          := test_core
VERILOG_SOURCES := $(addprefix $(REPO)/,$(shell cat $(REPO)/rv32i_core.f)) \
                   $(abspath tb/rv32i_tb_top.sv)
SIM_BUILD       := sim_build/i$(IMEM_SYNC)d$(DMEM_SYNC)
EXTRA_ARGS      += -GIMEM_SYNC=$(IMEM_SYNC) -GDMEM_SYNC=$(DMEM_SYNC) -Wno-fatal -Wno-lint -Wno-style
ifeq ($(WAVES),1)
EXTRA_ARGS      += --trace-fst --trace-structs
endif
export PYTHONPATH := $(abspath tests):$(abspath tb):$(PYTHONPATH)
COCOTB_RESULTS_FILE := build/results_i$(IMEM_SYNC)d$(DMEM_SYNC).xml

.DEFAULT_GOAL := all
all: fw
	@mkdir -p build
	$(MAKE) sim

fw:
	$(MAKE) -C $(REPO) fw

regress: fw
	@for cfg in "0 0" "0 1" "1 0" "1 1"; do set -- $$cfg; \
		$(MAKE) --no-print-directory sim IMEM_SYNC=$$1 DMEM_SYNC=$$2 || exit 1; \
	done

include $(shell cocotb-config --makefiles)/Makefile.sim

.PHONY: all fw regress
