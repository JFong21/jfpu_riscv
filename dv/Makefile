# cocotb + pyuvm testbench for rv32i_core, simulated with Verilator.
#
#   make -C dv                         firmware suite + random programs, IMEM_SYNC=0 DMEM_SYNC=0
#   make -C dv IMEM_SYNC=1 DMEM_SYNC=1  pick the memory style, same as the top-level Makefile
#   make -C dv regress                 all four memory configs
#   make -C dv TESTCASE=RandomTest RAND_COUNT=500 RAND_SEED=1000
#   make -C dv TESTCASE=FirmwareTest TEST=recurse
#   make -C dv TESTCASE=ResetTest RESET_COUNT=10
#   make -C dv VCOV=1                  also collect Verilator line/branch/toggle coverage
#   make -C dv cov-regress             all four configs with VCOV=1, then both coverage reports
#   make -C dv cov-report              just the reports, from what build/ already has
#   make -C dv dbg-regress             DebugTest (a JTAG debugger halting, stepping and poking
#                                      random programs) in all four configs, DEBUG=1 builds
#   make -C dv cache-regress           the instruction and data caches (docs/caches.md): every test
#                                      in four cache shapes, then DebugTest with caches
#
# A failing random seed can be replayed alone with RAND_SEED=<n> RAND_COUNT=1, and
# the program it ran is in build/rand/rand_<n>.S. WAVES=1 dumps an FST.

IMEM_SYNC ?= 0
DMEM_SYNC ?= 0
# DEBUG=1 builds the core's debug module (DebugTest needs it; the other tests run either way)
DEBUG     ?= 0
# CACHE=1: instruction + data caches in front of every non-IO address (tb/rv32i_tb_top.sv), tiny
# so they miss all the time: ICACHE_SETS lines of 16 bytes, DCACHE_SETS, DC_WB write-back (1) or
# write-through (0). Needs IMEM_SYNC=1 DMEM_SYNC=1. make -C dv cache-regress runs the cached set
CACHE       ?= 0
ICACHE_SETS ?= 8
DCACHE_SETS ?= 4
DC_WB       ?= 1
ifeq ($(CACHE),1)
CACHE_CFG := _c$(ICACHE_SETS)x$(DCACHE_SETS)$(if $(filter 0,$(DC_WB)),wt,wb)
CACHE_ARGS := -GICACHE_SETS=$(ICACHE_SETS) -GDCACHE_SETS=$(DCACHE_SETS) -GDC_WB=$(DC_WB)
endif
# ISSUE=2: the dual-issue core (docs/dual_issue.md). Needs IMEM_SYNC=1; make -C dv dual-regress runs
# both DMEM_SYNC settings
ISSUE       ?= 1
# OOO=1: the out-of-order core (docs/out_of_order.md). Needs IMEM_SYNC=1; make -C dv ooo-regress
# runs both DMEM_SYNC settings
OOO         ?= 0
# IOMEM=1 (with OOO=1): the testbench's IO registers are memory-like IO (IOMEM_LO/HI), so loads
# from them go early and on wrong paths, under the random wait states. ooo-regress runs it too
IOMEM       ?= 0
export CACHE CACHE_CFG ISSUE OOO IOMEM
export IMEM_SYNC DMEM_SYNC RAND_COUNT RAND_SEED RAND_LEN RESET_COUNT TEST TIMEOUT_CYCLES DEBUG DBG_EPISODES

REPO := $(abspath ..)

SIM             ?= verilator
TOPLEVEL_LANG   := verilog
TOPLEVEL        := rv32i_tb_top
MODULE          := test_core
VERILOG_SOURCES := $(addprefix $(REPO)/,$(shell cat $(REPO)/rv32i_core.f)) \
                   $(abspath tb/cache_mem.sv) $(abspath tb/rv32i_tb_top.sv)
CFG             := i$(IMEM_SYNC)d$(DMEM_SYNC)$(CACHE_CFG)$(if $(filter 1,$(DEBUG)),_dbg)$(if $(filter 2,$(ISSUE)),_dual)$(if $(filter 1,$(OOO)),_ooo)$(if $(filter 1,$(IOMEM)),_iom)
EXTRA_ARGS      += -GIMEM_SYNC=$(IMEM_SYNC) -GDMEM_SYNC=$(DMEM_SYNC) -GDEBUG=$(DEBUG) -GISSUE=$(ISSUE) -GOOO=$(OOO) -GIOMEM=$(IOMEM) $(CACHE_ARGS) -Wno-fatal -Wno-lint -Wno-style
EXTRA_ARGS      += $(VFLAGS)
ifeq ($(VCOV),1)
# line + toggle, and the branch points --coverage-line adds. Verilator 5.020 always
# writes ./coverage.dat, so run and cov-regress move it to build/cov/<cfg>.dat, and
# cov-report merges whatever is there. Unpacked arrays (the memories, reg_list) get
# no toggle points in this Verilator.
SIM_BUILD       := sim_build/cov_$(CFG)
EXTRA_ARGS      += --coverage-line --coverage-toggle --coverage-underscore
else
SIM_BUILD       := sim_build/$(CFG)
endif
ifeq ($(WAVES),1)
EXTRA_ARGS      += --trace-fst --trace-structs
endif
export PYTHONPATH := $(abspath tests):$(abspath tb):$(PYTHONPATH)
COCOTB_RESULTS_FILE := build/results_$(CFG).xml

# not "all": cocotb's Makefile.sim already has an all: sim rule, and adding a
# recipe to it ran the whole simulation twice
.DEFAULT_GOAL := run
run: fw
	@mkdir -p build/cov
	$(MAKE) sim
ifeq ($(VCOV),1)
	mv -f coverage.dat build/cov/$(CFG).dat
endif

fw:
	$(MAKE) -C $(REPO) fw

# cocotb's make exits 0 even when a test fails, so the loops below stop on the results file
no_fail = if grep -q '<failure' build/results_$(1).xml; then echo "FAILED: $(1) (build/results_$(1).xml)"; exit 1; fi

# JTAG debugger against random programs (DebugTest), all four memory configs
dbg-regress: fw
	@for cfg in "0 0" "0 1" "1 0" "1 1"; do set -- $$cfg; \
		$(MAKE) --no-print-directory sim DEBUG=1 TESTCASE=DebugTest IMEM_SYNC=$$1 DMEM_SYNC=$$2 || exit 1; \
		$(call no_fail,i$$1d$$2_dbg); \
	done

regress: fw
	@for cfg in "0 0" "0 1" "1 0" "1 1"; do set -- $$cfg; \
		$(MAKE) --no-print-directory sim IMEM_SYNC=$$1 DMEM_SYNC=$$2 || exit 1; \
		$(call no_fail,i$$1d$$2); \
	done

# the cached configs (CACHE=1): write-back and write-through, a few cache sizes
CACHE_CFGS := 8:4:1 8:4:0 64:32:1 4:2:0
cache-regress: fw
	@for cfg in $(CACHE_CFGS); do set -- `echo $${cfg} | tr : ' '`; \
		wt=`[ $$3 = 0 ] && echo wt || echo wb`; \
		$(MAKE) --no-print-directory sim IMEM_SYNC=1 DMEM_SYNC=1 CACHE=1 ICACHE_SETS=$$1 DCACHE_SETS=$$2 DC_WB=$$3 || exit 1; \
		$(call no_fail,i1d1_c$$1x$$2$${wt}); \
	done
	@# and the JTAG debugger (its memory accesses go through the data cache, a resume syncs the caches)
	@$(MAKE) --no-print-directory sim IMEM_SYNC=1 DMEM_SYNC=1 CACHE=1 ICACHE_SETS=8 DCACHE_SETS=4 DC_WB=1 \
		DEBUG=1 TESTCASE=DebugTest || exit 1; \
	$(call no_fail,i1d1_c8x4wb_dbg)

# the dual-issue core (ISSUE=2): block-RAM fetch, both data memory styles
dual-regress: fw
	@for d in 0 1; do \
		$(MAKE) --no-print-directory sim ISSUE=2 IMEM_SYNC=1 DMEM_SYNC=$$d || exit 1; \
		$(call no_fail,i1d$${d}_dual); \
	done

# the out-of-order core (OOO=1): block-RAM fetch, both data memory styles, each also with the IO
# registers as memory-like IO (IOMEM=1: early and wrong-path IO loads under wait states)
ooo-regress: fw
	@for d in 0 1; do \
		$(MAKE) --no-print-directory sim OOO=1 IMEM_SYNC=1 DMEM_SYNC=$$d || exit 1; \
		$(call no_fail,i1d$${d}_ooo); \
		$(MAKE) --no-print-directory sim OOO=1 IOMEM=1 IMEM_SYNC=1 DMEM_SYNC=$$d || exit 1; \
		$(call no_fail,i1d$${d}_ooo_iom); \
	done

cov-regress: fw
	@rm -f build/cov/*.dat build/coverage_*.json; mkdir -p build/cov
	@for cfg in "0 0" "0 1" "1 0" "1 1"; do set -- $$cfg; \
		$(MAKE) --no-print-directory sim VCOV=1 IMEM_SYNC=$$1 DMEM_SYNC=$$2 || exit 1; \
		$(call no_fail,i$$1d$$2); \
		mv -f coverage.dat build/cov/i$$1d$$2.dat; \
	done
	$(MAKE) --no-print-directory cov-report

cov-report:
	python3 scripts/cov_report.py --waivers coverage_waivers.txt --json build/cov/code_coverage.json \
		--holes build/cov/*.dat
	python3 scripts/func_report.py --json build/cov/func_coverage.json build/coverage_*.json

include $(shell cocotb-config --makefiles)/Makefile.sim

.PHONY: run fw dbg-regress cache-regress dual-regress ooo-regress regress cov-regress cov-report
