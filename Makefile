# Top-level build/sim Makefile for the riscv-core project.
#
# Usage:
#   make sim   MODULE=rv32i_alu     # build + run rtl/rv32i_alu.sv + tb/tb_alu.cpp,
#                              # dumps waves/rv32i_alu.vcd
#   make sim   MODULE=rv32i_data_mem PARAMS="-GSYNCHRONOUS=1"   # override a
#                              # module's parameters at Verilate time
#   make wave  MODULE=rv32i_alu     # open waves/rv32i_alu.vcd in gtkwave
#   make fw                   # build tests/asm/*.S + tests/c/*.c into
#                              # tests/build/*.hex
#   make fwsim                # build the firmware, then run every .hex
#                              # through rv32i_core
#   make fwsim TEST=tiny      # build and run just tests/{asm,c}/tiny.*
#   make fwsim FWTRACE=1      # also dump a waveform: waves/<TEST>.vcd, or
#                              # waves/firmware.vcd for a whole-suite run
#                              # (tens of MB - off by default)
#   make sim MODULE=rv32i_core IMEM_SYNC=1 DMEM_SYNC=1   # pick the memory
#                              # style (0 LUTRAM, 1 block RAM) for rv32i_datapath,
#                              # rv32i_core and fwsim; each config gets its own
#                              # sim/<module>_obj_i<I>d<D> so they don't rebuild
#                              # over each other
#   make test                 # every module testbench, then rv32i_datapath,
#                              # rv32i_core and the firmware suite under all
#                              # four memory configs; non-zero exit on any fail.
#                              # Also rv32i_regfile with RESET=0, and the firmware
#                              # on a core with RF_RESET=0 whose registers are made
#                              # random before each program (tb_firmware TB_RF_RAND)
#   make sys-coh-test         # sys-test on the core built as one of two harts (bus lock)
#   make sys-ftest            # riscv-tests with the F extension (rv32uf p and v too)
#   make sys-vtest            # sys-test with the vector unit + tests/vec (traps, autovec, vs Spike)
#   make debug-test           # JTAG debug: stock OpenOCD + GDB debug the core in
#                              # simulation (tests/debug, docs/debug.md); takes
#                              # IMEM_SYNC/DMEM_SYNC/PARAMS too. Needs openocd, gdb-multiarch
#   make debug-ftest          # the same with F_EXT=1 (f0-f31 and fcsr too)
#   make clean                # remove sim/, waves/ and tests/build
#
# Requires: verilator, a C++ compiler (g++/clang++), gtkwave (for `wave`).
#
# A module can depend on other rtl/*.sv files (e.g. rv32i_data_mem/rv32i_instr_mem
# both instantiate rv32i_base_mem) - list those here so the build picks them up.
#
# rv32i_pkg.sv has to reach verilator before anything that imports it, so
# DEPS are listed ahead of the module itself.
PIPE_REGS        := rv32i_pkg rv32i_pipe_if_id rv32i_pipe_id_ex rv32i_pipe_ex_mem rv32i_pipe_mem_wb
CORE_DEPS        := rv32i_csr rv32i_control_unit rv32i_pc_reg rv32i_regfile rv32i_imm_gen rv32i_target_adder rv32i_pc_mux rv32i_alu rv32i_wb_mux rv32i_branch_unit rv32i_forwarding_unit rv32i_hazard_unit rv32i_mdu rv32i_nnu rv32i_btb rv32i_icache rv32i_dcache rv32i_mmu rv32i_fpu rv32i_vlane rv32i_vec rv32i_regfile2

DEPS_rv32i_alu          := rv32i_pkg
DEPS_rv32i_fpu          := rv32i_pkg
DEPS_rv32i_imm_gen      := rv32i_pkg
DEPS_rv32i_control_unit := rv32i_pkg
DEPS_rv32i_instr_mem   := rv32i_base_mem
DEPS_rv32i_data_mem    := rv32i_pkg rv32i_base_mem
DEPS_rv32i_dbus        := rv32i_pkg
DEPS_rv32i_pipe_if_id  := rv32i_pkg
DEPS_rv32i_pipe_id_ex  := rv32i_pkg
DEPS_rv32i_pipe_ex_mem := rv32i_pkg
DEPS_rv32i_pipe_mem_wb := rv32i_pkg
DEPS_rv32i_datapath    := $(PIPE_REGS) $(CORE_DEPS)
DEPS_rv32i_core     := $(PIPE_REGS) $(CORE_DEPS) rv32i_datapath rv32i_dual rv32i_ooo rv32i_instr_mem rv32i_data_mem rv32i_base_mem rv32i_dbus rv32i_timer rv32i_dtm rv32i_dm rv32i_coh rv32i_clint

# Firmware tests: real assembly and C, built with the riscv64-unknown-elf
# toolchain and linked flat into the 4 KiB the core can address. Each one
# reports through the tohost word, so tb_firmware.cpp needs no per-test
# expectations table.
RISCV      ?= riscv64-unknown-elf-
FW_DIR     := tests
FW_ENV     := $(FW_DIR)/env
FW_BUILD   := $(FW_DIR)/build
FW_CFLAGS  := -march=rv32i_zicsr -mabi=ilp32 -Os -ffreestanding -nostdlib -nostartfiles               -fno-builtin -ffunction-sections -fdata-sections -Wall -Wextra -I$(FW_ENV)
FW_LDFLAGS := -T $(FW_ENV)/link.ld -Wl,--gc-sections -Wl,--no-warn-rwx-segments -Wl,--fatal-warnings
FW_DEPS    := $(FW_ENV)/crt0.S $(FW_ENV)/link.ld $(FW_ENV)/test.h

FW_ASM_SRC := $(wildcard $(FW_DIR)/asm/*.S)
FW_C_SRC   := $(wildcard $(FW_DIR)/c/*.c)
FW_HEX     := $(patsubst $(FW_DIR)/asm/%.S,$(FW_BUILD)/%.hex,$(FW_ASM_SRC)) \
              $(patsubst $(FW_DIR)/c/%.c,$(FW_BUILD)/%.hex,$(FW_C_SRC))

# TEST=<name> narrows the run to one program; unset means all of them
FW_RUN     := $(if $(TEST),$(FW_BUILD)/$(TEST).hex,$(FW_HEX))
# what an M_EXT=0 core can run: everything but the programs that need mul/div
# (ooo_ckwrap uses div for its slow instructions)
FW_HEX_NOM := $(filter-out $(FW_BUILD)/muldiv.hex $(FW_BUILD)/ooo_ckwrap.hex %_m.hex,$(FW_HEX))

MODULE   ?= rv32i_alu
PARAMS   ?=
SIM_ARGS ?=
VARIANT  ?=

# memory style, 0 = LUTRAM/async read, 1 = block RAM/sync read
# RTL gets it as -G, the testbench as -D so its software memories can match
IMEM_SYNC ?= 0
DMEM_SYNC ?= 0
MEM_CFG   := i$(IMEM_SYNC)d$(DMEM_SYNC)
MEM_FLAGS := -GIMEM_SYNC=$(IMEM_SYNC) -GDMEM_SYNC=$(DMEM_SYNC) \
             -CFLAGS "-DIMEM_SYNC=$(IMEM_SYNC) -DDMEM_SYNC=$(DMEM_SYNC)"

# only these top modules take the memory config. rv32i_datapath has no DMEM_SYNC - its data
# reads always arrive in WB - so it only gets the imem half
MEM_CFG_MODULES     := rv32i_datapath rv32i_core
MEM_FLAGS_rv32i_datapath  := -GIMEM_SYNC=$(IMEM_SYNC) -CFLAGS "-DIMEM_SYNC=$(IMEM_SYNC)"
MEM_FLAGS_rv32i_core   := $(MEM_FLAGS)
IS_MEM_CFG          := $(filter $(MODULE),$(MEM_CFG_MODULES))
CFG_FLAGS           := $(if $(IS_MEM_CFG),$(MEM_FLAGS_$(MODULE)))
OBJ_SUFFIX      := $(if $(IS_MEM_CFG),_$(MEM_CFG))$(VARIANT)

RTL_DIR  := rtl
TB_DIR   := tb
SIM_DIR  := sim
WAVE_DIR := waves

OBJ_DIR  := $(SIM_DIR)/$(MODULE)_obj$(OBJ_SUFFIX)
RTL_SRC  := $(addprefix $(RTL_DIR)/,$(addsuffix .sv,$(DEPS_$(MODULE)))) $(RTL_DIR)/$(MODULE).sv
TB_SRC   := $(TB_DIR)/tb_$(MODULE).cpp
VCD_FILE := $(WAVE_DIR)/$(MODULE).vcd
SIM_BIN  := $(OBJ_DIR)/$(MODULE)_sim

# rv32i_fpu's testbench links Berkeley SoftFloat, its reference (tools/softfloat.sh fetches and
# builds it, with TestFloat, into tests/build)
SF_DIR             := $(abspath tests/build/softfloat)
TB_FLAGS_rv32i_fpu := -CFLAGS "-I$(SF_DIR)/source/include -I$(SF_DIR)/build/Linux-x86_64-GCC" \
                      -LDFLAGS "$(SF_DIR)/build/Linux-x86_64-GCC/softfloat.a" -O2
PRE_rv32i_fpu      := tools/softfloat.sh

.PHONY: sim wave clean fw fwsim test

sim:
	@for f in $(RTL_SRC); do \
		if [ ! -f $$f ]; then \
			echo "error: $$f not found (set MODULE=<name> to match rtl/<name>.sv)"; exit 1; \
		fi; \
	done
	@if [ ! -f $(TB_SRC) ]; then \
		echo "error: $(TB_SRC) not found (set MODULE=<name> to match tb/tb_<name>.cpp)"; exit 1; \
	fi
	@mkdir -p $(WAVE_DIR)
	$(PRE_$(MODULE))
	verilator --cc --exe --build --trace -Wall -Wno-fatal \
		--top-module $(MODULE) \
		-Mdir $(OBJ_DIR) \
		$(PARAMS) $(CFG_FLAGS) $(TB_FLAGS_$(MODULE)) \
		$(RTL_SRC) $(abspath $(TB_SRC)) \
		-o $(MODULE)_sim
	$(SIM_BIN) $(VCD_FILE) $(SIM_ARGS)

wave:
	@if [ ! -f $(VCD_FILE) ]; then \
		echo "error: $(VCD_FILE) not found - run 'make sim MODULE=$(MODULE)' first"; exit 1; \
	fi
	gtkwave $(VCD_FILE) &

UNIT_MODULES := rv32i_alu rv32i_regfile rv32i_imm_gen rv32i_control_unit rv32i_base_mem rv32i_instr_mem rv32i_data_mem rv32i_dbus \
                rv32i_branch_unit rv32i_forwarding_unit rv32i_hazard_unit rv32i_pipe_if_id rv32i_pipe_id_ex \
                rv32i_pipe_ex_mem rv32i_pipe_mem_wb rv32i_mdu rv32i_nnu rv32i_fpu

# IMEM_SYNC DMEM_SYNC, as two digits
MEM_CFGS := 00 01 10 11

# unit tbs don't care about the memory config, so they run once. the memories themselves
# also run in sync mode. then everything that sees whole-pipeline timing runs per config
test:
	@rc=0; mkdir -p $(SIM_DIR); \
	run() { label=$$1; log=$$2; shift 2; printf '%-18s' "$$label"; \
		if $(MAKE) --no-print-directory "$$@" > $(SIM_DIR)/$$log.log 2>&1; \
		then grep -h 'results:' $(SIM_DIR)/$$log.log; \
		else rc=1; grep -h 'results:' $(SIM_DIR)/$$log.log || echo 'build failed'; fi; }; \
	printf '%-18s' "filelist"; \
	if $(MAKE) --no-print-directory filelist-check; then echo "up to date"; else rc=1; fi; \
	for m in $(UNIT_MODULES); do run $$m $$m sim MODULE=$$m; done; \
	run "rv32i_base_mem sync" base_mem_sync sim MODULE=rv32i_base_mem PARAMS=-GSYNCHRONOUS=1 SIM_ARGS=1 VARIANT=_sync; \
	run "rv32i_data_mem sync" data_mem_sync sim MODULE=rv32i_data_mem PARAMS=-GSYNCHRONOUS=1 SIM_ARGS=1 VARIANT=_sync; \
	run "rv32i_dbus sync"     dbus_sync     sim MODULE=rv32i_dbus     PARAMS=-GDMEM_SYNC=1   SIM_ARGS=1 VARIANT=_sync; \
	run "rv32i_hazard_unit late" hazard_late sim MODULE=rv32i_hazard_unit PARAMS=-GLATE_LOAD=1 SIM_ARGS=1 VARIANT=_late; \
	run "rv32i_regfile no reset" regfile_rf0 sim MODULE=rv32i_regfile PARAMS="-GRESET=0 -CFLAGS -DTB_RF_RESET=0" VARIANT=_rf0; \
	for c in $(MEM_CFGS); do \
		i=$${c%?}; d=$${c#?}; cfg=i$${i}d$$d; \
		echo; echo "IMEM_SYNC=$$i DMEM_SYNC=$$d"; \
		run rv32i_datapath datapath_$$cfg sim MODULE=rv32i_datapath IMEM_SYNC=$$i DMEM_SYNC=$$d; \
		run rv32i_core  cpu_top_$$cfg  sim MODULE=rv32i_core  IMEM_SYNC=$$i DMEM_SYNC=$$d; \
		run firmware firmware_$$cfg fwsim IMEM_SYNC=$$i DMEM_SYNC=$$d; \
		grep -h '  FAIL' $(SIM_DIR)/firmware_$$cfg.log; \
	done; \
	echo; echo "M_EXT=0 (IMEM_SYNC=0 DMEM_SYNC=0)"; \
	run firmware firmware_nom fwsim PARAMS=-GM_EXT=0 FW_OBJ_DIR=$(SIM_DIR)/firmware_obj_nom \
		FW_RUN="$(FW_HEX_NOM)" IMEM_SYNC=0 DMEM_SYNC=0; \
	grep -h '  FAIL' $(SIM_DIR)/firmware_nom.log; \
	echo; echo "NN_EXT=0, no Xjfnn (IMEM_SYNC=1 DMEM_SYNC=1)"; \
	run firmware firmware_nonn fwsim PARAMS=-GNN_EXT=0 FW_OBJ_DIR=$(SIM_DIR)/firmware_obj_nonn \
		FW_RUN="$(FW_BUILD)/nn.hex $(FW_BUILD)/csr.hex" IMEM_SYNC=1 DMEM_SYNC=1; \
	grep -h '  FAIL' $(SIM_DIR)/firmware_nonn.log; \
	for c in 00 11; do \
		i=$${c%?}; d=$${c#?}; \
		echo; echo "F_EXT=1, floating point (IMEM_SYNC=$$i DMEM_SYNC=$$d)"; \
		run firmware firmware_f_$$c fwsim PARAMS=-GF_EXT=1 FW_OBJ_DIR=$(SIM_DIR)/firmware_obj_f_i$${i}d$$d \
			IMEM_SYNC=$$i DMEM_SYNC=$$d; \
		grep -h '  FAIL' $(SIM_DIR)/firmware_f_$$c.log; \
	done; \
	for c in 00 11; do \
		i=$${c%?}; d=$${c#?}; \
		echo; echo "RF_RESET=0, registers random before every program's reset (IMEM_SYNC=$$i DMEM_SYNC=$$d)"; \
		run firmware firmware_rf0_$$c fwsim PARAMS="-GRF_RESET=0 -CFLAGS -DTB_RF_RAND" \
			FW_OBJ_DIR=$(SIM_DIR)/firmware_obj_rf0_i$${i}d$$d IMEM_SYNC=$$i DMEM_SYNC=$$d; \
		grep -h '  FAIL' $(SIM_DIR)/firmware_rf0_$$c.log; \
	done; \
	echo; echo "BTB_ENTRIES=0, no branch predictor (IMEM_SYNC=1 DMEM_SYNC=1)"; \
	run firmware firmware_nobtb fwsim PARAMS=-GBTB_ENTRIES=0 FW_OBJ_DIR=$(SIM_DIR)/firmware_obj_nobtb \
		IMEM_SYNC=1 DMEM_SYNC=1; \
	grep -h '  FAIL' $(SIM_DIR)/firmware_nobtb.log; \
	exit $$rc

# what another project compiles to get the core: rtl only, dependency order, no tb or board
# rv32i_core.tcl reads this list for Vivado
IP_FILELIST := rv32i_core.f

.PHONY: filelist filelist-check

filelist:
	@printf '%s\n' $(FW_RTL) > $(IP_FILELIST)
	@echo "wrote $(IP_FILELIST)"

filelist-check:
	@printf '%s\n' $(FW_RTL) | diff -q - $(IP_FILELIST) > /dev/null \
		|| { echo "$(IP_FILELIST) is stale - run 'make filelist'"; exit 1; }

fw: $(FW_HEX)

$(FW_BUILD)/%.elf: $(FW_DIR)/asm/%.S $(FW_DEPS)
	@mkdir -p $(FW_BUILD)
	$(RISCV)gcc $(FW_CFLAGS) $(FW_LDFLAGS) $(FW_ENV)/crt0.S $< -o $@ -lgcc

$(FW_BUILD)/%.elf: $(FW_DIR)/c/%.c $(FW_DEPS)
	@mkdir -p $(FW_BUILD)
	$(RISCV)gcc $(FW_CFLAGS) $(FW_LDFLAGS) $(FW_ENV)/crt0.S $< -o $@ -lgcc

# a C test named *_m.c is built for rv32im, so gcc emits mul/div instead of libgcc calls.
# arith_m.c is arith.c again that way: the same checks through the hardware unit
$(FW_BUILD)/%_m.elf: FW_CFLAGS := $(subst -march=rv32i_zicsr,-march=rv32im_zicsr,$(FW_CFLAGS))

# fpu.S has F instructions in it (it checks they trap on a core built without F, too)
$(FW_BUILD)/fpu.elf: FW_CFLAGS := $(subst -march=rv32i_zicsr,-march=rv32if_zicsr,$(FW_CFLAGS))

$(FW_BUILD)/%.hex: $(FW_BUILD)/%.elf
	$(RISCV)objcopy -O binary $< $(FW_BUILD)/$*.bin
	python3 tools/bin2hex.py $(FW_BUILD)/$*.bin $@

.PRECIOUS: $(FW_BUILD)/%.elf


FW_RTL     := $(addprefix $(RTL_DIR)/,$(addsuffix .sv,$(DEPS_rv32i_core))) $(RTL_DIR)/rv32i_core.sv
FW_OBJ_DIR := $(SIM_DIR)/firmware_obj_$(MEM_CFG)
# named after whatever ran, so make wave MODULE=<name> finds it
FW_VCD     := $(WAVE_DIR)/$(if $(TEST),$(TEST),firmware).vcd

fwsim: $(FW_RUN)
	@mkdir -p $(WAVE_DIR)
	verilator --cc --exe --build --trace -Wall -Wno-fatal \
		--top-module rv32i_core \
		-Mdir $(FW_OBJ_DIR) \
		$(PARAMS) $(MEM_FLAGS) \
		$(FW_RTL) $(abspath $(TB_DIR)/tb_firmware.cpp) \
		-o firmware_sim
	$(FW_OBJ_DIR)/firmware_sim $(FW_VCD) $(FW_RUN) $(if $(findstring OOO=1,$(PARAMS)),+slow)

# ---- JTAG debug (docs/debug.md): the core built with DEBUG=1, its JTAG pins on an OpenOCD
# remote_bitbang port (tb/tb_debug.cpp). It boots recurse; the GDB script loads gdb_demo itself
DBG_OBJ_DIR := $(SIM_DIR)/debug_obj_$(MEM_CFG)$(VARIANT)
DBG_CFLAGS  := $(subst -Os,-Og -g,$(subst -march=rv32i_zicsr,-march=rv32im_zicsr,$(FW_CFLAGS)))

$(FW_BUILD)/gdb_demo.elf: $(FW_DIR)/debug/gdb_demo.c $(FW_DEPS)
	@mkdir -p $(FW_BUILD)
	$(RISCV)gcc $(DBG_CFLAGS) $(FW_LDFLAGS) $(FW_ENV)/crt0.S $< -o $@ -lgcc

.PHONY: debug-sim debug-test
debug-sim:
	@mkdir -p $(dir $(DBG_OBJ_DIR))
	verilator --cc --exe --build -j 0 -O2 -Wno-fatal -Wno-lint -Wno-style \
		--top-module rv32i_core -Mdir $(DBG_OBJ_DIR) -GDEBUG=1 $(PARAMS) $(MEM_FLAGS) \
		$(FW_RTL) $(abspath $(TB_DIR)/tb_debug.cpp) -o debug_sim > $(DBG_OBJ_DIR).log 2>&1 \
		|| { tail -30 $(DBG_OBJ_DIR).log; false; }

debug-test: $(FW_BUILD)/gdb_demo.elf $(FW_BUILD)/recurse.hex debug-sim
	tests/debug/run_gdb_test.sh $(FW_BUILD)/gdb_demo.elf $(DBG_OBJ_DIR)/debug_sim $(FW_BUILD)/recurse.hex

# the same with the F extension: GDB also reads and writes f0-f31 and fcsr
.PHONY: debug-ftest
debug-ftest:
	$(MAKE) debug-test VARIANT=_f PARAMS='-GF_EXT=1 $(PARAMS)'

# ---- the core built for an operating system (docs/mmu.md): caches, MMU (S/U modes, Sv32), A
# extension, with a 128 MB memory model on the cache port (tb/tb_sys.cpp). sys-test runs
# riscv-tests (fetched at a fixed commit by tests/sys/riscv_tests.sh) and the directed tests in
# tests/sys. SYS_PARAMS adds -G overrides, SYS_ARGS plusargs (+rand for random memory timing)
SYS_OBJ_DIR := $(SIM_DIR)/sys_obj$(VARIANT)
SYS_GFLAGS  := -GIMEM_SYNC=1 -GDMEM_SYNC=1 -GICACHE_SETS=256 -GDCACHE_SETS=256 -GMMU=1 -GA_EXT=1
SYS_PARAMS  ?=
SYS_ARGS    ?=

.PHONY: sys-sim sys-test
sys-sim:
	@mkdir -p $(SIM_DIR)
	verilator --cc --exe --build -j 0 -O2 --trace --public-flat-rw -Wno-fatal -Wno-lint -Wno-style \
		--top-module rv32i_core -Mdir $(SYS_OBJ_DIR) +define+RV_TRACE $(SYS_GFLAGS) $(SYS_PARAMS) \
		$(FW_RTL) $(abspath $(TB_DIR)/tb_sys.cpp) -o sys_sim > $(SYS_OBJ_DIR).log 2>&1 \
		|| { tail -30 $(SYS_OBJ_DIR).log; false; }

sys-test: sys-sim
	tests/sys/riscv_tests.sh $(SYS_OBJ_DIR)/sys_sim $(SYS_ARGS)

# the same core with the F extension (F_EXT=1): everything sys-test runs, plus riscv-tests'
# rv32uf suite in the p and v environments (docs/f_extension.md)
.PHONY: sys-ftest
sys-ftest:
	$(MAKE) sys-sim VARIANT=_f SYS_PARAMS='-GF_EXT=1 $(SYS_PARAMS)'
	RVF=1 tests/sys/riscv_tests.sh $(SIM_DIR)/sys_obj_f/sys_sim $(SYS_ARGS)

# the same core as one hart of a multi-hart build (HARTS=2: write-through data cache, the bus lock
# for amo/sc, rv32i_clint's timer inputs; docs/smp.md), alone on tb_sys, which grants the lock
# itself (+rand: after a random delay). Everything sys-test runs: the v environment's amos and
# mmu.S's atomics in S and U mode take TLB misses with the lock held
.PHONY: sys-coh-test
sys-coh-test:
	$(MAKE) sys-sim VARIANT=_coh SYS_PARAMS='-GHARTS=2 -GDC_WB=0 -GTIMER_EN=0 $(SYS_PARAMS)'
	tests/sys/riscv_tests.sh $(SIM_DIR)/sys_obj_coh/sys_sim $(SYS_ARGS)

# the same core with DEBUG=1, and tb_sys's own JTAG debugger: tests/sys/debug/*.S (a debugger's
# satp write flushes the TLBs)
.PHONY: sys-dbg-test
sys-dbg-test:
	$(MAKE) sys-sim VARIANT=_dbg SYS_PARAMS='-GDEBUG=1 $(SYS_PARAMS)'
	@mkdir -p tests/build/rvtests
	@fail=0; for src in tests/sys/debug/*.S; do \
		t=tests/build/rvtests/sys-dbg-$$(basename $$src .S); \
		riscv64-unknown-elf-gcc -march=rv32ima_zicsr_zifencei -mabi=ilp32 -static -nostdlib \
			-nostartfiles -Wl,--no-warn-rwx-segments -Ttests/sys/link.ld $$src -o $$t || fail=1; \
		$(SIM_DIR)/sys_obj_dbg/sys_sim +quiet $(SYS_ARGS) $$t || fail=1; \
	done; exit $$fail

# the same core with the vector unit (V_EXT=1, RVV 1.0 Zve32x; docs/vector.md): everything
# sys-test runs (the scalar core with the unit in), then tests/vec: vtrap.S (traps, interrupts and
# page faults in the middle of vector loads and stores, restart from vstart; plain and with
# random memory timing), autovec.c (clang's own vector code), and VRAND_SEEDS random programs
# against Spike when Spike is there ($$SPIKE or PATH). RVV_TESTS=<dir> also runs a built
# riscv-vector-tests suite (tests/vec/rvv_suite.sh says how to build it)
VRAND_SEEDS ?= 20
RVV_TESTS   ?=
.PHONY: sys-vtest
sys-vtest:
	$(MAKE) sys-sim VARIANT=_v SYS_PARAMS='-GV_EXT=1 $(SYS_PARAMS)'
	tests/sys/riscv_tests.sh $(SIM_DIR)/sys_obj_v/sys_sim $(SYS_ARGS)
	@mkdir -p tests/build/rvtests
	riscv64-unknown-elf-gcc -march=rv32ima_zicsr_zifencei_zve32x -mabi=ilp32 -static -nostdlib -nostartfiles \
		-Wl,--no-warn-rwx-segments -Ttests/sys/link.ld tests/vec/vtrap.S -o tests/build/rvtests/vtrap
	$(SIM_DIR)/sys_obj_v/sys_sim +quiet $(SYS_ARGS) tests/build/rvtests/vtrap
	$(SIM_DIR)/sys_obj_v/sys_sim +quiet +rand $(SYS_ARGS) tests/build/rvtests/vtrap
	tests/vec/autovec.sh $(SIM_DIR)/sys_obj_v/sys_sim $(SYS_ARGS)
	@if command -v $${SPIKE:-spike} > /dev/null; then \
		tests/vec/vrand.sh $(SIM_DIR)/sys_obj_v/sys_sim 1 $(VRAND_SEEDS) $(SYS_ARGS) || exit 1; \
	else echo "  SKIP  vrand (no Spike: set SPIKE=<riscv-isa-sim build>/spike)"; fi
	$(if $(RVV_TESTS),tests/vec/rvv_suite.sh $(SIM_DIR)/sys_obj_v/sys_sim $(RVV_TESTS) 3 $(SYS_ARGS))

clean:
	rm -rf $(SIM_DIR)/* $(WAVE_DIR)/* $(FW_BUILD)
