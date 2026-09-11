# Top-level build/sim Makefile for the riscv-core project.
#
# Usage:
#   make sim   MODULE=alu     # build + run rtl/alu.sv + tb/tb_alu.cpp,
#                              # dumps waves/alu.vcd
#   make sim   MODULE=data_mem PARAMS="-GSYNCHRONOUS=1"   # override a
#                              # module's parameters at Verilate time
#   make wave  MODULE=alu     # open waves/alu.vcd in gtkwave
#   make fw                   # build tests/asm/*.S + tests/c/*.c into
#                              # tests/build/*.hex
#   make fwsim                # build the firmware, then run every .hex
#                              # through cpu_top
#   make fwsim TEST=tiny      # build and run just tests/{asm,c}/tiny.*
#   make fwsim FWTRACE=1      # also dump a waveform: waves/<TEST>.vcd, or
#                              # waves/firmware.vcd for a whole-suite run
#                              # (tens of MB - off by default)
#   make test                 # every module testbench, then the firmware
#                              # suite; non-zero exit if anything fails
#   make clean                # remove sim/, waves/ and tests/build
#
# Requires: verilator, a C++ compiler (g++/clang++), gtkwave (for `wave`).
#
# A module can depend on other rtl/*.sv files (e.g. data_mem/instr_mem
# both instantiate base_mem) - list those here so the build picks them up.
#
# riscv_pkg.sv has to reach verilator before anything that imports it, so
# DEPS are listed ahead of the module itself.
PIPE_REGS        := riscv_pkg pipe_if_id pipe_id_ex pipe_ex_mem pipe_mem_wb
CORE_DEPS        := control_unit pc_reg regfile imm_gen target_adder pc_mux alu wb_mux branch_unit forwarding_unit hazard_unit

DEPS_instr_mem   := base_mem
DEPS_data_mem    := base_mem
DEPS_pipe_if_id  := riscv_pkg
DEPS_pipe_id_ex  := riscv_pkg
DEPS_pipe_ex_mem := riscv_pkg
DEPS_pipe_mem_wb := riscv_pkg
DEPS_datapath    := $(PIPE_REGS) $(CORE_DEPS)
DEPS_cpu_top     := $(PIPE_REGS) $(CORE_DEPS) datapath instr_mem data_mem base_mem

# Firmware tests: real assembly and C, built with the riscv64-unknown-elf
# toolchain and linked flat into the 4 KiB the core can address. Each one
# reports through the tohost word, so tb_firmware.cpp needs no per-test
# expectations table.
RISCV      ?= riscv64-unknown-elf-
FW_DIR     := tests
FW_ENV     := $(FW_DIR)/env
FW_BUILD   := $(FW_DIR)/build
FW_CFLAGS  := -march=rv32i -mabi=ilp32 -Os -ffreestanding -nostdlib -nostartfiles               -fno-builtin -ffunction-sections -fdata-sections -Wall -Wextra -I$(FW_ENV)
FW_LDFLAGS := -T $(FW_ENV)/link.ld -Wl,--gc-sections -Wl,--no-warn-rwx-segments -Wl,--fatal-warnings
FW_DEPS    := $(FW_ENV)/crt0.S $(FW_ENV)/link.ld $(FW_ENV)/test.h

FW_ASM_SRC := $(wildcard $(FW_DIR)/asm/*.S)
FW_C_SRC   := $(wildcard $(FW_DIR)/c/*.c)
FW_HEX     := $(patsubst $(FW_DIR)/asm/%.S,$(FW_BUILD)/%.hex,$(FW_ASM_SRC)) \
              $(patsubst $(FW_DIR)/c/%.c,$(FW_BUILD)/%.hex,$(FW_C_SRC))

# TEST=<name> narrows the run to one program; unset means all of them
FW_RUN     := $(if $(TEST),$(FW_BUILD)/$(TEST).hex,$(FW_HEX))

MODULE ?= alu
PARAMS ?=

RTL_DIR  := rtl
TB_DIR   := tb
SIM_DIR  := sim
WAVE_DIR := waves

OBJ_DIR  := $(SIM_DIR)/$(MODULE)_obj
RTL_SRC  := $(addprefix $(RTL_DIR)/,$(addsuffix .sv,$(DEPS_$(MODULE)))) $(RTL_DIR)/$(MODULE).sv
TB_SRC   := $(TB_DIR)/tb_$(MODULE).cpp
VCD_FILE := $(WAVE_DIR)/$(MODULE).vcd
SIM_BIN  := $(OBJ_DIR)/$(MODULE)_sim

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
	verilator --cc --exe --build --trace -Wall -Wno-fatal \
		--top-module $(MODULE) \
		-Mdir $(OBJ_DIR) \
		$(PARAMS) \
		$(RTL_SRC) $(TB_SRC) \
		-o $(MODULE)_sim
	$(SIM_BIN) $(VCD_FILE)

wave:
	@if [ ! -f $(VCD_FILE) ]; then \
		echo "error: $(VCD_FILE) not found - run 'make sim MODULE=$(MODULE)' first"; exit 1; \
	fi
	gtkwave $(VCD_FILE) &

MODULES := alu regfile imm_gen control_unit base_mem instr_mem data_mem            branch_unit forwarding_unit hazard_unit pipe_if_id pipe_id_ex            pipe_ex_mem pipe_mem_wb datapath cpu_top

test:
	@rc=0; mkdir -p $(SIM_DIR); 	for m in $(MODULES); do 		printf '%-18s' $$m; 		if $(MAKE) --no-print-directory sim MODULE=$$m > $(SIM_DIR)/$$m.log 2>&1; 		then grep -h 'results:' $(SIM_DIR)/$$m.log; 		else rc=1; grep -h 'results:' $(SIM_DIR)/$$m.log || echo 'build failed'; fi; 	done; 	echo; 	if $(MAKE) --no-print-directory fwsim > $(SIM_DIR)/firmware.log 2>&1; then :; else rc=1; fi; 	grep -hE '  (PASS|FAIL)|results:' $(SIM_DIR)/firmware.log || echo 'firmware build failed'; 	exit $$rc

fw: $(FW_HEX)

$(FW_BUILD)/%.elf: $(FW_DIR)/asm/%.S $(FW_DEPS)
	@mkdir -p $(FW_BUILD)
	$(RISCV)gcc $(FW_CFLAGS) $(FW_LDFLAGS) $(FW_ENV)/crt0.S $< -o $@ -lgcc

$(FW_BUILD)/%.elf: $(FW_DIR)/c/%.c $(FW_DEPS)
	@mkdir -p $(FW_BUILD)
	$(RISCV)gcc $(FW_CFLAGS) $(FW_LDFLAGS) $(FW_ENV)/crt0.S $< -o $@ -lgcc

$(FW_BUILD)/%.hex: $(FW_BUILD)/%.elf
	$(RISCV)objcopy -O binary $< $(FW_BUILD)/$*.bin
	python3 tools/bin2hex.py $(FW_BUILD)/$*.bin $@

.PRECIOUS: $(FW_BUILD)/%.elf

FW_RTL     := $(addprefix $(RTL_DIR)/,$(addsuffix .sv,$(DEPS_cpu_top))) $(RTL_DIR)/cpu_top.sv
FW_OBJ_DIR := $(SIM_DIR)/firmware_obj
# named after whatever ran, so make wave MODULE=<name> finds it
FW_VCD     := $(WAVE_DIR)/$(if $(TEST),$(TEST),firmware).vcd

fwsim: $(FW_RUN)
	@mkdir -p $(WAVE_DIR)
	verilator --cc --exe --build --trace -Wall -Wno-fatal \
		--top-module cpu_top \
		-Mdir $(FW_OBJ_DIR) \
		$(PARAMS) \
		$(FW_RTL) $(TB_DIR)/tb_firmware.cpp \
		-o firmware_sim
	$(FW_OBJ_DIR)/firmware_sim $(FW_VCD) $(FW_RUN)

clean:
	rm -rf $(SIM_DIR)/* $(WAVE_DIR)/* $(FW_BUILD)
