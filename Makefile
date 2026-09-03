# Top-level build/sim Makefile for the riscv-core project.
#
# Usage:
#   make sim   MODULE=alu     # build + run rtl/alu.sv + tb/tb_alu.cpp,
#                              # dumps waves/alu.vcd
#   make sim   MODULE=data_mem PARAMS="-GSYNCHRONOUS=1"   # override a
#                              # module's parameters at Verilate time
#   make wave  MODULE=alu     # open waves/alu.vcd in gtkwave
#   make clean                # remove sim/ and waves/ contents
#
# Requires: verilator, a C++ compiler (g++/clang++), gtkwave (for `wave`).
#
# A module can depend on other rtl/*.sv files (e.g. data_mem/instr_mem
# both instantiate base_mem) - list those here so the build picks them up.
DEPS_instr_mem := base_mem
DEPS_data_mem  := base_mem
DEPS_datapath  := control_unit pc_reg regfile imm_gen target_adder pc_mux alu wb_mux
DEPS_cpu_top   := datapath instr_mem data_mem base_mem control_unit pc_reg regfile imm_gen target_adder pc_mux alu wb_mux

MODULE ?= alu
PARAMS ?=

RTL_DIR  := rtl
TB_DIR   := tb
SIM_DIR  := sim
WAVE_DIR := waves

OBJ_DIR  := $(SIM_DIR)/$(MODULE)_obj
RTL_SRC  := $(RTL_DIR)/$(MODULE).sv $(addprefix $(RTL_DIR)/,$(addsuffix .sv,$(DEPS_$(MODULE))))
TB_SRC   := $(TB_DIR)/tb_$(MODULE).cpp
VCD_FILE := $(WAVE_DIR)/$(MODULE).vcd
SIM_BIN  := $(OBJ_DIR)/$(MODULE)_sim

.PHONY: sim wave clean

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

clean:
	rm -rf $(SIM_DIR)/* $(WAVE_DIR)/*
