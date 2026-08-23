# Top-level build/sim Makefile for the riscv-core project.
#
# Usage:
#   make sim   MODULE=alu     # build + run rtl/alu.sv + tb/tb_alu.cpp,
#                              # dumps waves/alu.vcd
#   make wave  MODULE=alu     # open waves/alu.vcd in gtkwave
#   make clean                # remove sim/ and waves/ contents
#
# Requires: verilator, a C++ compiler (g++/clang++), gtkwave (for `wave`).

MODULE ?= alu

RTL_DIR  := rtl
TB_DIR   := tb
SIM_DIR  := sim
WAVE_DIR := waves

OBJ_DIR  := $(SIM_DIR)/$(MODULE)_obj
RTL_SRC  := $(RTL_DIR)/$(MODULE).sv
TB_SRC   := $(TB_DIR)/tb_$(MODULE).cpp
VCD_FILE := $(WAVE_DIR)/$(MODULE).vcd
SIM_BIN  := $(OBJ_DIR)/$(MODULE)_sim

.PHONY: sim wave clean

sim:
	@if [ ! -f $(RTL_SRC) ]; then \
		echo "error: $(RTL_SRC) not found (set MODULE=<name> to match rtl/<name>.sv)"; exit 1; \
	fi
	@if [ ! -f $(TB_SRC) ]; then \
		echo "error: $(TB_SRC) not found (set MODULE=<name> to match tb/tb_<name>.cpp)"; exit 1; \
	fi
	@mkdir -p $(WAVE_DIR)
	verilator --cc --exe --build --trace -Wall \
		--top-module $(MODULE) \
		-Mdir $(OBJ_DIR) \
		-CFLAGS "-DVCD_PATH=\"$(VCD_FILE)\"" \
		$(RTL_SRC) $(TB_SRC) \
		-o $(MODULE)_sim
	$(SIM_BIN)

wave:
	@if [ ! -f $(VCD_FILE) ]; then \
		echo "error: $(VCD_FILE) not found - run 'make sim MODULE=$(MODULE)' first"; exit 1; \
	fi
	gtkwave $(VCD_FILE) &

clean:
	rm -rf $(SIM_DIR)/* $(WAVE_DIR)/*
