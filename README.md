# riscv-core

A single-cycle RV32I RISC-V CPU written in SystemVerilog, developed and
verified with Verilator, and targeting the Digilent **Nexys A7-100T**
(Xilinx Artix-7 XC7A100T) FPGA board.

## Goal

Build a correct, understandable single-cycle RV32I core from the ground
up: ALU → register file → immediate generator → control unit → wired-up
datapath → running a hand-assembled program → (eventually) real programs
compiled with `riscv-gnu-toolchain` and validated against `riscv-tests`.
Simulation is done per-module with Verilator before anything is wired
together, so each piece is verified in isolation.

## Directory layout

```
riscv-core/
├── rtl/           SystemVerilog design files (the actual CPU)
│   ├── alu.sv            combinational ALU
│   ├── regfile.sv        32x32-bit register file, x0 hardwired to 0
│   ├── imm_gen.sv         I/S/B/U/J immediate decode + sign-extend
│   ├── control_unit.sv    opcode/funct3/funct7 -> control signals
│   ├── pc_reg.sv           program counter register
│   ├── datapath.sv         top-level: wires the above together
│   └── cpu_top.sv           FPGA-facing top module (clk/rst_n ports)
├── tb/             Verilator C++ testbenches, one per module
├── tests/hand_asm/  Hand-assembled hex test programs
├── sim/             Verilator build output (gitignored)
├── waves/           VCD waveform dumps (gitignored)
├── constraints/     Nexys A7 .xdc constraints (for later, real hardware)
├── Makefile
└── README.md
```

Every RTL module currently in `rtl/` is a **stub**: correct port list,
no real logic yet. That's intentional — see the build order below.

## Toolchain

Requires: `verilator`, a C++ compiler (`g++` or `clang++`), and `gtkwave`
(for viewing waveforms).

```sh
# Ubuntu/Debian
sudo apt update
sudo apt install verilator gtkwave build-essential
```

If you're on Windows without a native verilator build, the practical
path is WSL:

```sh
# WSL2 (needs virtualization enabled in BIOS/firmware + Hyper-V/"Virtual
# Machine Platform" Windows feature)
wsl --install -d Ubuntu

# If virtualization can't be enabled on your hardware, WSL1 works too
# (no virtualization required) and is fine for CLI compile tools:
wsl --set-default-version 1
wsl --install -d Ubuntu

# Then inside Ubuntu, once first-run user setup is done:
sudo apt update && sudo apt install -y verilator gtkwave build-essential
```

Check versions:

```sh
verilator --version
g++ --version      # or clang++ --version
gtkwave --version
```

## Building and running a simulation

Each module gets built and simulated independently against its own
testbench in `tb/`:

```sh
make sim MODULE=alu
```

This runs `verilator --cc --exe --build --trace` on `rtl/alu.sv` +
`tb/tb_alu.cpp`, builds the resulting C++ model, runs it, and — because
`--trace` is always on — writes a waveform to `waves/alu.vcd`
automatically. The testbench prints a pass/fail count at the end and
exits non-zero on any failure.

Swap `MODULE=` for any of `alu`, `regfile`, `imm_gen`, `datapath` (a
testbench must exist at `tb/tb_<MODULE>.cpp` and RTL at
`rtl/<MODULE>.sv`).

## Viewing waveforms

```sh
make wave MODULE=alu
```

Opens `waves/alu.vcd` in gtkwave.

## Cleaning up

```sh
make clean
```

Removes everything under `sim/` and `waves/`.

## Build order

Work through these in order — each step assumes the previous one is
implemented and passing its own testbench:

- [ ] **ALU** (`rtl/alu.sv`, `tb/tb_alu.cpp`) — all RV32I ALU ops, done combinationally
- [ ] **Register file** (`rtl/regfile.sv`, `tb/tb_regfile.cpp`) — x0 hardwired to zero, synchronous write
- [ ] **Immediate generator** (`rtl/imm_gen.sv`, `tb/tb_imm_gen.cpp`) — I/S/B/U/J formats, sign-extended
- [ ] **Control unit** (`rtl/control_unit.sv`) — decode opcode/funct3/funct7 into datapath control signals
- [ ] **Datapath integration** (`rtl/datapath.sv`, `tb/tb_datapath.cpp`) — wire pc_reg + alu + regfile + imm_gen + control_unit together
- [ ] **Hand-assembled test program** (`tests/hand_asm/`) — hand-encode a small RV32I program, run it through the integrated datapath, confirm register/memory state by hand

Later, once `riscv-gnu-toolchain` is set up: compile real test programs,
then validate against
[`riscv-tests`](https://github.com/riscv-software-src/riscv-tests) for
ISA compliance, then move on to `constraints/` + Vivado to bring it up
on the actual Nexys A7-100T.

## References

- [RV32I unprivileged ISA spec (riscv/riscv-isa-manual)](https://github.com/riscv/riscv-isa-manual)
- [riscv-tests (riscv-software-src/riscv-tests)](https://github.com/riscv-software-src/riscv-tests) — for later ISA compliance testing
- [Verilator documentation](https://verilator.org)
