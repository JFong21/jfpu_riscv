# riscv-core

A 5-stage in-order RV32I core in SystemVerilog. Verified with Verilator, runs
assembly and C built with `riscv64-unknown-elf-gcc`. Meant for a Digilent Nexys
A7-100T (Artix-7 XC7A100T) eventually — it simulates clean, but it hasn't been
near Vivado yet.

Started out single-cycle and got split into IF/ID/EX/MEM/WB later.
`docs/pipeline_5stage_spec.md` is the design it follows.

## The pipeline

In order, no branch prediction.

- forwarding into EX from EX/MEM and MEM/WB, EX/MEM wins when both hit
- load-use is the only stall - one bubble, since there's deliberately no MEM->EX bypass
- branches and jumps resolve in EX, so a taken one costs two flushed slots
- `lui`/`jal`/`jalr`/`auipc` writeback values get folded into the EX result, so
  forwarding them works like anything else
- regfile reads write-first, which is what covers a producer and consumer three apart

## Layout

```
rtl/              the CPU
  riscv_pkg.sv          pipeline register payloads, one struct per boundary
  datapath.sv           IF/ID/EX/MEM/WB wired together
  cpu_top.sv            datapath + instr_mem + data_mem, clk/rst_n only
  pipe_*.sv             the four stage boundaries
  forwarding_unit.sv    EX operand select
  hazard_unit.sv        load-use stall, redirect flush
  branch_unit.sv        taken/not-taken, in EX
  base_mem.sv           byte-write-enable memory; data_mem and instr_mem wrap it
  alu control_unit imm_gen regfile pc_reg pc_mux wb_mux target_adder
tb/               verilator C++ testbenches, one per module, plus reference models
tests/asm/        assembly tests
tests/c/          C tests
tests/env/        crt0, linker script, test.h
tests/hand_asm/   hand-encoded hex, from before the toolchain existed
docs/             control unit and pipeline specs
tools/            bin2hex.py
sim/ waves/       build output and VCDs (gitignored)
constraints/      Nexys A7 .xdc - placeholder, nothing wired up yet
```

## Running it

```sh
make test
```

16 module testbenches, then the firmware suite. Non-zero exit if anything fails.
This is the one to run before committing.

One module at a time:

```sh
make sim MODULE=alu                                # build, run, dump waves/alu.vcd
make sim MODULE=data_mem PARAMS="-GSYNCHRONOUS=1"  # override a parameter at Verilate time
make wave MODULE=alu                               # open the vcd
```

`MODULE` needs both `rtl/<name>.sv` and `tb/tb_<name>.cpp` to exist. Anything the
module instantiates has to be listed in `DEPS_<name>` in the Makefile, or
verilator won't see it.

Firmware:

```sh
make fw                # tests/asm/*.S + tests/c/*.c -> tests/build/*.hex
make fwsim             # build those, then run every one on cpu_top
make fwsim TEST=tiny   # just the one
make fwsim FWTRACE=1   # dump a waveform too. tens of MB, so it's off by default
```

`make clean` wipes `sim/`, `waves/` and `tests/build`.

## Toolchain

verilator, g++, gtkwave, and the RISC-V cross compiler:

```sh
sudo apt install verilator build-essential gtkwave \
                 gcc-riscv64-unknown-elf picolibc-riscv64-unknown-elf
```

On Windows this runs under WSL. WSL2 wants virtualization enabled in the BIOS; if
that isn't available WSL1 needs none and is fine for CLI compile tools, which is
what this was built on. Run gtkwave natively on Windows against the same `waves/`
directory rather than fighting with GUI passthrough.

Different cross-compiler prefix: `make fw RISCV=riscv32-unknown-elf-`.

## Tests

Two layers.

`tb/` checks each block on its own — directed vectors for the edge cases, then
randomized stimulus run in lockstep against a C++ reference model written
independently of the RTL, so a shared misreading of the spec doesn't cancel out.
`forwarding_unit` and `hazard_unit` have a small enough input space to sweep
exhaustively, so they are.

`tests/` runs real programs on the whole core, and they check themselves. See
`tests/README.md` for how a test reports and how to add one, and
`tests/hand_asm/README.md` for what each hand-encoded pipeline program is trying
to catch.

## Not done

- synthesis. `constraints/nexys_a7_100t.xdc` is commented-out boilerplate and
  `cpu_top` has no board I/O past clk and rst_n
- `riscv-tests` compliance binaries
- `instr_mem` is `SYNCHRONOUS=0`, so it infers LUTRAM instead of BRAM. Flipping it
  restructures IF (the BRAM output register becomes the IF/ID boundary) and moves
  redirect timing, so that decision belongs before Vivado, not after
- no CSRs. `ecall`/`ebreak`/`fence` decode to nops, so nothing can lean on traps

## References

- [RV32I unprivileged ISA spec](https://github.com/riscv/riscv-isa-manual)
- [riscv-tests](https://github.com/riscv-software-src/riscv-tests)
- [Verilator docs](https://verilator.org)
