# Changelog

Versions are tags in this repo. A consumer pins one. Ports or parameters changing
means a minor bump while this is still 0.x.

## Unreleased

- closes 100 MHz post-route on the Artix-7 100T (see the PR for the per-config numbers).
  The IF/ID and ID/EX flushes only clear the control bits, so `redirect_taken`
  stays off the payload flops. With `DMEM_SYNC=1` a load's data is no longer
  forwarded from WB: its consumer stalls in ID until the register file's write-first
  bypass can supply it. That's one extra bubble for a consumer one or two behind a load
  (+1% cycles on the firmware suite, +3% on load-heavy random code)
- `scripts/ooc_impl.tcl` places and routes an OOC checkpoint, and `IMPL=1 scripts/ooc_sweep.sh`
  runs it for all four configs
- `dv/`: cocotb + pyuvm testbench with an ISS scoreboard and constrained-random programs
- `formal/`: SymbiYosys ISA checks in the style of riscv-formal (insn, reg, pc, liveness,
  no wrong-path stores) for all four memory configs, and `formal/mutate.py`, which injects
  six pipeline bugs and checks each is caught. No RTL change
- the in-repo Nexys A7 demo is gone. board designs are separate projects that add
  this repo as a submodule, which is what `docs/integration.md` describes - keeping
  a second copy of gpio/xdc here only made the two drift

## v0.1.0

- every module and the package are `rv32i_` prefixed now, and `cpu_top` is
  `rv32i_core`. the opcode/ALU/immediate `` `define ``s became `rv32i_pkg`
  constants, so the core exports no global macros
- `rv32i_core` gained a Wishbone B4 pipelined master for MMIO, with
  `IO_BASE`/`IO_MASK` deciding what goes out to it (`rv32i_dbus.sv`)
- `IMEM_SYNC`/`DMEM_SYNC` pick LUTRAM or block RAM per memory, same cycle timing
  either way. `IMEM_WORDS`/`DMEM_WORDS` set the depths
- data memory takes `DMEM_HEXFILE`, so `.rodata`/`.data` survive on hardware
- branches resolve with their own comparator instead of the ALU flags, which was
  the critical path
- `rv32i_core` has no board I/O at all now. board designs are separate projects that
  add this repo as a submodule
- `rv32i_core.f` / `rv32i_core.tcl` for consumers, checked by `make test`
- `sw/` holds a portable crt0 and linker script, so firmware for a real design no
  longer has to borrow the test harness in `tests/env`
