# Changelog

Versions are tags in this repo. A consumer pins one. Ports or parameters changing
means a minor bump while this is still 0.x.

## Unreleased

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
- board-specific code moved to `boards/nexys_a7/`; `rv32i_core` has no board I/O
- `rv32i_core.f` / `rv32i_core.tcl` for consumers, checked by `make test`
- `sw/` holds a portable crt0 and linker script, so firmware for a real design no
  longer has to borrow the test harness in `tests/env`
