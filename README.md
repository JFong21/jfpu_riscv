# riscv-core

A 5-stage in-order RV32IM core in SystemVerilog, with a Wishbone port so it can drop into other
designs. It runs assembly and C built with `riscv64-unknown-elf-gcc`.

It started out single-cycle and got split into IF/ID/EX/MEM/WB later;
`docs/pipeline_5stage_spec.md` is the design it follows. Board designs live in their own projects
and pull this in as a submodule. [jfpu-cnn-soc](https://github.com/JFong21/jfpu-cnn-soc) is the
main one.

## The pipeline

- Results forward into EX from EX/MEM and MEM/WB. A load followed by its consumer costs one
  bubble, or two with block RAM data memory (`DMEM_SYNC=1`).
- Branches resolve in EX. A 32-entry branch target buffer predicts branches and `jal`, and a wrong
  guess costs two slots.
- Traps and interrupts are precise and taken in EX, machine mode by default.
- A slow Wishbone slave stalls the whole pipeline until it acks.

With `DMEM_SYNC=1`, load data is never forwarded out of WB. The path from the block RAM through the
forwarding mux was what kept those builds under 100 MHz, and the extra bubble costs about 1% on
the firmware suite.

## Options

Each has its own page with the design, the tests and what isn't confirmed.

| | default | |
|---|---|---|
| M extension | on | 4 extra cycles to multiply, 35 to divide ([docs](docs/m_extension.md)) |
| int8 dot-product instructions | on | custom opcodes for small neural networks ([docs](docs/nn_extension.md)) |
| branch predictor | on | 9-18% fewer cycles on the SoC firmware ([docs](docs/branch_prediction.md)) |
| JTAG debug | off | works with stock OpenOCD and GDB ([docs](docs/debug.md)) |
| caches | off | direct mapped, for running out of DDR2 ([docs](docs/caches.md)) |
| S/U modes, Sv32, atomics | off | enough to boot xv6 ([docs](docs/mmu.md)) |
| F extension | off | single precision, checked against SoftFloat ([docs](docs/f_extension.md)) |
| two harts | off | snooping write-through caches ([docs](docs/smp.md)) |
| dual issue | off | 1.23x fewer CoreMark cycles, but a slower clock, so about the same run time ([docs](docs/dual_issue.md)) |

## Timing

Vivado 2023.2, post-route, out of context, XC7A100T-1 at 100 MHz. Worst register-to-register slack:

| instruction / data memory | slack | LUTs / FFs / BRAM |
|---|---|---|
| LUTRAM / LUTRAM | +0.256 ns | 2562 / 1483 / 0 |
| block RAM / LUTRAM | +0.110 ns | 2387 / 1451 / 1 |
| LUTRAM / block RAM | +0.404 ns | 1805 / 1435 / 1 |
| block RAM / block RAM | +0.175 ns | 1677 / 1403 / 2 |

That's the RV32I core before traps, the M extension and everything after it went in. The current
core hasn't been through this sweep again. `IMPL=1 bash scripts/ooc_sweep.sh` reruns it.

## Using it

`rv32i_core` is the block. Ports are `clk`, `rst_n`, `irq_ext_i` (the machine external
interrupt, tie to 0 if unused), a Wishbone B4 pipelined master, and the JTAG debug port
(`dbg_rst_n`, `jtag_tck/tms/tdi/tdo`, `ndmreset_o`: tie the inputs to 0 and `dbg_rst_n` to
`rst_n` when `DEBUG=0`).

| parameter | default | |
|---|---|---|
| `IMEM_HEXFILE` / `DMEM_HEXFILE` | | program image for each memory, normally the same file |
| `IMEM_WORDS` / `DMEM_WORDS` | 1024 | memory depth in 32-bit words |
| `IMEM_SYNC` / `DMEM_SYNC` | 0 | 0 = LUTRAM, 1 = block RAM. same cycle timing either way |
| `IO_BASE` / `IO_MASK` | `0x1000_0000` / `0xF000_0000` | an address is MMIO when `(addr & IO_MASK) == IO_BASE` |
| `TIMER_EN` / `TIMER_BASE` | 1 / `0x1F00_0000` | the core's own mtime/mtimecmp/msip, 64 KiB that never reach the bus |
| `TIMER_DIV` | 1 | mtime counts every `TIMER_DIV` clocks |
| `M_EXT` | 1 | the M extension (hardware multiply and divide), `docs/m_extension.md` |
| `NN_EXT` | 1 | the neural-network instructions (custom-0, `rv32i_nnu`), `docs/nn_extension.md` |
| `F_EXT` | 0 | the F extension (single-precision floating point, `rv32i_fpu`), `docs/f_extension.md` |
| `BTB_ENTRIES` | 32 | branch target buffer entries (a power of two), 0 = no predictor, `docs/branch_prediction.md` |
| `ISSUE` | 1 | 2 = dual-issue (`rv32i_dual`: two instructions a cycle, in order). Needs `IMEM_SYNC = 1`, `DEBUG = 0`, no caches, `MMU = A_EXT = F_EXT = 0`, `HARTS = 1`, `docs/dual_issue.md` |
| `DEBUG` / `JTAG_IDCODE` | 0 / `0x1DEB_0001` | JTAG debug module (`rv32i_dm`, `rv32i_dtm`), `docs/debug.md` |
| `ICACHE_SETS` / `DCACHE_SETS` | 0 / 0 | cache lines (16 bytes each, a power of two), 0 = no cache; both or neither; need `IMEM_SYNC = DMEM_SYNC = 1`, `docs/caches.md` |
| `MMU` | 0 | S and U modes, delegation, Sv32 paging (needs both caches, `ICACHE_SETS` <= 256), `docs/mmu.md` |
| `A_EXT` | 0 | the A extension (`lr.w`, `sc.w`, AMOs), `docs/mmu.md` |
| `ITLB_ENTRIES` / `DTLB_ENTRIES` | 8 / 8 | TLB entries with `MMU=1` |
| `HARTS` / `HART_ID` | 1 / 0 | harts sharing memory, and which one this is (`mhartid`). `HARTS > 1` needs the data cache, `DC_WB = 0`, `TIMER_EN = 0`, and `rv32i_coh` + `rv32i_clint` outside, `docs/smp.md` |
| `DC_WB` | 1 | data cache write-back + allocate (1) or write-through + no-allocate (0) |
| `CACHE_BASE` / `CACHE_MASK` / `CACHE_ABITS` | `0x8000_0000` / `0xF800_0000` / 27 | the cached region, `(addr & CACHE_MASK) == CACHE_BASE` (the IO window wins), and the memory's address bits |

Everything that isn't MMIO is RAM, aliased into the 4 KiB it has.

The bus: a request is `stb` from the MEM stage, `cyc` holds through the ack, and the
read data comes back to the CPU in WB. A slave that acks on the very next cycle costs
nothing; a slow one raises `stall_i` or acks later, and the whole pipeline waits for it
(one cycle per wait cycle, docs/interrupts.md). One access is in flight at a time, and a
slave that never acks hangs the core. `docs/integration.md` has a minimal slave to copy.

### Dropping it into another project

**`docs/integration.md` is the full guide** - ports, the bus contract, writing a
peripheral, firmware, synthesis notes. The short version:

Add this repo as a submodule and compile the file list - don't copy `rtl/` around,
or the two drift.

```sh
git submodule add <url> ip/riscv-core
git -C ip/riscv-core checkout v0.1.0      # pin a tag, bump it deliberately
```

| flow | how |
|---|---|
| Vivado | `source ip/riscv-core/rv32i_core.tcl` in your build script |
| Verilator | `verilator -F ip/riscv-core/rv32i_core.f ...` |
| anything else | read `rv32i_core.f`, it's one path per line in dependency order |

`-F`, not `-f`: the paths in the list are relative to the list itself, and `-F` is
the flag that resolves them that way. With `-f` they'd be taken as relative to
wherever you invoked the tool and none of them would be found. Same reason the Tcl
script resolves against its own location. For a tool with no equivalent, prefix each
line with the submodule path or `cd` into it first.

`make filelist` regenerates that list, and `make test` fails if it is out of date,
so a new file cannot go missing for consumers.

Firmware for your own design builds against `sw/` - a plain `crt0.S` and linker
script with no test hooks, and `sw/README.md` has the compile line. `tests/env` is
the other environment in the repo, and it only suits programs running under
`tb_firmware`.

Everything the core exports is prefixed `rv32i_` - every module and the
`rv32i_pkg` package - so it will not collide with an `alu` or `regfile` of your own.
There are no global `` `define ``s; the encodings live in the package.

Ports and parameters are the contract. Anything that changes them gets a minor
version bump and a line in the changelog.

## Layout

```
rtl/          the core, no board knowledge
sw/           crt0 and linker script for programs on the core
tb/           Verilator C++ testbenches, one per module, with reference models
tests/        assembly and C programs that run on the core and check themselves
dv/           cocotb/pyuvm testbench with an instruction set simulator as scoreboard
formal/       SymbiYosys checks, riscv-formal style
docs/         integration guide, pipeline spec, one page per option
scripts/      Vivado out-of-context builds
rv32i_core.f, rv32i_core.tcl    the file list, for Verilator and Vivado
```

## Running it

```sh
make test
```

Every module testbench, then datapath, core and the firmware suite under all
four memory configs. Non-zero exit if anything fails. This is the one to run
before committing.

For the deeper check, `make -C dv regress` runs the cocotb/pyuvm testbench. It
scoreboards every instruction against a Python ISS and runs constrained-random
programs. See `dv/README.md`.

For a check that covers *every* instruction sequence up to 12 cycles from reset (20 for
the register checks) rather than sampled ones, `formal/run_all.sh 4` runs the formal ISA checks (RVFI-style: each retired
instruction against the RV32I spec, register and pc consistency, no deadlock, no wrong-path
stores) in all four memory configs. About 12 minutes on 4 cores. See `formal/README.md`.

One module at a time:

```sh
make sim MODULE=rv32i_alu                                # build, run, dump waves/rv32i_alu.vcd
make sim MODULE=rv32i_data_mem PARAMS="-GSYNCHRONOUS=1"  # override a parameter at Verilate time
make sim MODULE=rv32i_core IMEM_SYNC=1 DMEM_SYNC=1    # pick the memory style
make wave MODULE=rv32i_alu                               # open the vcd
```

`MODULE` needs both `rtl/<name>.sv` and `tb/tb_<name>.cpp` to exist. Anything the
module instantiates has to be listed in `DEPS_<name>` in the Makefile, or
verilator won't see it.

Firmware:

```sh
make fw                # tests/asm/*.S + tests/c/*.c -> tests/build/*.hex
make fwsim             # build those, then run every one on rv32i_core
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
`rv32i_forwarding_unit` and `rv32i_hazard_unit` have a small enough input space to sweep
exhaustively, so they are.

`tests/` runs real programs on the whole core, and they check themselves. See
`tests/README.md` for how a test reports and how to add one, and
`tests/hand_asm/README.md` for what each hand-encoded pipeline program is trying
to catch.

`make sys-test` builds a core with `MMU=1 A_EXT=1` and caches (`tb/tb_sys.cpp`, an ELF loader
and a DDR-like memory model) and runs riscv-tests (fetched at a pinned commit; the `p` and `v`
environments) and the directed `tests/sys/*.S`. `docs/mmu.md` lists what is skipped and why.
`make sys-coh-test` runs the same on the core built as one of two harts (`HARTS=2`, the
bus lock granted by `tb_sys`; `docs/smp.md`).

## Not done

- Vivado timing for the current core, with traps and the M extension in
- a PLIC, and a Wishbone timeout or error response

## References

- [RISC-V ISA manual](https://github.com/riscv/riscv-isa-manual)
- [riscv-tests](https://github.com/riscv-software-src/riscv-tests)
- [Verilator docs](https://verilator.org)
