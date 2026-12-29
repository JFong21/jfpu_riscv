# riscv-core

A 5-stage in-order RV32IM core in SystemVerilog, packaged as a block with a Wishbone
MMIO port so it can drop into other designs. Verified with Verilator, runs assembly
and C built with `riscv64-unknown-elf-gcc`. Board designs live in their own projects
that pull this in as a submodule - see `docs/integration.md`.

Started out single-cycle and got split into IF/ID/EX/MEM/WB later.
`docs/pipeline_5stage_spec.md` is the design it follows.

## The pipeline

In order, with a small branch predictor.

- forwarding into EX from EX/MEM and MEM/WB, EX/MEM wins when both hit
- load-use is the only pipeline stall - one bubble, since there's deliberately no MEM->EX bypass
  (a slow Wishbone slave can also freeze the whole pipeline, see below).
  With `DMEM_SYNC=1` a load's data is never forwarded out of WB either, so the consumer
  right behind a load waits two cycles and the one two behind waits one. That keeps the
  block RAM's read off the EX paths, and that path was what stopped 100 MHz.
  The consumer waits in EX, not ID: the check uses only pipeline flops, so a block-RAM
  instruction memory's read never reaches the PC enable (same bubbles as checking in ID)
- branches and jumps resolve in EX with their own comparator. A 32-entry branch target buffer
  (`rv32i_btb`) predicts taken branches and `jal` in IF, so a correctly predicted one costs
  nothing; a wrong guess, or a taken branch it doesn't know yet, costs two flushed slots. EX checks
  every prediction. 9-18% fewer cycles on the SoC firmware. See `docs/branch_prediction.md`
- `lui`/`jal`/`jalr`/`auipc` writeback values get folded into the EX result, so
  forwarding them works like anything else
- the register file reads write-first, which is what covers a producer and consumer three apart
- machine-mode traps and interrupts, taken in EX: Zicsr, the M-mode CSRs and counters,
  illegal-instruction/`ecall`/`ebreak` and misaligned load/store/jump exceptions, `mret`,
  software/timer/external interrupts, and a CLINT-style timer. See `docs/interrupts.md`
- the M extension in EX (`rv32i_mdu`): multiply in 4 extra cycles on four DSP-sized partial
  products, divide/remainder in 35 (restoring, one bit a cycle). IF/ID/EX wait for it while
  MEM and WB drain. `M_EXT=0` leaves it out. See `docs/m_extension.md`
- JTAG debug (`DEBUG=1`): a RISC-V External Debug 0.13.2 debug module and JTAG port, so stock
  OpenOCD + GDB halt, step, set breakpoints and watchpoints (2 hardware triggers), read and
  write registers and memory, and load programs. `make debug-test` runs a GDB session against
  the simulation. See `docs/debug.md`
- instruction and data caches (`ICACHE_SETS`, `DCACHE_SETS`) in front of a big slow memory on
  a 128-bit line port (DDR2 in the SoC): direct mapped, 16-byte lines, a hit costs nothing, an
  instruction miss refetches like a predicted branch, a data miss holds the pipeline from WB.
  Write-back or write-through (`DC_WB`). `fence.i` (Zifencei) cleans the data cache and
  invalidates the instruction cache. See `docs/caches.md`
- neural-network instructions (Xjfnn, custom-0): `nn.mac` adds four int8 x int8 products into
  one of four accumulators inside `rv32i_nnu`, one per cycle; `nn.acc` and `nn.rq` read an
  accumulator back (raw, or requantized to int8 like the CNN accelerator) and load the next
  value. The SoC's software MNIST CNN runs 18x faster with them. `NN_EXT=0` leaves them out.
  See `docs/nn_extension.md`
- single-precision floating point, the F extension (`F_EXT`, off by default): `rv32i_fpu`
  does every F instruction in hardware with full IEEE 754 (five rounding modes, flags,
  subnormals, fused multiply-add with one rounding), 32 f registers, `fcsr` and `mstatus.FS`
  for lazy context switching, f registers in the debugger. The SoC's float benchmark runs
  10.5x faster than soft-float with bit-identical results. See `docs/f_extension.md`
- vectors, the RISC-V V extension 1.0 in its embedded integer profile Zve32x (`V_EXT`, off by
  default): `rv32i_vec`, VLEN 128, four 32-bit lanes, every Zve32x instruction (all load/store
  kinds incl. segment and fault-only-first, integer, fixed point, widening, reductions,
  permutations), `mstatus.VS`. Loads and stores stop at a faulting element or for an interrupt
  and resume from `vstart`; arithmetic finishes in the background. Checked against Spike and
  riscv-vector-tests (1111/1111); stock gcc/clang build for it. See `docs/vector.md`. Not timing-closed: with it on, the core is estimated at ~13.5 ns (~74 MHz), so a
  `V_EXT = 1` build does not meet the SoC's 100 MHz yet. `formal/vls.sby` checks how loads and
  stores stop and restart
- supervisor and user modes, Sv32 virtual memory and atomics (`MMU`, `A_EXT`): trap and
  interrupt delegation, the S CSRs, `satp`, 8-entry instruction and data TLBs with megapages and
  a hardware page-table walker that reads through the data cache, `sfence.vma`, `lr`/`sc` and
  the AMOs. Enough for a Unix-like kernel: the SoC boots xv6 on it. riscv-tests (including the
  `v` environment, user mode under paging) pass with `make sys-test`. See `docs/mmu.md`
- several harts (`HARTS`, `HART_ID`): coherent write-through data caches with snoop
  invalidation through `rv32i_coh`, a bus lock for `lr`/`sc` and the AMOs, fences, and a shared
  CLINT (`rv32i_clint`) for per-hart timers and inter-processor interrupts. The SoC boots xv6 on
  two harts. See `docs/smp.md`

- dual issue (`ISSUE = 2`, off by default): two lanes, two instructions fetched, issued and
  retired a cycle, in order, with precise traps. 1.23x fewer cycles on CoreMark, 1.06x to 1.43x on
  the SoC firmware, at a slower clock (roughly the same run time, by open-source estimates). See `docs/dual_issue.md`

- out of order (`OOO = 1`, off by default): two instructions fetched, renamed and committed a
  cycle, run in between as soon as their operands are ready (reorder buffer, issue queue,
  load/store queue, branch checkpoints), precise traps. 1.34x fewer cycles than the
  single-issue core on CoreMark (dual issue: 1.23x), but at a clock about 1.4x slower
  (open-source estimates), so no faster in seconds, for 6x the single-issue core's LUTs. See `docs/out_of_order.md`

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
| `V_EXT` / `VLANES` | 0 / 4 | vectors, RVV 1.0 Zve32x, VLEN 128 (`rv32i_vec`); `VLANES` elements a cycle (1, 2, 4, 8, 16), `docs/vector.md` |
| `BTB_ENTRIES` | 32 | branch target buffer entries (a power of two), 0 = no predictor, `docs/branch_prediction.md` |
| `ISSUE` | 1 | 2 = dual-issue (`rv32i_dual`: two instructions a cycle, in order). Needs `IMEM_SYNC = 1`, `DEBUG = 0`, no caches, `MMU = A_EXT = F_EXT = V_EXT = 0`, `HARTS = 1`, `docs/dual_issue.md` |
| `OOO` | 0 | 1 = out of order (`rv32i_ooo`). Needs `ISSUE = 1`, `IMEM_SYNC = 1`, `DEBUG = 0`, no caches, `MMU = A_EXT = F_EXT = V_EXT = 0`, `HARTS = 1`, `docs/out_of_order.md` |
| `IOMEM_LO` / `IOMEM_HI` | 0 / 0 | `OOO = 1`: IO addresses whose reads have no side effects (bits 31:24 in `[LO, HI)`); loads there may go early |
| `RF_RESET` | 1 | clear the integer registers at reset. 0: no reset, so they fit in LUT RAM (~1,100 fewer LUTs, 990 fewer flip-flops; their values after reset are undefined, as the spec allows). Single issue only (`ISSUE = 1`, `OOO = 0`; anything else stops the build). Tested by `make test` (random registers before every program) and the `rf0_*` tasks in `formal/isa.sby` |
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

Everything the core exports is prefixed `rv32i_` - all 21 modules and the
`rv32i_pkg` package - so it will not collide with an `alu` or `regfile` of your own.
There are no global `` `define ``s; the encodings live in the package.

Ports and parameters are the contract. Anything that changes them gets a minor
version bump and a line in the changelog.

## Layout

```
rtl/              the CPU block, no board knowledge. every module is rv32i_ prefixed
  rv32i_core.sv           datapath + memories + dbus, Wishbone port out
  rv32i_dbus.sv           MEM-stage access -> data memory or Wishbone, read back in WB
  rv32i_datapath.sv       IF/ID/EX/MEM/WB wired together
  rv32i_pkg.sv            pipeline payloads, opcode/ALU encodings, load-store lane helpers
  rv32i_pipe_*.sv         the four stage boundaries
  rv32i_forwarding_unit.sv  EX operand select
  rv32i_hazard_unit.sv    load-use stall, redirect flush
  rv32i_branch_unit.sv    taken/not-taken, in EX
  rv32i_base_mem.sv       byte-write-enable memory; data_mem and instr_mem wrap it
  rv32i_alu rv32i_control_unit rv32i_imm_gen rv32i_regfile rv32i_pc_reg
  rv32i_pc_mux rv32i_wb_mux rv32i_target_adder
sw/               crt0 + linker script for programs on the core, no test hooks
rv32i_core.f      the rtl file list, dependency order - what a consumer compiles
rv32i_core.tcl    sources that list into a Vivado design
tb/               verilator C++ testbenches, one per module, plus reference models
tests/asm/        assembly tests
tests/c/          C tests
tests/env/        crt0, linker script, test.h
tests/hand_asm/   hand-encoded hex, from before the toolchain existed
docs/             integration guide, control unit and pipeline specs
formal/           ISA-level formal checks (SymbiYosys), riscv-formal style, see formal/README.md
tools/            bin2hex.py
sim/ waves/       build output and VCDs (gitignored)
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

- the block RAM configs haven't been through Vivado yet. The LUTRAM one has, and
  missed 100 MHz by 0.195 ns before the branch comparator went in
- a PLIC, debug mode, a Wishbone timeout/err
- Vivado timing and utilization with the M extension (`rv32i_mdu`) and the bus-wait stall

## References

- [RV32I unprivileged ISA spec](https://github.com/riscv/riscv-isa-manual)
- [riscv-tests](https://github.com/riscv-software-src/riscv-tests)
- [Verilator docs](https://verilator.org)
