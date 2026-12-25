# Coverage status, rv32i_core

Measured with `make -C dv cov-regress` (defaults: the 22-program firmware suite,
50 random programs and 20 reset scenarios per memory config, all four configs),
Verilator 5.020, cocotb 1.9.2. "Before" is the testbench as it was at `ac740f8`:
its firmware suite plus its 50 random programs per config, measured with the same
instruments.

## 2026-12-25: neural-network instructions (Xjfnn)

With `rv32i_nnu` (docs/nn_extension.md) the functional model has **1490 bins**, and
`make -C dv cov-regress` closes them all: 1490/1490. `rv32i_nnu.sv` itself is at 12/12
branch, 13/13 line, 771/771 toggle. (The code coverage holes that remain are the debug port
and the cache port, which this regression doesn't build: `dbg-regress` and `cache-regress`
cover those.)

- New bins: `op:nn.*`, per-accumulator `nn.<op>:acc0..3`, x0 / same-register corners,
  dot-product classes (positive, negative, zero, the two extremes, mixed signs), requantize
  classes (saturate high/low, ReLU to zero, in range both signs, s = 0 and 31, m = 0, junk
  config bits), `illegal:nn_rd`/`nn_rs2`; the RAW cross gains an `nn` producer and
  `nn_rs1`/`nn_rs2` consumers (288 cells); 14 `pipe:nn:*` events read off the RTL (operands
  forwarded into a waiting read or held by a load, the drain wait, interrupts killing an
  `nn.mac` or waiting for / taken on a read, results forwarded from MEM and WB, back-to-back
  `nn.mac`), and one illegal one: EX retiring while the unit is busy.
- The ISS has the four accumulators and the requantizer (`iss.py` `dot4`, `requant`).
- `rvgen`: `nn()` items with corner operands; the hazard walk's start is `seed * 35`, which
  reaches all 288 cells in the default 50 seeds. Making room for the new cells shifted the
  random streams and opened a few holes that had been closed by luck, so those now come up
  by construction: misaligned branches take turns by kind and each kind's first turn is surely
  taken (half on a forwarded operand), misaligned loads/stores take turns over op x (RAM, IO,
  timer), and a `lui`-made load base is word aligned (a halfword/word consumer used to trap
  instead of completing the pair). The `nn` producer's requantize branch reused the consumer
  variable for its config register, so those pairs lost their consumer: fixed.
- Random DV found a real bug: `nn.acc`/`nn.rq` took their operands after the drain wait, when
  the forwarding producer had left (docs/nn_extension.md).

## 2026-12-22: the M extension

With `rv32i_mdu` (docs/m_extension.md) the model has **1342 bins** (union of the four configs),
and `make -C dv cov-regress` closes them all: 1342/1342, and line 136/136, branch 83/83,
toggle 6748/6748 after 176 waived points (the `rv32i_pkg.sv` and `rv32i_control_unit.sv`
waivers moved with the new lines; no new waivers). 103 programs a config (29 firmware, 50
random, 24 reset scenarios), all passing.

- New bins: `op:` and per-op corners for the eight M instructions (rd/rs x0, rs1 = rs2, both
  operands' value classes), `div`/`divu`/`rem`/`remu:by_zero`, `div`/`rem:overflow`
  (INT_MIN / -1), the four sign combinations of `mulh`/`mulhsu`/`div`/`rem`, a product wider
  than 32 bits, a divisor with bit 31 set; the RAW cross gains an `mdu` producer and
  `mdu_rs1`/`mdu_rs2` consumers (210 cells); `squash:slot*:mdu`; and 19 `pipe:mdu:*` events
  read off the RTL: operands forwarded from MEM/WB as it starts, MEM draining and WB writing
  a source register while it runs, a bus wait before / during / after the computation, an
  interrupt waiting and then taken on it, back-to-back starts, the result forwarded on, ID
  waiting on a load in MEM meanwhile (d1). Two are illegal: EX committing or anything
  redirecting while the unit is busy.
- The ISS computes M from the spec's table (`iss.mdu`); the EX-cycle clock already absorbs the
  unit's latency, so `mcycle` and timer reads stay exact.
- `rvgen`: M ops take 6% of ALU slots and some redirect shadows, and `muldiv()` puts corner
  operands on them with a bus access or a load right ahead and a dependent M op, branch or
  store behind. `hazard()` now walks the producer x consumer x distance cross in order
  (from a seed-dependent start) instead of picking cells at random: with 210 cells, chance
  alone left one or two empty per regression. Its load/store consumers keep an aligned
  offset so the pair isn't lost to a misaligned trap.
- Tests that used `mul` as "the" illegal instruction (`trap.S`, rvgen's illegal words) use
  funct7 0000010 instead.

## 2026-12-22: misaligned-access traps and bus wait states

With misaligned traps and the MEM-stage stall in the RTL (docs/interrupts.md, "Bus wait
states") the model has **1069 bins** (union of the four configs), and `make -C dv cov-regress`
closes them all: 1069/1069, and line 79/79, branch 126/126, toggle 5824/5824 after 179 waived
points (the old `rv32i_pkg.sv` waivers moved 3 lines down; no new waivers).

- New bins: `misalign:*` (every load/store width at every bad offset in RAM, IO and the timer,
  jal, jalr, each branch taken to a bad target), `trap:exc:misalign_*`, `reset:during_bus_wait`,
  and 24 pipeline events read off the RTL: `pipe:wait:*` (a late ack, `stall_i`, both kinds,
  long waits, a wait during a load-use stall / redirect / due interrupt / exception / CSR in EX,
  a timer or RAM access in MEM while waiting, load data held in WB from RAM, IO and the timer,
  the next request in the ack cycle) and `pipe:trap:misalign_*` (not-taken branch, store behind
  a store, forwarded base, an interrupt beating a misaligned access).
- The testbench slave picks a wait profile per seed (none, light, heavy: `stall_i` with
  probability 0.2 or 0.5 a cycle, acks late with probability 0.3 or 0.7 by up to 3 or 8
  cycles) and flags a second request while one waits for its ack.
- Ten injected bugs (no WB hold, timer store or CSR write repeated while frozen, retire or
  `stb` not gated, a misaligned check removed, not-taken branches trapping, mtval = pc, an
  interrupt taken during a wait, the register file writing every frozen cycle): all but the
  last fail. That one is harmless (the same value is rewritten, and nothing reads it before
  the stall ends). The CSR and timer ones first passed and needed `rvgen.bus_mix()`.
- Found in the generator, not the RTL: `mmio()` could load into its own base register and
  then store through it, so 3 of 200 long-run seeds wrote into the code at address 0x34. The
  core (separate instruction memory) kept going, the ISS (one memory) ran zeros. Fixed; 600
  more seeds pass.

## 2026-12-22: traps, CSRs, interrupts, timer

With the trap architecture in the RTL (docs/interrupts.md) the model grew to **1040 bins**
(union of the four configs), and `make -C dv cov-regress` closes them all: 1040/1040, and
line 119/119, branch 68/68, toggle 5702/5702 after 182 waived points.

- New bin groups: `csr:*` and the six CSR ops' corners, `illegal:*` (every kind of illegal
  word), `trap:*` (each exception and interrupt, direct and vectored), `mret:*`, `timer:*`,
  and 18 `pipe:trap:*` events read off the RTL (an interrupt during a stall, on a redirect,
  killing a load/store/CSR/mret, priority between two pending sources, forwarding into a
  CSR's rs1, ...).
- The ISS has a clock: a cycle-accurate timer model and the EX cycle of every instruction,
  so `mcycle`, `time`, `mip` and timer loads are exact, every interrupt must be the
  highest-priority one due, and none may be missed. Five injected bugs (mip bits swapped,
  wrong priority, dropped `mcycle` write, `time` off by a constant, `>` for `>=` in the timer)
  all fail; before the clock, four of them passed.
- New waivers: pc-derived bits [1:0] of `mepc`, `mtvec` and the trap target; `TrapCause[2]`
  (the codes raised are 2, 3 and 11); the constant bits of `mie`, `mip` and `mstatus`;
  `csr_exists`'s case lines (same Verilator counter bug as below). `csr.S` writes all ones
  into the 64-bit counters and `mtime` so their top bits toggle.

The tables below are from the first closure (920 bins, 2026-11-04).

## Functional coverage

The old model had 57 bins and reported 100%. Scored against the new model, the
old stimulus reaches 83.0%.

| group | what's in it | before | after |
|---|---|---:|---:|
| op | all 37 RV32I instructions + fence/ecall/ebreak | 37/40 | 40/40 |
| insn | per-instruction corners: operand/immediate classes, x0 and rd==rs1, overflow/carry, sign splits, branch direction, every width at every offset in RAM, alias and IO | 485/557 | 557/557 |
| raw | producer x consumer x distance 1-3, priority, dual-operand, x0 producer, IO-load consumers | 105/152 | 152/152 |
| rd / rs1 / rs2 | every register written, and read on each port | 72/95 | 95/95 |
| pipe | RTL events: forwarding legs per consumer, bypass, each stall kind, stall + redirect, redirect kinds | 33/33 | 33/33 |
| squash | the instruction class in each of a redirect's two flushed slots | 12/12 | 12/12 |
| mem | store-to-load and store-to-store on the same word, distance 1-3 | 3/4 | 4/4 |
| ctrl | back-to-back redirects, running at a high (aliased) PC, jumping back down | 1/3 | 3/3 |
| wb | every read/write lane pattern, back-to-back request pairs | 15/18 | 18/18 |
| reset | reset mid-program, during a Wishbone request, during its ack, during a stall, during a redirect; registers cleared | 1/6 | 6/6 |
| **total** | | **764/920 (83.0%)** | **920/920 (100%)** |

The configs score separately too (the LATE_LOAD stall bins only exist with
`DMEM_SYNC=1`, the WB load forward only with `DMEM_SYNC=0`), and each one is at 100%.

## Code coverage (Verilator line / branch / toggle, rtl/ only)

| | before | after | after, with waivers |
|---|---:|---:|---:|
| line | 77/95 (81.1%) | 79/95 (83.2%) | 79/79 (100%) |
| branch | 26/28 (92.9%) | 26/28 (92.9%) | 26/26 (100%) |
| toggle | 3528/4156 (84.9%) | 4096/4156 (98.6%) | 4096/4096 (100%) |

Most of the toggle gain is the PC and everything that carries it: `pc_reg` went
from 33% to 100%, `pc_mux` from 55%, the IF/ID and ID/EX `pc`/`pc_plus_4` fields
from 56% and 78%. The old programs never ran above 0x800, so PC bits 11-31 never
moved. The generator now runs stretches of code at aliased high addresses and puts
code above 0x800.

### Waivers

`coverage_waivers.txt` lists 78 points, each with a reason. In groups:

- **58 toggle points, PC and Wishbone address bits [1:0].** RV32I without C keeps
  every PC a multiple of 4, and `wb_adr_o` is `{addr[31:2], 2'b00}`. These are
  constant by construction.
- **2 toggle points, `wb_stall_i`.** The core ignores it (no MEM-stage stall).
- **4 unreachable branches/lines.** Two `default` arms of fully populated 3-bit
  cases, the `else` of `rv32i_pipe_id_ex`'s enable (tied to 1), and the
  `$readmemh` branch (this testbench loads memories by backdoor; the C++ firmware
  bench uses the hex path).
- **14 line points in `rv32i_pkg.sv`** (`store_lanes`, `store_align`,
  `load_extend`). These functions return from inside a `case`. Verilator 5.020
  registers a point for each case item but emits no counter increment for it, so
  they read 0 though the code runs every cycle. The functional model covers the same
  cases directly: every load and store width at all four byte offsets, in RAM and on
  the bus, the sign- and zero-extend value bins, and all 14 lane patterns on the
  Wishbone `sel`.

## Does it find more bugs?

Fourteen hand-made RTL mutants, one at a time, `IMEM_SYNC=0 DMEM_SYNC=0` unless
noted, with 50 random programs each:

| mutant | old testbench | new testbench |
|---|---|---|
| forwarding checks MEM/WB before EX/MEM | caught (`alu_imm`) | caught |
| ID/EX flush leaves `MemWrite` set | caught (`alu_imm`) | caught |
| jalr target keeps bit 0 | caught (`jump`) | caught |
| x0 check removed from the EX/MEM forward on rs2 | caught (`mmio`) | caught |
| load-use stall ignores rs2 | caught (`fwd_positions`) | caught |
| LATE_LOAD stall ignores rs2 (`DMEM_SYNC=1`) | caught (`array`) | caught |
| IO byte loads use the wrong lane at odd offsets | caught (`mmio`) | caught |
| register-file bypass removed on rs2 | caught (`alu_imm`) | caught |
| `sll` shifts by `rs2[5:0]` | caught (`alu_reg`) | caught |
| `bgeu` not taken on equal | caught (`alu_imm`) | caught |
| PC register only 12 bits wide | **missed** | caught (`rand_1`) |
| IO decode looks at `addr[28]` only | **missed** | caught (`rand_2`) |
| dbus `io_pending` not cleared by reset | **missed** | caught (`reset_during_wb_ack_0`) |
| IF/ID enable ignores the redirect during a stall (`DMEM_SYNC=1`, and `IMEM_SYNC=1 DMEM_SYNC=1`) | passes | passes |

The firmware suite already catches most single bugs in the core. The new
testbench catches all of those and three more, one for each area the old
stimulus never reached: high PCs, the address decode outside the 4 KiB map, and
reset with a bus cycle open. The last mutant is equivalent: during a stall with a
redirect, the flush has already cleared IF/ID's valid bit and the PC still takes
the target, so holding IF/ID's payload changes nothing visible.

## What can't be closed yet

Wait states and misaligned traps, once listed here, are covered since 2026-12-22 (above). What's left:

- **Toggle coverage inside the memories and the register file.** Verilator 5.020
  doesn't instrument unpacked arrays. The `rd:`/`rs1:`/`rs2:` bins cover each
  register being written and read.
