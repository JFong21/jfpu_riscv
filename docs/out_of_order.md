# Out of order

`rv32i_core` with `OOO = 1` builds `rv32i_ooo` instead of `rv32i_datapath`: instructions are
fetched, renamed and retired two a cycle, in program order, and in between they run in
whatever order their operands are ready. It is off by default (`OOO = 0`), and with `OOO = 0`
the core is exactly what it was (`formal/equiv.sh` proves the single-issue core, and the
dual-issue one with `-G ISSUE=2`, unchanged).

SoC guide 57 (JFPU-CNN-SOC `docs/learn/57-out-of-order.md`) is the walk-through; this page is
the reference. The header of `rtl/rv32i_ooo.sv` describes each stage and signal.

## Options

| option | with `OOO = 1` |
|---|---|
| `IMEM_SYNC = 1` | required: fetch reads two words from the block RAM's two ports |
| `IMEM_SYNC = 0` | not supported (stops with `$fatal`) |
| `DMEM_SYNC` 0 or 1 | supported |
| `M_EXT`, `NN_EXT`, `BTB_ENTRIES`, `TIMER_EN` | supported (Xjfnn instructions run at the head, one at a time) |
| `ISSUE` | must be 1 (`OOO = 1` is its own two-wide core) |
| `IOMEM_LO`, `IOMEM_HI` | IO whose reads have no side effects (address bits 31:24 in `[LO, HI)`, empty by default): loads there may go early, see Memory |
| `DEBUG = 1` | not supported (`$fatal`) |
| `ICACHE_SETS`, `DCACHE_SETS` | must be 0 (`$fatal`) |
| `MMU`, `A_EXT`, `F_EXT`, `V_EXT` | must be 0 (`$fatal`) |
| `HARTS > 1` | not supported (`$fatal`) |

`rv32i_ooo`'s own sizes are parameters with defaults (not passed through `rv32i_core`):
`ROB_N = 16` reorder-buffer entries, `IQ_N = 8` issue-queue entries, `LQ_N = 8` load/store-queue
entries, `NCK = 4` branch checkpoints, `RAS_N = 4` return-stack entries, `QDEPTH = 8` fetch-queue
entries. The checks are generate-time `$fatal`s in `rv32i_core` (a synthesis run stops too).

## The design

```
 F        D          R               S          X        C          commit
 fetch -> decode -> rename/      -> select  -> ALU0 --> CDB lane 0 -> reorder buffer head:
 queue    (r_q)     dispatch        (issue     ALU1 --> CDB lane 1    up to 2 a cycle, in order,
 2 words            2 a cycle       queue)     M unit -> CDB lane 3   write the arf, take traps
                       |
                       +------> load/store queue -> address unit -> M -> W -> CDB lane 2
                                (program order)    stores drain after commit
```

- **Fetch** is `rv32i_dual`'s: pc and pc + 4 from the instruction RAM's two ports, the BTB at
  both, a fetch queue. **Decode** fills the rename register `r_q` with two slots and redirects
  fetch (from a flop, a cycle later) for a jal the BTB missed, a wrong prediction, and a return
  predicted by the return stack (`RAS_N`: a call pushes pc + 4, a return pops; ALU0 checks every
  jalr's real target).
- **Renaming** (P6 style). A tag is a reorder-buffer index; a result lives in its reorder-buffer
  entry until commit, then in the architectural register file (`arf`, 32 flops x 32 bits, 2
  write and 6 read ports). The rename table holds busy + tag per register; commit clears an
  entry that still names the committing instruction.
- **Issue queue** (`IQ_N`, unified, data capture). Each operand is `rdy`/`have` plus a value; a
  result is announced (`wk_*`) two cycles before it is on the result bus, so a dependent ALU
  instruction is selected the next cycle and takes the value straight off the bus as it executes:
  two dependent ALU instructions go back to back, as on the in-order cores. ALU0 takes the lowest
  ready entry (and all branches and jalr), ALU1 the highest ready non-branch, the M unit the lowest
  ready M instruction.
- **Branches.** A branch or jalr takes a checkpoint of the rename table (and of the return stack
  pointer and the load/store queue's tail) as it dispatches; dispatch waits for a free one.
  A wrong prediction found in ALU0 becomes `mp_q` the next cycle: fetch is redirected, everything
  younger is killed (younger = further from the reorder buffer's head), the rename table comes
  back from the checkpoint.
- **Memory.** Loads and stores enter the load/store queue in program order. Its address unit
  (one a cycle) adds base + offset once the base (and a store's data) is there. A store is done
  then and writes memory only after it commits, from the queue's head. A load goes to memory
  once every older store has an address and none is to the same word (address bits 11:2: memories
  repeat, so higher bits can't tell two words apart), and no older store goes to IO; a load behind
  a store to its word waits for the store to drain (no store-to-load forwarding). IO (the window at
  `IO_BASE` and the timer) may have side effects: an IO load waits until it is the oldest
  instruction with no older store left, and goes alone on the bus.
- **IO that reads like memory** (`IOMEM_LO`/`IOMEM_HI`; the SoC sets the accelerator's buffers
  and the image ROM). Loads there go like RAM loads, but never past an older IO load with side
  effects that hasn't gone yet (a status poll), and the bus is in order, so a load that commits
  reached the device after every older poll. A load on a wrong path may still read there at any
  time (past a poll loop's exit while the accelerator runs, say), so a read there must never have
  a side effect. An older store there only blocks such a load if it is to the same word.
- **The bus.** RAM and IO accesses never overlap: a slow IO access holds the memory stages
  (`mem_stall`), and the RAM accesses' timing must not be held (their wake-up is sent from M).
  IO accesses may follow each other back to back (`rv32i_dbus` keeps W's data across a stall).
- **Precise traps.** An exception is recorded in the instruction's reorder-buffer entry and taken
  when it reaches the head (mepc = its pc). An interrupt is taken at the head instead of committing
  it, except while the head is an IO load already sent (`io_pend`). A trap, an mret and a CSR write
  kill everything uncommitted the next cycle (`fl_q`) and refetch. CSR instructions, mret and the
  Xjfnn instructions run at the head with operands from the `arf`, and wait for committed stores
  to reach the bus first (an interrupt handler's acknowledging store is done before its mret
  enables interrupts again). `fence` and `wfi` are no-ops at dispatch; ecall, ebreak and illegal
  instructions are recorded at dispatch and trap at the head.

## Results

Cycles on the SoC (JFPU-CNN-SOC `make run PROG=... OOO=1`, or `ISSUE=2` for the dual-issue
core), block RAMs, BTB on, every program printing the same thing on all three apart from timing
counters (`make ooo-test` diffs the output of six against the single-issue core; the other five
were diffed the same way by hand):

| program | single-issue | dual-issue | out of order | fewer cycles than single | than dual |
|---|---|---|---|---|---|
| CoreMark | 4,209,047 | 3,416,085 | 3,148,275 | 1.34x | 1.09x |
| software CNN (swbase_m) | 9,883,060 | 8,044,174 | 6,930,104 | 1.43x | 1.16x |
| memtest | 1,573,870 | 1,101,513 | 1,102,925 | 1.43x | 1.00x |
| systest | 278,353 | 229,131 | 202,816 | 1.37x | 1.13x |
| CNN with NN instructions (swnn) | 516,536 | 436,983 | 387,109 | 1.33x | 1.13x |
| keyword spotter (kws) | 7,768,907 | 6,624,532 | 6,536,299 | 1.19x | 1.01x |
| MNIST on the accelerator (infer) | 6,517,051 | 5,644,913 | 5,486,023 | 1.19x | 1.03x |
| person detector frame (detect) | 1,086,904 | 933,814 | 962,977 | 1.13x | 0.97x |
| FreeRTOS self-test (rtos) | 25,924,185 | 23,997,201 | 25,100,708 | 1.03x | 0.96x |
| irqdemo | 131,275 | 124,202 | 125,589 | 1.05x | 0.99x |
| count | 1,894 | 1,290 | 2,330 | 0.81x | 0.55x |

Where the cycles go on CoreMark (`+define+OOO_STATS`, IPC 0.997; the dual core's is 0.93, the
single core's 0.76):

- commit: two instructions 1.32 M cycles, one 0.52 M, none 1.33 M. When none, the head was
  waiting for a load 0.55 M, for an ALU result or a branch (mostly refilling after a
  mispredict) 0.46 M, for the M unit 0.25 M
- 90 k mispredicts (from the same 32-entry BTB as the in-order cores) cost about 5 cycles each
  between ALU0 finding one and the right instruction executing (redirect flop, fetch, decode,
  rename, select), against 2 on the single-issue core
- dispatch was blocked by a full reorder buffer 0.42 M cycles; a bigger one (`ROB_N = 32`) made
  CoreMark 4.7% *slower* (more wrong-path work, the select isn't age-ordered); `NCK = 8` gained
  1%. Neither is the default
- without the memory-like IO window, every read of the accelerator's buffers waited to be the
  oldest instruction: the software CNN took 10.7 M cycles (more than the single-issue core's
  9.9 M) and memtest 1.38 M. With it, and IO accesses back to back, 6.9 M and 1.10 M. Making those
  loads also wait for every older branch (to keep reads away from a running accelerator) cost
  the MNIST program 1.24x; the reads are harmless instead (the bus has its own port on each
  buffer), and JFPU-CNN-SOC's `accel_top` checks only writes during BUSY with this CPU
- `count`, irqdemo, FreeRTOS and the detector frame spend their time waiting for hardware or in
  short bursts between IO accesses: the deeper pipeline only adds latency there

Size and clock, out of context with the open-source flow (JFPU-CNN-SOC
`OOO=1 study/timing/core/run_core.sh <commit> 1 1`), all three with the same tools and settings
(the in-order cores before this work, which doesn't change them). Estimates, not Vivado:

| core | LUTs | flip-flops | LUT RAM (RAM32M) | block RAM | DSP | worst path, raw | after place and route (median of 3 seeds) |
|---|---|---|---|---|---|---|---|
| single-issue | 4,533 | 2,687 | 8 | 2 | 10 | 9.86 ns | 67.7 MHz |
| dual-issue | 10,433 | 3,681 | 16 | 2 | 10 | 13.35 ns | 54.3 MHz |
| out of order | 27,729 | 9,270 | 45 | 2 | 10 | 13.52 ns | 47.0 MHz (47.9 / 46.5 / 47.0) |

Yosys counts LUTs about 20% high against Vivado; the raw depth estimate has matched Vivado's
post-synthesis timing within a few percent once scaled (x 0.865), and nextpnr has been 30-45%
pessimistic with about 10% seed noise (JFPU-CNN-SOC guide 31). The out-of-order core is 6.1x the
single-issue core's LUTs and 2.7x the dual-issue core's.

Run time is cycles x clock period. Two clock estimates, so two answers (CoreMark):

| core | cycles | at the raw estimate | at the place-and-route estimate |
|---|---|---|---|
| single-issue | 4,209,047 | 41.5 ms (9.86 ns) | 62.2 ms (67.7 MHz) |
| dual-issue | 3,416,085 | 45.6 ms (13.35 ns) | 62.9 ms (54.3 MHz) |
| out of order | 3,148,275 | 42.6 ms (13.52 ns) | 67.0 ms (47.0 MHz) |

Neither estimate makes the out-of-order core faster in seconds than the single-issue core: its
1.34x fewer cycles are eaten by a clock about 1.4x slower. It beats the dual-issue core by the
logic-depth estimate and loses to it after place and route, where its 28 k LUTs spread out and
the wires get long. Vivado would settle the last 10%. The lesson stands either
way: on an FPGA, where a LUT level is slow and wires are slower, a short in-order pipeline is
hard to beat per second, and hopeless to beat per LUT.

The LUTs go to data capture and wide ports: every issue-queue and load/store-queue operand
watches four result lanes and can take a 32-bit value from any of them, every reorder-buffer
entry can be written from four lanes and the address unit, the `arf` has six 32-bit read ports
(a 32:1 mux each), and the rename table has four checkpoints of 32 x (busy + tag). A design with
a physical register file in LUTRAM (values out of the queues) would be the next step for size.

What made the paths long, and what fixed them (18.2 ns -> 13.5 ns raw, zero cycles lost):

- the load/store queue's head pointer was in front of everything (oldest-first picks rotate the
  queue by it: an adder and a mux each). Age is now `lq_older()`/`lq_first()`: "at or above the
  head" is one compare per entry, and the address unit simply takes the lowest-numbered ready
  entry (the order addresses are worked out in doesn't matter)
- the new tail after a mispredict was counted entry by entry (a chain of adders behind the kill
  compares); it now comes from the branch's checkpoint (`ck_lt`), and after a flush from the
  number of committed entries (always a run from the head). Pops ignore the mispredict kill
  (a killed load leaving early means nothing older is left), and the head/tail sums are made
  for every pop count and picked
- the kill compare (tag position vs the mispredicted branch's) was on the select -> wake-up ->
  capture loop and on the address unit's writes: a killed producer may now wake its consumers
  (they are younger, so killed in the same cycle), and a dead entry ignores its update anyway
- the address unit's report to the reorder buffer (store done, misaligned) is registered
- decode no longer gates the instruction word with the queue's valid count, jal's target uses
  its own immediate bits, issue-queue room is "any free" / "lowest free != highest free"
  instead of a count, and the return stack's pushes and pops are done a cycle after decode (a
  call redirects fetch, so a return never decodes the cycle after its call)
- the memory-like IO window first cost 2 ns (a 16-bit magnitude compare behind the address
  adder); it compares bits 31:24 only. Folding each load/store entry's kill into the address
  unit's pick made it worse (18 ns: the kill compare moved in front of the adder): the kill is
  folded into the load pick only, where it runs beside the age checks

## Verification

- `make fwsim PARAMS=-GOOO=1 IMEM_SYNC=1` (33 firmware tests; the core passes `+slow` so
  `CYCLE_CHECK` skips the few cycle-exact checks), both `DMEM_SYNC`.
- `make -C dv ooo-regress` (cocotb/pyuvm, both `DMEM_SYNC`, each also with `IOMEM=1`, where the
  testbench's IO registers are memory-like IO, so IO loads go early and on wrong paths under the
  random wait states): firmware, constrained-random
  programs with interrupts checked against the ISS, resets. The trace (`dv/tb/rv32i_tb_top.sv`
  `g_tro`) is taken at commit, two a cycle; an IO load's timing point is the cycle it was sent.
  The random programs found: a committed store killed by a mispredict (stale tag), loads
  popped early leaving stale tags (fixed with the `cm` mark and its tag check), an IO load sent
  in the cycle an interrupt was taken, a second commit beside an IO load with an interrupt due,
  a load passing a store to the same word at an aliased address, and the handler's acknowledging
  store still on its way when mret re-enabled interrupts. The SoC then found the IO cases:
  an accelerator buffer read on a wrong path while the accelerator ran (see Memory). And once IO
  accesses could go back to back, an IO store could leave the queue while the access before it
  was held by the bus, and was lost: the SoC never stalled at that moment, the testbench's
  random wait states did in most programs.
  The independent review's `IOMEM=1` config then found two more on the memory-like IO path,
  which the testbench had never set: a memory-like IO load killed (mispredict or trap) while
  the bus held it in M or W stayed there after the one-cycle kill, then went on the CDB with
  its old tag, by then a new instruction's (fixed with `m_k`/`w_k`; in the SoC this needs
  the detector build, whose accelerator-buffer reads take a wait state); and `io_pend` could
  be set by an IO load picked in a stalled cycle and never sent, which with an interrupt due
  the next cycle blocks both the load and the interrupt for good (now set only when the load
  really enters M).
- An `ifndef SYNTHESIS` check in `rv32i_ooo` stops any simulation (dv, fwsim, the SoC) if a CDB
  result's tag isn't in flight or is finished already: the stale-tag bug above trips it
  before any wrong value shows.
- `tests/asm/irq.S` reads stores back before checking their effect (subtests 23-25): a store can
  still be on its way to the device after it retires. Never count instructions to wait for
  hardware.
- `formal/equiv.sh origin/master` and `formal/equiv.sh origin/master -G IMEM_SYNC=1 -G ISSUE=2
  -G DEBUG=0` prove the single-issue and dual-issue cores unchanged.
- `formal/ooo.sby` (formal/README.md, "The out-of-order core"): on a small configuration
  (ROB 4, issue queue 2, load/store queue 2, 2 checkpoints), a k-induction proves the internal
  invariants (every result bus value is for an unfinished instruction in flight, no committed
  store dropped, `io_pend` only for a load that went out) at any depth with bus wait states,
  traps and interrupts,
  and BMC checks every committed instruction, the pc path, the bus stores and IO reads, and the
  trap architecture to depth 10 (deep enough for a mispredict and its kill, not for anything
  refetched after it to commit: restarts are covered by the invariants and simulation only).
  The three IO-path bugs above, put back, fail its `inv` task.
- The k-induction found one more bug: each checkpoint keeps the load/store queue tail as it was
  at the branch (`ck_lt`), and a mispredict restores it. Loads younger than the branch leave the
  queue as soon as they issue, so while the branch waits the head can move past the saved tail;
  the restore handled that (the new tail is the head) as long as the saved tail was less than
  2 x LQ_N behind, where its wrap bits still tell behind from ahead. But wrong-path loads come
  and go as younger branches mispredict, so it could fall any distance behind; past 2 x LQ_N
  (16 with the default sizes) a mispredict on the old branch restored a tail ahead of the head,
  the queue counted more entries than it holds, and a committed store was lost. Now a saved
  tail that the head passes moves along with the head. `tests/asm/ooo_ckwrap.S` (fwsim) builds
  that case: twelve load / mispredicted-branch rounds under a branch waiting on two divides,
  then ten stores; before the fix a store went missing.
- `+define+OOO_DEBUG` prints dispatch, select, result bus, memory, redirects and the
  load/store queue every cycle; `+define+OOO_STATS` prints the counters above at the end;
  `+define+RV_TRACE` prints one line per committed instruction.
