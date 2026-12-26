# Dual issue

`rv32i_core` with `ISSUE = 2` builds `rv32i_dual` instead of `rv32i_datapath`: the same
five-stage in-order pipeline, but up to two instructions go through each stage and retire
every cycle. It is off by default (`ISSUE = 1`), and with `ISSUE = 1` the core is exactly the
single-issue one (the only change there is a `generate` around the datapath, so its
hierarchical name is now `u_core.g_single.dp`).

SoC guide 48 (JFPU-CNN-SOC `docs/learn/48-dual-issue.md`) is the walk-through; this page is the
reference.

## Options

| option | with `ISSUE = 2` |
|---|---|
| `IMEM_SYNC = 1` | required: fetch reads two words from the block RAM's two ports |
| `IMEM_SYNC = 0` | not supported (stops with `$fatal`) |
| `DMEM_SYNC` 0 or 1 | supported |
| `M_EXT`, `NN_EXT`, `BTB_ENTRIES`, `TIMER_EN` | supported (Xjfnn instructions always issue alone) |
| `DEBUG = 1` | not supported (`$fatal`) |
| `ICACHE_SETS`, `DCACHE_SETS` | must be 0 (`$fatal`) |
| `MMU`, `A_EXT`, `F_EXT` | must be 0 (`$fatal`) |
| `HARTS > 1` | not supported (`$fatal`) |

The unsupported ones are left out on purpose, not by accident: each needs its own design work
(a cache has to serve two fetches and one data access a cycle; the MMU's translation and the
debugger's halt/step assume one instruction in EX; F needs a second set of f-register ports).
`rv32i_core` refuses the combination at elaboration, so it can't be built by mistake.

## Which instructions pair

The older instruction (slot 0) always goes to lane 0. The younger (slot 1) goes with it to
lane 1 when all of these hold (`pair_ok` in `rv32i_dual.sv`):

| rule | why |
|---|---|
| neither is SYSTEM (CSR, ecall, ebreak, mret, wfi), FENCE, Xjfnn or illegal | those change state the other lane would have to see (CSRs, the NN accumulators) or trap: on their own they behave exactly as on the single-issue core |
| at most one load or store | one data bus |
| at most one M instruction | one `rv32i_mdu` |
| at most one branch or jump | one redirect |
| slot 1 is not a load/store if slot 0 is a branch/jump | lane 1's trap and lane 0's redirect can then never happen together, so the redirect select stays early (timing) |
| slot 1 doesn't read slot 0's rd (RAW) | no forwarding from lane 0 to lane 1 inside EX: that would put two ALUs in series |
| they don't write the same rd (WAW) | the later write must win; simplest to never issue it |
| slot 1's prediction is usable | a replay only happens in lane 0 |

Everything else pairs: ALU with ALU, ALU with load/store, load/store with M, branch with ALU,
an ALU op followed by a branch, a jump, `lui`/`auipc`, and so on.

## How it works

- **Fetch.** IF reads pc and pc + 4 from the two BRAM ports, and the BTB is looked up at both
  (`rv32i_btb PORTS = 2`). The words go into a fetch queue (`QDEPTH` entries) whenever it has
  room for both, along the predicted path (a word predicted taken ends its fetch; the next is at
  the target, so a taken branch can pair with its target). ID takes its two slots from the
  queue's head, or straight from the RAM when the queue holds fewer than two, so a redirect still
  costs two cycles. The fetch address never depends on how many instructions ID issues.
- **Shared units sit in either lane.** The data bus, the M unit and the redirect belong to
  whichever lane has the load/store, the M instruction, the branch. That choice is made in ID
  and kept in flops (`ml_q`, `md_q`, `ct_q`), so in EX it only steers muxes.
- **Forwarding.** Each lane's operands come from EX/MEM lane 0 or 1, then MEM/WB lane 0 or 1,
  then the register file (`rv32i_regfile2`: four read ports, two write ports, write-first). The
  two lanes of a stage never write the same register, so their order doesn't matter.
- **Load-use** holds the whole pair (one or two bubbles, as on the single core). While EX
  holds, both lanes take what WB writes to their sources.
- **Traps stay precise.** An interrupt is taken on the pair: both are killed and mepc is lane
  0's pc. An exception in lane 0 kills both. An exception in lane 1 (only a misaligned access,
  jump or branch target can happen there) lets lane 0 retire, and mepc is lane 1's pc. A lane-0
  redirect kills lane 1. `minstret` counts 2 when both retire (`rv32i_csr` `retire2`).

## Results

Cycles on the SoC (JFPU-CNN-SOC `make run PROG=... ISSUE=1|2`), block RAMs (`IMEM_SYNC =
DMEM_SYNC = 1`), BTB on, every program with the same output on both:

| program | single-issue | dual-issue | fewer cycles |
|---|---|---|---|
| CoreMark (`-O2`, on-chip) | 4,172,508 | 3,387,037 | 1.23x |
| memtest | 1,573,870 | 1,101,513 | 1.43x |
| swbase_m (software CNN) | 9,883,060 | 8,044,174 | 1.23x |
| systest | 278,353 | 229,131 | 1.21x |
| swnn (Xjfnn CNN) | 516,536 | 436,983 | 1.18x |
| kws (64 windows) | 7,768,907 | 6,624,532 | 1.17x |
| detect (one frame) | 1,086,904 | 933,814 | 1.16x |
| infer (MNIST, accelerator) | 6,517,051 | 5,644,913 | 1.15x |
| rtos (FreeRTOS self-test) | 25,924,185 | 23,997,201 | 1.08x |
| irqdemo | 131,275 | 124,202 | 1.06x (waits on the timer) |

Where the issue slots go on CoreMark (`+define+DUAL_STATS`): two issued 1.17 M cycles, one
issued 0.85 M, held 1.21 M (load-use 0.70 M, the M unit 0.51 M), empty or redirected 0.19 M
(IPC 0.93; the single core's is 0.76). When only one issued, the reason was a RAW between the
two (447 k), a branch and a load/store (184 k), two loads/stores (165 k), two branches (32 k),
no second instruction yet (24 k). So the limit is mostly the program's dependences and the
cycles the whole pipeline waits, not the pairing rules. GCC's dual-issue scheduling model
(`-mtune=sifive-7-series`) gained only 0.6% and made the single-issue core 3% slower, so the
firmware keeps its normal flags.

`QDEPTH` (fetch queue entries, default 8): with 4, CoreMark is 1.17x (the queue runs dry after
single-issue cycles, because fetch only reads when there is room for two more whatever ID
takes); with 8, 1.23x.

Size and clock, out of context with the open-source flow (JFPU-CNN-SOC
`ISSUE=2 study/timing/core/run_core.sh <commit> 1 1`). Estimates, not Vivado:

| | single-issue | dual-issue |
|---|---|---|
| LUTs / flip-flops (Yosys) | 4,437-4,602 / 2,687 | 10,005 / 3,693 |
| worst path, logic depth (raw) | 10.0-11.1 ns | 12.8 ns |
| nextpnr Fmax, median | 63.3 MHz (8 seeds) | 55.8 MHz (5 seeds) |

(the two single-issue numbers are two synthesis runs of logically identical RTL: the noise).
CoreMark run time, cycles x period: 0.92 of the single core's with the nextpnr clocks, 0.93-1.04
with the logic-depth ones. Roughly the same speed for 2.2x the LUTs.

What made the dual core's paths long, and what fixed them (17.2 ns -> 12.8 ns), in `rv32i_dual`:

- the fetch queue: the instruction RAM's address comes from flops and EX's redirect only, never
  from ID's pairing decision (the first version steered the RAM ports with it)
- the redirect is built from EX's contents alone (`irq_e`, `early0_e`, ...), and the hold (bus
  wait, busy units, load-use) masks it once, in IF (`red`)
- the MEM access's slave (timer, IO) is decoded in EX and registered (`dmem_dec`), so
  `rv32i_dbus`'s stall comes from flops (`alt`/`alt_dec`, as for the debugger's accesses)
- late signals pick among precomputed choices instead of steering wide logic: `pair_ok` and a
  redirect clear only the control bits of ID/EX, `minstret`'s +1/+2 are both ready
  (`rv32i_csr`), the queue's counts and slot selects are computed for every pop count and picked,
  its head pointers are one-hot

## Verification

- `make fwsim PARAMS=-GISSUE=2 IMEM_SYNC=1` (32 firmware tests), `make -C dv dual-regress`
  (cocotb/pyuvm: firmware, random instruction streams with interrupts, resets, both
  `DMEM_SYNC`). The testbench's scoreboard takes two retirements a cycle in order.
- `formal/equiv.sh origin/master [-G ...]` proves the single-issue core unchanged (it maps the
  datapath's new generate-block names back).
- `formal/dual.sby` (`formal/run_all.sh 4 dual`): `rv32i_dual_formal.sv`, the ISA check of
  `rv32i_isa_formal.sv` with two retirement channels: each instruction against the spec,
  operands (lane 1 sees lane 0's write), the pc chain (lane 0's next pc is lane 1's pc when lane
  1 retires, so pairing order is checked by the spec's next pc), bus ownership, liveness, and
  precise traps with free instruction words and interrupt lines (which lane trapped, mepc,
  mcause, mtval, the vector; no interrupt missed in either lane), the fetch queue's bookkeeping
  and the registered slave decode. The pair's pc order is checked by `insn_next` (the alu, ctrl
  and mem tasks), not by the pc tasks: there a lane-0 instruction's next pc is lane 1's pc by
  construction.
- The `imem_*` tasks tie the instruction words to their addresses: every other task lets each
  fetch return any word, so they can't see a word paired with the wrong pc (the second port
  reading the wrong address, the queue mixing up entries). One watched address holds one word,
  and whatever retires or traps at that pc must be that word.
- `formal/mutate.py 2 dual_...` (14 `dual_` mutants: pairing rules, forwarding order, the hold
  refresh, lane-0 redirects and interrupts killing lane 1, lane 1's traps, mepc and stores, the
  queue's slot select, the second fetch port, MEM frozen by a bus wait) checks the tasks above can fail.
- Unsupported options stop at elaboration too (a generate-time `$fatal` in `rv32i_core` and
  `rv32i_dual`, so a synthesis run stops, not only a simulation): `IMEM_SYNC = 0`, `DEBUG`, the
  caches, `MMU`, `A_EXT`, `F_EXT`, `HARTS > 1`, `ISSUE` other than 1 or 2, and a `QDEPTH` that
  isn't a power of two of at least 4.
- `+define+RV_TRACE` prints one line per retired instruction for both lanes, in order.
