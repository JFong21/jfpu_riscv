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
| slot 0 not predicted taken | what follows it in memory isn't next |

Everything else pairs: ALU with ALU, ALU with load/store, load/store with M, branch with ALU,
an ALU op followed by a branch, a jump, `lui`/`auipc`, and so on.

## How it works

- **Fetch.** IF reads pc and pc + 4 from the two BRAM ports, and the BTB is looked up at both
  (`rv32i_btb PORTS = 2`). When only slot 0 issues, slot 1 has to become the next slot 0; the
  ports then read slot 1's pc and the pc after the pair ("re-steer"), so no cycle is lost. A
  hold re-reads the pair's own pcs (the BRAM's output register is IF/ID's instruction).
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
| CoreMark (`-O2`, on-chip) | 4,172,508 | 3,512,683 | 1.19x |
| memtest | 1,573,870 | 1,162,344 | 1.35x |
| systest | 278,353 | 224,401 | 1.24x |
| swbase_m (software CNN) | 9,883,060 | 8,190,002 | 1.21x |
| swnn (Xjfnn CNN) | 516,536 | 439,070 | 1.18x |
| detect (one frame) | 1,086,904 | 948,430 | 1.15x |
| kws (64 windows) | 7,768,907 | 6,794,675 | 1.14x |
| infer (MNIST, accelerator) | 6,517,051 | 5,823,686 | 1.12x |
| rtos (FreeRTOS self-test) | 25,924,185 | 23,881,103 | 1.09x |
| irqdemo | 131,275 | 124,818 | 1.05x (waits on the timer) |

The core's own firmware tests (`make fwsim`) go 1.03x (multiply/divide bound) to 1.53x.

Where the issue slots go on CoreMark (`+define+DUAL_STATS`, 3.54 M ID cycles): two issued
1.04 M, one issued 1.11 M, pipeline held 1.20 M (load-use 0.69 M, the M unit 0.51 M), empty or
redirected 0.19 M. When only one issued, the reason was a RAW between the two (570 k), no slot
1 (250 k), two loads/stores (165 k), a branch and a load/store (104 k), two branches (25 k).
So the limit is mostly the program's dependences and the load-use bubbles, not the pairing
rules. GCC's dual-issue scheduling model (`-mtune=sifive-7-series`) gained only 0.6% and made
the single-issue core 3% slower, so the firmware keeps its normal flags.

Size and clock (open-source estimate, JFPU-CNN-SOC `study/timing/core/run_core.sh`, see guide
48): see the table there.

## Verification

- `make fwsim PARAMS=-GISSUE=2 IMEM_SYNC=1` (32 firmware tests), `make -C dv dual-regress`
  (cocotb/pyuvm: firmware, random instruction streams with interrupts, resets, both
  `DMEM_SYNC`). The testbench's scoreboard takes two retirements a cycle in order.
- `formal/dual.sby` (`formal/run_all.sh 4 dual`): `rv32i_dual_formal.sv`, the ISA check of
  `rv32i_isa_formal.sv` with two retirement channels: each instruction against the spec,
  operands (lane 1 sees lane 0's write), the pc chain (lane 0's next pc is lane 1's pc when lane
  1 retires, so pairing order is checked by the spec's next pc), bus ownership, liveness, and
  precise traps with free instruction words and interrupt lines (which lane trapped, mepc,
  mcause, mtval, the vector; no interrupt missed in either lane).
- `+define+RV_TRACE` prints one line per retired instruction for both lanes, in order.
