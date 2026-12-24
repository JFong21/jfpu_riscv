# Branch prediction

`rv32i_btb` predicts taken branches and `jal` in IF, so the core no longer pays two bubbles
for every taken one. It is on by default (`BTB_ENTRIES = 32` on `rv32i_core`); with
`BTB_ENTRIES = 0` it is not built and the core is the predict-not-taken pipeline it was.

## Why

Branches and jumps resolve in EX. Without a predictor, fetch just runs on at pc + 4, so a
taken branch or jump flushes the two instructions behind it: two bubbles each time. Taken
ones are most of them, because loops close with a backward taken branch.

Measured on the SoC firmware (JFPU-CNN-SOC, `+define+BP_TRACE`, see "Measuring" below):

| program | cycles | taken branches + jumps | their bubbles | share of the run | of that, status polls |
|---|---|---|---|---|---|
| MNIST infer (100 images) | 7,705,632 | 837,734 | 1,675,468 | 21.7% | 256,338 |
| person detector, 1 frame | 1,320,069 | 172,055 | 344,110 | 26.1% | 110,462 |
| keyword spotter, 64 windows | 9,283,261 | 1,046,539 | 2,093,078 | 22.5% | 320,128 |
| FreeRTOS self-test | 28,519,583 | 2,194,966 | 4,389,932 | 15.4% | 249,856 |

A status poll (`while (!(ACCEL_STATUS & DONE));`) is a tight loop that waits on hardware:
making it faster doesn't end the run sooner, so those bubbles don't count as gain. The
rest, 12-18% of every run, is real work: max-pool and copy loops, the software layers, CRC.

## Choosing the predictor

`tools/bp_model.py` replays the trace through models of different predictors:

| model | infer | detector | keyword spotter | FreeRTOS |
|---|---|---|---|---|
| 8 entries | 17.9% | 26.0% | 16.8% | 10.5% |
| 16 entries | 18.8% | 26.0% | 19.7% | 11.5% |
| **32 entries** | **18.8%** | **26.0%** | **19.8%** | **13.2%** |
| 64 entries | 18.8% | 26.0% | 19.8% | 13.2% |
| 32 entries, 1-bit counters | 18.1% | 26.0% | 18.3% | 11.7% |
| 32 entries + 4-deep return stack | 18.9% | 26.0% | 19.8% | 13.2% |
| return stack only | 0.1% | 0.0% | 0.0% | 0.0% |

(cycles saved as a share of the run, polls included, so these are upper bounds.) The hot
loops are small and few, so a 32-entry table already holds them; FreeRTOS, with seven
tasks, is the only program that still gains from 16 to 32. 2-bit counters beat 1-bit ones
where a loop's exit branch is in the table. Function returns are rare in this firmware's
hot loops (jalr is under 0.3% of the branches and jumps in every program), so a return
stack isn't worth its area.

## How it works

```
 IF                         ID                          EX
 pc --+--> rv32i_btb        bp_ok = branch or jal,       bp_pt (predicted, bp_ok):
      |    32 entries:        and imm == the offset        not taken -> redirect to pc + 4
      |    tag | off | ctr    the prediction used         bp_rp (predicted, not bp_ok):
      |    hit && ctr >= 2                                 replay: kill, refetch, drop entry
      |      -> pc + off*4                                 not predicted:
      v                                                     taken -> redirect to target
 pc_next = redirect from EX ? its target : predicted ? pc + off*4 : pc + 4
```

- **Lookup (IF).** Each entry holds the whole rest of the pc as its tag, the instruction's
  offset (`imm[20:2]`, 19 bits, which holds a branch's 13-bit offset and jal's 21-bit one)
  and a 2-bit counter. A hit with the counter at 2 or 3 sends fetch to pc + offset on the
  next cycle. The entries are distributed RAM read without a clock (RAM32M on Artix-7);
  the valid bits are flops, so reset empties the table.
- **Check (ID).** `bp_ok`: the instruction really is a branch or jal, and its immediate is
  the offset the prediction used. With the whole pc as the tag and a read-only instruction
  memory this is always true for a hit, but it costs one 19-bit compare into a flop, and
  then nothing can go wrong even if the table were wrong.
- **Resolve (EX).** The branch compare happens exactly as before. A predicted taken branch
  that falls through redirects to its pc + 4. An unpredicted taken one redirects to its
  target, as before. Each wrong guess costs the two bubbles a taken branch always cost.
  A prediction without `bp_ok` (can't happen with a fixed program) *replays* the
  instruction: it is killed like a trap but without one (nothing written, no CSR change,
  not counted as retired), fetch goes back to its own pc, and its entry is dropped.
- **Update.** At retire, a branch or jal that hit moves its counter; any other taken branch
  or jal is put in, weakly taken (so a loop's branch is predicted from its second
  iteration); any other hit is dropped. `jalr` is never put in. The update is registered:
  the table is written on the next edge, and an entry with an update waiting reads as a
  miss.

### Keeping the 100 MHz paths short

The longest paths in the core end at the PC and the pipeline enables, and the branch
compare is the latest signal in EX. The predictor stays off both:

- A predicted branch has to redirect when its condition turns out false, and the opposite
  of every RISC-V branch condition is the same funct3 with bit 0 flipped (beq/bne, blt/bge,
  bltu/bgeu). So `rv32i_branch_unit` gets `funct3 ^ bp_pt` and `Jump && !bp_pt`, and what
  comes out is the redirect itself. `bp_pt` is a flop and only reaches the compare's select
  inputs, so the logic after the compare is exactly what it was without a predictor. (The
  first version XORed the prediction in after the compare; place and route put
  compare -> redirect -> flush on the critical path. Folding it in took that path off
  nextpnr's critical list for good.)
- Every select of the redirect target is a flop (`bp_pt`, `bp_rp`, plus the early trap
  signals). The target of a predicted branch that falls through is `pc_plus_4` from ID/EX.
- The table's write enable is a flop: the update is registered, so the compare doesn't
  reach the RAM.
- The lookup path is pc (a flop) -> RAM read -> 25-bit tag compare and a 32-bit add ->
  the next-pc mux -> the PC. It doesn't touch the instruction memory's address: with a
  block-RAM instruction memory the BRAM is addressed by the PC flop, as before.

## Results

SoC cycle counts with the predictor (same console output, same scores, bit for bit):

| program | before | after | change |
|---|---|---|---|
| MNIST infer (100 images) | 7,705,632 | 6,517,051 | -15.4% |
| person detector, frame (firmware's own count) | 1,314,274 | 1,082,527 | -17.6% |
| keyword spotter, 64 windows | 9,283,261 | 7,768,907 | -16.3% |
| FreeRTOS self-test | 28,519,583 | 25,924,185 | -9.1% |

The model's estimates after taking the polls out were 15.5%, 17.7%, 16.3% and 12.3%.
FreeRTOS gains less than modelled because its run length is partly set by the timer tick.

### Cost in timing and area

Open-source estimates (JFPU-CNN-SOC `study/timing`, Yosys + nextpnr-xilinx, Artix-7 -1,
block-RAM memories): **estimates, not Vivado results**.

| | before (main) | with the predictor |
|---|---|---|
| core alone: LUTs (logic) | 3,578 | 3,975 (+397, +11%) |
| core alone: LUTs as RAM (RAM32M) | 0 | 32 (8 RAM32M) |
| core alone: flip-flops | 2,246 | 2,360 (+114) |
| core alone: post-synth worst path (raw) | 10.90 ns | 10.31 ns |
| core alone: nextpnr, median of 6 seeds | 71.4 MHz (66.8-76.0) | 62.4 MHz (57.5-67.3) |
| detector SoC: CPU's worst path (est) | 9.95 ns | 9.55 ns |
| detector SoC: LUTs / FFs / RAM32M | 23,870 / 26,884 / 160 | 24,055 / 26,998 / 168 |

The two kinds of estimate disagree, and neither is Vivado:

- The logic-depth estimate (the one calibrated to Vivado, guide 31, within about 4%) gets
  *shorter*: 10.31 ns raw for the core alone, and 9.55 ns est for the CPU in the detector,
  where its worst path is the ALU forwarding path into the CSRs. The predictor's own worst
  path in the detector is 8.68 ns est (the registered table update).
- nextpnr's median Fmax for the core alone dropped from 71.4 to 62.4 MHz. Every one of its
  six critical paths is the same kind as on main: a result forwarded from MEM/WB -> the
  branch or ALU compare -> the trap logic -> a CSR flop. None goes through the table, `bp_ok` or the
  prediction flops. The swing comes from the netlist: the previous revision of this branch
  (`76df8fc`, the same predictor with `bp_ok` taken from the decoder instead of the raw
  instruction bits, a 10-line difference) placed at a median of 70.2 MHz and synthesized to
  3,765 LUTs, against 3,975 now. So nextpnr's spread between two near-identical netlists is
  about 12% here, bigger than anything the predictor's logic adds. Guide 31 found nextpnr
  30-45% pessimistic and noisy; it is a placement check, not a number to sign off on.
- The review checked this with 8 seeds each (1-8): main median 70.7 MHz (64.2-76.0), this
  branch with `BTB_ENTRIES=0` (no table, no prediction flops, 3,714 LUTs) 65.0 MHz
  (56.7-68.7), and the branch as is 62.7 MHz (57.5-67.3). So most of the drop appears with
  the predictor compiled out; what the predictor itself adds is ~2 MHz, inside the seed
  spread. On the nine critical paths looked at (seeds 1-3 of each build), wires are 11-16 ns
  and logic 1.4-2.3 ns (10 LUT levels on all three builds): nextpnr is scattering a small
  core over a big chip.
  That still leaves "no Vivado run" as the open item, not "proven noise".

If Vivado shows that forwarding -> compare -> trap -> CSR path failing at 100 MHz, that path
was already the core's worst on main; the predictor doesn't lengthen it.

## Verification

- `make test` (unit tbs, the pipeline tbs and firmware in all four memory configs) passes.
- Formal (`formal/isa.sby`): the ISA checks hold with the predictor in. The solver can give
  a pc a different instruction each time it is fetched, so stale entries and replays happen
  in the proof even though they never happen on hardware; `c_bp_hit`, `c_bp_wrong`,
  `c_bp_jal` and `c_bp_rp` show each case is reached (step 8, well inside the depth).
  `formal/mutate.py` has ten predictor mutants (checks removed, wrong fix-up targets,
  a replay that retires, stores or skips the instruction, an unsigned offset), each caught.
  Six of them were first missed: they were on the pc tasks, which follow the pipeline's
  own redirects and stop at depth 12. A wrong redirect target only shows against the spec
  (`insn_next`, ctrl tasks), and a replay's damage only shows ~14 steps in, so those run on
  the depth-16 trap tasks. Another candidate (a flush that keeps `bp_pt`) turned out to
  change nothing: the flushed slot also loses valid, Branch and Jump.
  The review added four more: a replayed instruction that writes its register, loads, writes
  a CSR or returns from `mret`. The load one first passed: the harness only checked that
  stores come from valid instructions. A read can have a side effect on the SoC (an IO
  register that pops a FIFO), so `mem_rd_valid` now checks loads the same way. All fourteen
  are caught.
- dv (`make -C dv cov-regress`): 18 `pipe:bp:*` bins. `bp:replay` and `bp:stale` are
  illegal there: with a real program they mean the table is broken.

## Measuring

Build any simulation with `+define+BP_TRACE` and `rv32i_datapath` writes `bp_trace.txt`:
one line per retired branch or jump (pc, kind, taken, target, rd, rs1, predicted,
redirected), then `END <cycles> <retired>`. In JFPU-CNN-SOC:

    make sim PROG=infer SIM_DIR=sim/obj_bp XVFLAGS=+define+BP_TRACE
    (cd /tmp && .../sim/obj_bp/infer/Vsoc_top)
    python3 ip/riscv-core/tools/bp_model.py /tmp/bp_trace.txt --poll 1bc

`--poll` takes the pcs of status-poll branches (find them in the objdump: a load from an
accelerator or UART register, a mask, a branch back).
