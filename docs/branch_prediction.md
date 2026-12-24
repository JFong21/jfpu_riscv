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

- `bp_redirect = bp_pt ? !redirect_taken : redirect_taken`: one XOR after the compare,
  where `redirect_taken` itself used to go. `bp_pt` and `bp_rp` are flops.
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

TIMING_AND_AREA

## Verification

- `make test` (unit tbs, the pipeline tbs and firmware in all four memory configs) passes.
- Formal (`formal/isa.sby`): the ISA checks hold with the predictor in. The solver can give
  a pc a different instruction each time it is fetched, so stale entries and replays happen
  in the proof even though they never happen on hardware; `c_bp_hit`, `c_bp_wrong`,
  `c_bp_jal` and `c_bp_rp` show each case is reached (step 8, well inside the depth).
  `formal/mutate.py` has nine predictor mutants (checks removed, wrong fix-up targets,
  a replay that retires or stores, an unsigned offset), each caught.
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
