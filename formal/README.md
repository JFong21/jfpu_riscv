# Formal ISA checks for the rv32i pipeline

A small, home-made [riscv-formal](https://github.com/YosysHQ/riscv-formal): the pipeline's
*retired instructions* are checked against the RV32I spec, for every instruction sequence the
solver can find, up to 12 cycles from reset (20 for the register checks). The harness and the reasoning behind every check
are in `rv32i_isa_formal.sv`; the JFPU-CNN-SOC repo's `docs/learn/15-formal.md` (section 15.11)
explains the method for beginners.

## What is checked

The harness builds an RVFI-style record of each retiring instruction by watching the
datapath's own pipeline registers (no new ports in the RTL): instruction word, pc, the rs1/rs2
values it used after forwarding, rd and the value written, the next pc EX chose, the memory
access MEM made. Then:

| check | task prefix | property |
|---|---|---|
| insn | `alu_`, `ctrl_`, `mem_` | rd, next pc, load/store address and store data match the spec for that instruction (OP/OP-IMM; LUI/AUIPC/JAL/JALR/branches; loads/stores/FENCE) |
| reg | `reg_` | rs1/rs2 values used equal what the last writer of that register wrote (catches forwarding and hazard bugs) |
| pc | `pc_` | each retired pc is the previous one's next pc, from the reset vector |
| live | `pc_` | an instruction retires at least every 7 cycles |
| mem | `pc_`, `trap_` | only valid instructions drive a store or a load onto the data bus (a load can have side effects: an IO register that pops a FIFO) |
| trap | `trap_` | the trap architecture (docs/interrupts.md) against a shadow of the CSRs kept from the spec: no illegal/ecall/ebreak and no misaligned load, store, jump or taken branch retires, and each traps with the right mcause/mtval (address or target for a misaligned one); traps are precise (the killed instruction is the next on the path, mepc is its pc, the pc goes to mtvec or BASE+4*cause); an interrupt is taken only when enabled and pending and is the highest priority, and no instruction retires while one was due; mret goes to mepc; CSR reads return the shadow's value |
| reg, with traps | `regtrap_` | the reg check with any instruction word and free interrupt lines: forwarding into and out of CSR instructions, and around traps |
| M | all of the above | with `RV32I_MDU_ALTOPS` the M unit computes cheap stand-ins (`spec_mdu`: `mul` = a ^ k, `div` = (a - b) ^ 1, ...) and divides in 2 steps, so M instructions are in every task's instruction stream: their results, the operands the unit latched (what the record takes for them), forwarding in and out, flushes, interrupts waiting for them. `mdu_live`: an M instruction waits at most 5 cycles of its own; `mdu_hold`: nothing retires, traps or redirects meanwhile |
| Xjfnn | all of the above, `nn_alu_i0d0` (the alu check at depth 14), and `nn_trap_i0d0`/`nn_trap_i1d1` (the alu check with interrupts and traps, depth 14) | with `RV32I_NNU_ALTOPS` `nn.mac` adds `rs1 ^ rs2` and `nn.rq` returns `acc ^ cfg` (same latencies), so the neural-network instructions are in every task's stream. The harness keeps its own four accumulators (`sh_acc`), updated from the spec only when an instruction retires, and `nn.acc`/`nn.rq` results must equal them: a killed `nn.mac` must not count and a read must see every older one. Their operands are what the unit took (`cfg_q`/`nv_q`), checked by reg. `nn_live`: a read waits at most 6 cycles of its own; `nn_hold`: nothing retires, traps or redirects meanwhile |
| all, with bus waits | `stall_` | mem, pc, reg and trap again with `STALLS=1`: whenever MEM holds a load or store, the solver may hold the bus (`mem_stall`) for any number of cycles. Nothing may retire, commit, trap or write twice, and forwarding must survive the frozen pipeline. i0d0 and i1d1 only, depth 12 |
| debug halts | `dbg_` | pc, reg and mem with `DEBUG=1` (docs/debug.md): the halt and resume requests are free inputs, so a debugger may halt the pipeline on any instruction in any state (load-use, M unit busy, branch prediction, bus wait in `dbg_stall_pc`) and resume at any time. Nothing may be lost, repeated or corrupted by a halt, a store or load killed by it never reaches the bus, and `live` doesn't count halted cycles. No abstract register writes (they change x without an instruction); stepping, triggers and ebreak entry need SYSTEM instructions, so they are checked in simulation (dv `DebugTest`, `tests/debug`). i0d0 and i1d1, depth 14, ABC. `coverdbg`: a halt, a retirement after the resume, and a halt that kills a store |
| instruction cache misses | `ic_` | alu, ctrl, mem, pc, reg, pc with bus waits and trap with `ICACHE=1` (docs/caches.md): `if_miss` is a free input, so any instruction in ID may miss, as often as the solver likes (the refetched one may miss again). The pipeline must drop it, fetch it again and retire the same stream; `live` doesn't count the cycles a miss costs. `fence.i` needs the whole core (the cache sync in `rv32i_core`), so it stays illegal here and dv checks it. i1d1 only (the cache needs `IMEM_SYNC=1`). Mutants `ic_*`: a missed instruction that runs anyway, a refetch to the wrong pc, no IF/ID flush on the refetch, a refetch that outlives a redirect |
| F extension | `f_` | with `F_EXT=1` and `RV32I_FPU_ALTOPS` (the unit's arithmetic a cheap function of its operands, 3-5 cycles): `f_insn_*` (each F instruction's result goes to the right register file, `fflags` and FS Dirty exactly as the spec says, `flw`/`fsw` address and data, the hazard flag `fp_pend` from flops equals the direct compare), `f_reg_*` (a watched f register is never read stale or overwritten by a killed instruction), `f_alu_`, `f_mem_`, `f_pc_`, `f_regtrap_`, `f_stall_*` (the integer checks again with F instructions mixed in, traps and bus waits), `f_trap_*` (the trap spec with F: it shadows `mstatus.FS`, `frm` and `fflags`, so an F instruction or F CSR access while FS is Off, or dynamic rounding with `frm` 5-7, must trap as illegal and nothing else F does may; depth 12). `fcover`/`fcovertrap` reach the hazard waits, an integer result, flags, an interrupt killing a waiting op, and both F illegal-instruction traps. The unit itself is `fpu.sby` (below) |
| no register-file reset | `rf0_` | with `RF_RESET=0` (rv32i_core's option for LUT-RAM registers): the x registers start with whatever the solver picks. `rf0_reg_*`, `rf0_regtrap_i0d0`, `rf0_stall_reg_i1d1`: the watched register is checked once written (x0 from the start). `rf0_alu_i0d0`, `rf0_ctrl_i1d1`, `rf0_mem_i0d0`, `rf0_pc_i0d0`: the other checks with junk in the registers. `rf0_cover` reaches a read of junk (not 0) from a register nothing wrote |

Each runs in all four memory configurations, suffix `iXdY` = `IMEM_SYNC=X, DMEM_SYNC=Y`.
`covertrap` shows an interrupt (direct and vectored), an illegal instruction, an ecall, an mret,
a forwarded CSR source, an interrupt on a taken branch, and misaligned load, store, jalr and
branch traps (plus a not-taken branch to a misaligned target that retires) are all reachable.
`coverstall` adds a load held by a 2-cycle wait, a forward right after a wait, and an
interrupt taken the cycle a wait ends.
`cover` shows the hazards the checks exist for actually happen: EX/MEM and MEM/WB forwards, a
load-use stall, a taken branch, a store, a JALR depending on a recent write.

The arithmetic itself (the real multiplier and divider) is not proved here: a 32-bit multiplier
is beyond an SMT solver, and the stand-ins are what riscv-formal does too. Simulation covers it
(`tb/tb_rv32i_mdu.cpp`, `tests/asm/muldiv.S`, the dv ISS).

Assumptions: without traps (`alu_` to `pc_`), legal RV32IM encodings only, interrupt lines low,
and no misaligned access or jump/branch target (assumed on the spec's values);
the `trap_`/`regtrap_` tasks take any instruction word and any interrupt lines, so misaligned
accesses and targets happen there. Bus waits only in the `stall_` tasks and `coverstall`. Loads are checked at the datapath
boundary: rd receives `dmem_rdata`; the byte-lane extraction in `rv32i_dbus` is not included.

## Address translation (MMU=1): `mmu.sby`

`isa.sby` runs the datapath without the MMU. The MMU block itself, `rv32i_mmu` (instruction
and data TLBs, the page-table walker, permission checks, the late flush; `docs/mmu.md`), has
its own harness, `rv32i_mmu_formal.sv`. It picks one virtual page, any page, and gives the
walker a page table whose two entries on that page's path (and the root, `satp`) are free
values; every other word the walker reads is anything at all. Against the spec's Sv32 walk of
that table, written out in the harness:

| check | property |
|---|---|
| `d_ok`, `i_ok` | a TLB hit on the page: a translation exists, the physical page is the spec's (megapages keep VPN[0]), and the permission verdict is the spec's for the privilege level, SUM, MXR, load/store/fetch, A and D (Svade: A = 0, or a store with D = 0, faults) |
| `d_walk` | a data walk reports the spec's outcome: none, page fault (invalid, W without R, misaligned megapage, pointer at level 0), access fault (past 4 GiB) |
| `i_walk` | a remembered fetch fault (`i_wf`) is a real one, of the right kind |
| `d_first`, `w_short`, `w_down` | a data request goes before a fetch's, a walk reads at most twice and its other states last a cycle: with reads acked within W cycles a data walk ends within two walks' time, 2(3 + 2(W + 1)) cycles |
| `w_hold` | the read request holds its address until acked |
| flush | the page table may change at a flush (seen from the next cycle, like a satp write). Every check above is against the *current* table, so nothing filled from the old one may answer, including from a walk already running when the flush came; this is what checks the late flush (`fl_q`) and the walk kill |

`inv_*` are invariants on the TLB entries and the walker that make the checks inductive, so
`mmu_prove` (8-entry TLBs) and `mmu_small` (2 entries, so replacement wraps) hold at any depth,
not just from reset to a bound: about 4 minutes and 1 minute with z3 (yices doesn't finish
the induction step). `mmu_bmc` is BMC from reset to depth 16, bit-level in ABC, in seconds:
what `mutate.py` runs for the 21 `mmu_*` mutants. `mmu_cover` reaches a megapage and a 4 KiB
hit, a denied store, a fetch hit in U, walk page and access faults, a remembered fetch fault,
a refill after a flush that came mid-walk, and a hit after more fills than the TLB has
entries. What the harness assumes is the datapath's side: a data walk request is held until
done and no flush comes meanwhile (the load or store waits in EX); the bus acks a walker read
only while asked, after any number of cycles (an earlier version also assumed an ack
within 2 cycles, narrower than a D-cache miss to DDR2; the proofs pass without it). How the datapath uses the answers is tested by
`tests/sys/mmu.S` and riscv-tests (`make sys-test`, `tests/sys/mutate.py`).

    sby -f mmu.sby mmu_prove      # also mmu_small, mmu_bmc, mmu_cover

## Coherent caches (HARTS > 1): `coh.sby`

`rv32i_coh_formal.sv` puts two snooping write-through data caches (`rv32i_dcache` with 2 sets,
`SNOOP=1`) behind `rv32i_coh` and a memory model, and lets each hart load and store words
anywhere in a 128-byte space. It picks one word (any word) and keeps what memory holds there.

| check | property |
|---|---|
| `coh_c0`, `coh_c1` | a valid line holding the word has memory's value, or this hart's own store not yet taken; outside the one-cycle snoop window and a fill on that set |
| `fill_c0`, `fill_c1` | a load that missed returns memory's value (or its own pending store) |
| `lock` | while one hart holds the bus lock, no other hart's write is taken |
| `route` | each read answer goes to the hart that asked (reads answered in order) |
| `snoop` | every write taken is snooped to the other hart, the next cycle, with its line, and never to the writer |

`inv_*` make it inductive: `coh_prove` holds at any depth (k-induction, depth 3, z3, about
1.5 min). `coh_bmc` is BMC to depth 16 with yices (about 5 min; ABC refuses the x bits), and is
what the 9 `coh_*` mutants in `mutate.py` run. `coh_cover` reaches an invalidate, a fill kill,
the line valid in both caches, and the lock held. The I-cache snoop and the datapath's side (lock
FSM, fences, reservation) are tested in the SoC (`make smp-test`, `make xv6-smp-test`).

    sby -f coh.sby coh_prove      # also coh_bmc, coh_cover

## The bus lock of one hart (HARTS > 1): `lock.sby`

`coh.sby` drives the caches with no datapath, so it couldn't see the lock FSM in
`rv32i_datapath` (the 2026-12 two-hart xv6 hang: an amo that missed in the TLB with the lock
held came back from the walker and waited for the lock it already had). `rv32i_lock_formal.sv`
builds the datapath as one hart of several (`COH=1`, `MMU=1` with 1-entry TLBs, `A_EXT=1`,
`DEBUG=1`) and makes the other harts and the rest of the core the environment: the grant comes
0-2 cycles after the request (a flop, dropped the cycle after the request, as `rv32i_coh` does),
walker reads are acked within a cycle, the locked store is taken for memory 1-3 cycles after
`lk_st`, and this hart's earlier stores drain within 2 cycles. Instruction words, data, page
table entries, interrupt lines, snoops and debug halt/resume are free, so the solver writes the
program itself (`satp`, `mstatus.MPRV`, then an amo that walks).

| check | property |
|---|---|
| `lk_live` | `lk_req` is never high N = 40 cycles in a row: with every answer bounded, a hart holding the lock longer is stuck |
| `lk_halt` | a halted hart neither holds nor asks for the lock |
| `lk_look` | an amo or sc leaves `X_LOOK` only with the lock granted this cycle and the last (writes taken as it was given are snooped by then) |
| `lk_held`, `lk_mop` | in `L_HOLD` the lock is granted (the walk never loses it); an amo's read / sc's store decision only in `L_HOLD` with the lock |
| `lk_store`, `lk_wait` | the locked store goes down the pipe only with the lock, which is kept until the data cache has taken it |

`lock_bmc` is BMC from reset to depth 64 in ABC (about 20 s). The longest legal run of `lk_req`
it finds is 24-27 cycles (an amo walking the page table under the lock; `lock_cover` reaches 24),
and the first request comes about 12 cycles in, so a stuck hart reaches 40 well inside the
bound. It is BMC, not a proof: a hang that needs a longer setup isn't covered, and k-induction
over the whole datapath would need many more invariants. Mutants `lock_rewait_after_walk` (the
bug above; fails only `lk_live`), `lock_one_grant_cycle`, `lock_kept_after_trap`,
`lock_no_wdone_wait`. `lock_cover` reaches an amo that walks under the lock and stores, a trap
with the lock held, a halt after a locked access, and a 24-cycle run. Two harts together, and
the starvation rules in `rv32i_coh`, stay with `coh.sby` and the SoC tests.

    sby -f lock.sby lock_bmc      # also lock_cover

## The F unit: `fpu.sby`

`rv32i_fpu_formal.sv` drives `rv32i_fpu` alone with any operands, operation and rounding mode,
random holds and flushes, and checks it against a spec written separately from the RTL:
`fpu_exact` (sign injection, min/max, compares, `fclass`, moves: result and flags exactly),
`fpu_cvtw` (`fcvt.w[u].s` in all five modes, saturation and NV/NX exactly), `fpu_cvts`
(`fcvt.s.w[u]`, rounding exactly), `fpu_spfma` and `fpu_spdiv` (add/mul/fma, div/sqrt: every
case the spec decides outright, NaN in, inf x 0, x - x, division by zero, signed zeros, and
"a NaN result is canonical, NV/DZ only where the spec says"), `fpu_cover`. Each well under a
minute with yices. General rounding of products and quotients is left to the SoftFloat
testbench. Mutants `f_sgnjx`, `f_cvtw_sticky`, `f_rnd_sticky`, `f_fma_infzero`.

    sby -f fpu.sby                # all six tasks

## Vector loads and stores (V_EXT=1): `vls.sby`

`rv32i_vls_formal.sv` runs `rv32i_vec` on its own with one vector load or store and checks the
micro-ops it sends down and how it stops part way, against a spec written from the instruction
bits (the (element, field) pairs from `vstart` on, each with its address and register byte):
every micro-op does the next active pair not yet done (or, unit-stride, an aligned word of them),
nothing is skipped or done twice, addresses go through the TLB when translated; on an interrupt
`vstart` is the first element not done and nothing of it was done; on an exception `vstart` and
`mtval` name the faulting pair and the cause fits (misaligned only for a misaligned address);
fault-only-first trims `vl` right; and a load killed after any of its micro-ops went down tells
the CSRs to set VS Dirty. One task per instruction shape (instruction word, vtype and vl fixed;
`vstart`, rs1/rs2, v0, the index register, stalls, interrupts and the TLB symbolic), BMC from
reset with ABC, depth 24 (18 for the merged-word e8 shapes, the hardest), 5-40 min each and
an hour or more for the e8 ones. The arithmetic and the register-file reads are cut. Each shape
also has a `fin_*` cover task (yices, ~10 s): the instruction can run to the end with at least
one micro-op and every active pair done, so none of the shape's checks passes vacuously (an
assumption that ruled out every run, or a unit that called the shape illegal, would show here).

It found one real bug when written: a segment load whose field 0 of element `vstart` was
written and whose field 1 then faulted on the next page stopped with `vstart` unchanged, so VS
stayed Clean though a register had changed. The unit now reports `wrote` to the CSRs.

    sby -f vls.sby ld_seg2_xl     # one shape
    ./run_all.sh 1 vls            # all 15 + 19 cover tasks, one at a time (two tasks of one .sby at once
                                  # crashed sby here on its shared status database; copy the .sby per
                                  # worker to run several)

## The out-of-order core (OOO=1): `ooo.sby`

`rv32i_ooo_formal.sv` checks `rv32i_ooo` (docs/out_of_order.md) on its own, with the solver
writing the program (any word on both fetch ports every cycle), any value on loads, any bus
wait states on IO and, in the trap tasks, any interrupt lines. The architectural state of an
out-of-order core changes in one place, commit, so the record is taken there: instruction and pc
from the reorder buffer, the rd write from the arf's write ports, the operands from the arf
(the second commit of a pair sees the first one's write). The arf is itself checked against the
commit writes (`arf_reg`), so a wrong operand anywhere on the way (rename, wake-up, a stale
result bus value, a checkpoint restore) shows as a wrong result at commit. The header of
`rv32i_ooo_formal.sv` lists every check.

Everything runs on a small configuration that fills and wraps every queue quickly: ROB 4, issue
queue 2, load/store queue 2, 2 checkpoints, return stack 2, fetch queue 4, no BTB, no NN unit.
The ALU, M and NN units are replaced by cheap stand-ins (`RV32I_ALU_ALTOPS`, new, beside the
existing M/NN ones), so these tasks check where operands and results go, not arithmetic.

| task | engine | what | time (4-core container) |
|---|---|---|---|
| `prove` | k-induction, depth 3 (yices) | internal invariants, **any depth**, with bus wait states, any instruction words, traps and interrupts | ~22 min |
| `inv` | BMC depth 16 (ABC) | the same internal invariants, bounded | ~25 min |
| `insn` | BMC depth 10 (ABC) | each committed instruction's rd write against the spec | ~2 min |
| `pc` | BMC depth 10 (ABC) | the committed pcs form one path; committed words match imem | ~4 min |
| `st` | BMC depth 10 (ABC) | bus stores == committed stores, in order, once; IO reads only for the next commit; with wait states | ~2 min |
| `trap` | BMC depth 10 (ABC) | traps, interrupts, mret and CSR reads against a CSR shadow, any instruction words | ~1 min |

Every check task fails for at least one mutant (below), so none of them passes vacuously. The
harness also has cover statements (dual commit, a full ROB, mispredict, loads going early, store
then load, wrong-path kill, interrupts); yices reached the first four at steps 5-7 in 20
minutes, but the deeper ones take hours, so there is no cover task.

**What is proven without a bound** (`prove`), on the small configuration, with bus wait states,
any instruction words (illegal ones too), traps and interrupts: every result on the result bus is for an instruction that is in flight and
not finished (the RTL's own simulation check), no committed store is ever dropped before it
reaches the bus, and `io_pend` is only set for an IO load that really went out. The induction
needed about 40 more invariants (`CHK_IND`): each unfinished instruction is in exactly one place
(issue queue, a load/store queue entry, an ALU stage, the M unit, M or W of the memory pipe, the
IO result flop), the queue's shape (count, committed entries a prefix from the head, ages and ROB
links), the memory stages, and each checkpoint's saved state (owned by an unfinished branch in
flight; its saved queue tail between the head and the current tail).

**What is checked only to a bound**: the ISA checks (`insn`, `pc`, `st`, `trap`) at depth 10
from reset, and the invariants alone at depth 16 (`inv`). Ten cycles after a 2-cycle reset is
enough to fill the small ROB, commit pairs, run instructions out of order, mispredict and kill
the wrong path, but **not for any instruction fetched after a redirect (a mispredict, a trap,
mret) to commit**: the first mispredict comes at step 7 and the refetched instruction would
commit around step 14. So the ISA checks only ever see the first path from reset (wrong-path
work is killed, and they check that nothing of it commits or reaches the bus). Restarting from
a restored checkpoint is checked only by the internal invariants (unbounded, above) and by
simulation (dv, fwsim). A mutant that restarts a mispredict one word past its target is not
caught by any task here; `pc` at depth 16 had not reached step 11 after 15 minutes. Each extra
step costs about 3.5x the one before (step 15 of `inv` takes ~25 minutes on its own), so these
depths are about as far as this solver goes.

**What isn't covered**:
- the default sizes (ROB 16, issue queue 8, load/store queue 8, 4 checkpoints), the BTB and the
  NN unit. The small configuration has the same logic with smaller counters; a bug that needs a
  full 16-entry ROB, or a BTB prediction, is not seen here.
- arithmetic (stand-ins, above). The real ALU is proven in `isa.sby`; M and NN arithmetic only in
  simulation, as for the in-order cores.
- the induction is for the internal invariants only. The ISA checks themselves are not proven
  unbounded: an instruction that commits a wrong value at cycle 50 is caught only if the
  internal invariants break on the way.
- liveness (no deadlock) only to a bound (`CHK_LIVE`, off in the tasks; the internal invariant
  `io_pend_sent` caught the interrupt-vs-IO-load freeze as a safety property instead).
- ordering of memory-like IO (`IOMEM_LO/HI`) against polls of the same device, and anything
  outside the core (bus, caches: OOO=1 has none).

### What it caught

All three IO-path bugs the core's review and dv runs found, put back as mutants (`mutate.py`,
`ooo_*`), are caught: an IO store leaving the queue while the bus held the access before it
(`inv`: `st_kept`, frame 11, ~30 s), a memory-like IO load killed during a bus wait reaching the
result bus with its old tag (two mutants: held in M, `inv`: `cdb_in_flight`, frame 12, ~40 s;
held in W, beyond BMC depth 13, but `prove`'s induction step fails on `ind_live` in ~5 min) and
`io_pend` set in a stalled cycle (`inv`: `io_pend_sent`, frame 15, ~15 min). An induction
failure is weaker evidence than a BMC trace (the failing state might be unreachable), so
`mutate.py` counts it as caught only because the unmutated design proves. The black-box ISA
checks do not reach these depths. Four more mutants check that each ISA task can fail at all
(a pair's rs2 dependence, a pair's pc, a store's address, mepc).

It also found a new bug, while making the invariants inductive: a checkpoint's saved load/store
queue tail (`ck_lt`) fell behind the head as loads younger than the branch issued and left
while the branch waited. With younger branches mispredicting, wrong-path loads come and go
without limit, and past 2 x LQ_N the wrap bits no longer told behind from ahead: a mispredict on
the old branch then restored a tail ahead of the head, and a committed store was lost. Fixed in
`rv32i_ooo` (the saved tail moves along with the head); `tests/asm/ooo_ckwrap.S` fails before
the fix and passes after (fwsim, OOO=1). The `inv` BMC ran to depth 15 on the unfixed design without
finding it: it needs more than 2 x LQ_N younger loads to leave past one waiting branch. The `ooo_ck_tail_wrap` mutant shows up as the
induction failing (`ind_ck_lt`, UNKNOWN in ~2 min), which `mutate.py` counts as caught.

    sby -f ooo.sby prove          # one task
    ./run_all.sh 1 ooo            # all of them, one at a time

## Default core unchanged: `equiv.sh`

`formal/equiv.sh <commit> [-G ...]` is a Yosys equivalence check (equiv_simple + equiv_induct)
of the working tree's `rv32i_core` against another commit's, for one set of parameters (the
memories cut to 16 words so they can be matched too). Used when a change is meant for one build
only: the MMU timing work (docs/mmu.md, Cost) left the default core (14,107 points), a
DEBUG + caches build (18,469) and an `A_EXT=1` build without the MMU (14,361, where the new `xm_q` /
`xb_q` flops are live) proven identical to master. Compare against `origin/master` if your local
`master` may be stale. Ports the working tree has and the older commit lacks are cut off (inputs
tied to 0): the several-harts work left the default core (14,145 points) and a caches + MMU + A +
DEBUG build (20,179) identical to master that way. The F extension left the default core
(14,219 points) and a caches + MMU + A + DEBUG build (20,339) identical; its decode bits ride in flops of their own beside the pipeline
registers so the structs, and so the flop names, stay the same. The vector unit (`V_EXT`,
docs/vector.md) left the default core (14,924 points) and a caches + MMU + A + DEBUG build
(21,044) identical the same way.

## Running

```sh
pip install yowasp-yosys yices-solver z3-solver   # then link yosys, yosys-smtbmc, sby to the yowasp-* names (z3: mmu.sby's proofs)
apt install yosys-abc                     # ABC, for the reg_* tasks (see isa.sby)
formal/run_all.sh 4                       # all 90 tasks (isa.sby), 4 at a time; writes formal/results.txt
cd formal && sby -f isa.sby reg_i0d1      # one task
python3 formal/mutate.py 4                # inject the known bugs in formal/mutate.py (pipeline/load-use, trap, misaligned, stall, M, branch prediction, debug, I-cache refetch), check each is caught
```

Results on the cloud container (4 cores), 2026-12-22: all 39 tasks pass in 24.5 minutes with
4 jobs (a simulation was sharing one core). alu/ctrl/mem tasks take 1.5 to 4 minutes each, pc
under 1, reg (ABC, depth 20) about 15 seconds, trap/regtrap (ABC, depth 16) about 5 minutes
each, stall_* (depth 12) 1 to 5 minutes. A free bus wait makes every step much harder for the
solver (trap at depth 11 took 134 s with waits against 6 s without), hence the lower depth and
the two extreme memory configurations only.

Run times have grown since then, as the core gained branch prediction, debug, caches and
Xjfnn. Measured on the same 4-core container, 2026-12-25 (core master 03bf997, 4 tasks at a
time): the depth-16 trap tasks are now the long pole. trap_i1d1 and trap_i1d0 take 68 minutes
each, trap_i0d1 95, ic_trap_i1d1 101 and trap_i0d0 119. Most of that is the last two steps
(each step costs 3-4x the one before). regtrap takes 4 to 8 minutes, stall_trap and stall_mem
about 5, dbg_trap 2.5, nn_trap about 2, and the cover tasks 3 to 9. The whole of
`run_all.sh 4` is therefore several hours, longer than a 30-minute background job, so run the
trap tasks on their own. They were about 1.4x faster per step before Xjfnn, so most of the
growth came earlier.

## Bug injection

`mutate.py` checks the checks. Every mutant must make its task fail:

| mutant | caught by |
|---|---|
| forwarding prefers MEM/WB over the newer EX/MEM result | reg (`reg_rs1`) |
| IF/ID not flushed on a taken branch | pc (`pc_cont`) |
| DMEM_SYNC: consumer two behind a load not stalled | reg (`reg_rs2`, i0d1) |
| SRA computed as SRL | alu (`insn_rd_data`) |
| load-use stall ignores rs2 | reg (`reg_rs2`) |
| a held consumer doesn't take WB's write of its source (no operand refresh) | reg (`reg_*`, i0d1) |
| EX commits while it waits on a load | pc |
| a store waiting on a load reaches memory | pc (`mem_valid`) |
| an M instruction starts before its load-use wait ends | reg |
| a load waiting on a load still reads the bus (stale address, IO read side effects) | mem (`ld_flags`) |
| an instruction waiting on a load still writes its register | reg |
| no operand refresh for rs2 | reg (`reg_*`, i0d1) |
| load-use flags move while the bus freezes the pipeline | stall_reg (`ld_flags`) |
| JALR target without bit 0 cleared | ctrl (`insn_next`) |
| a trapped store still reaches memory | trap (`mem_valid`) |
| mepc = pc + 4 | trap (`trap_mepc`, `mret_next`) |
| interrupts ignore mstatus.MIE | trap (`irq_enabled`) |
| software interrupt ahead of external | trap (`irq_enabled`) |
| vectored mode ignored | trap (`trap_vector`) |
| no flush behind a trap | trap (`pc_cont`) |
| csrrc sets instead of clears | trap (`csr_read`) |
| CSR write takes rs1 unforwarded | trap (`csr_read`) |
| store funct3 011 (sd) accepted | trap (`trap_no_illegal`) |
| mret leaves MIE off | trap (`irq_not_missed`) |
| ebreak mtval 0 | trap (`exc_tval`) |
| CSR rs1 not counted for the load-use stall | regtrap (`reg_rs1`) |
| lh/lhu/sh at an odd address not checked | trap (`no_misaligned`) |
| lw/sw checks only address bit 1 | trap (`no_misaligned`) |
| a branch to a misaligned target traps even when not taken | trap |
| jal/jalr target checked on bit 0 instead of bit 1 | trap |
| misaligned load/store mtval = pc | trap (`exc_tval`) |
| misaligned store reported as a load (mcause 4) | trap (`exc_cause`) |
| ID/EX keeps moving during a bus wait | stall_pc |
| IF/ID keeps moving during a bus wait | stall_pc |
| EX commits (traps, retires) during a bus wait | stall_trap |
| MEM/WB keeps moving during a bus wait | stall_reg |
| M instruction doesn't hold IF/ID/EX | pc |
| EX/MEM bubbles behind a busy M instruction still write rd | regtrap |
| M unit takes rs1 unforwarded | reg (`reg_rs1`) |
| EX commits while the M unit is busy | pc (`mdu_hold`) |
| multiply result taken a cycle early | alu (`insn_rd_data`) |
| finished result not cleared when the instruction leaves EX | alu |
| interrupt taken in the middle of a computation | trap (`mdu_hold`) |
| branch prediction: the ID check (`bp_ok`) ignored | pc (`pc_cont`) |
| branch prediction: the offset not compared | pc (`pc_cont`, i1d1) |
| branch prediction: `jalr` taken for a predictable `jal` | trap (`pc_cont`) |
| a predicted branch that falls through isn't corrected | ctrl (`insn_next`) |
| a predicted `jal` redirects again (to pc + 4) | ctrl (`insn_next`, i1d1) |
| a predicted branch that falls through is sent to its target | ctrl (`insn_next`, i1d0) |
| a replayed instruction also retires | ctrl (`insn_next`) |
| a replayed store reaches memory | trap (`mem_valid`) |
| a replay refetches the next instruction instead of itself | trap (`pc_cont`) |
| predicted target adds the offset unsigned | pc (`pc_cont`) |
| a replayed instruction writes its register | regtrap |
| a replayed load reaches the bus | trap (`mem_rd_valid`) |
| a replayed CSR instruction writes the CSR | trap |
| a replayed `mret` returns | trap |
| debug mode: a younger store behind the halted instruction reaches memory | dbg_pc (`mem_valid`) |
| debug: the halted (killed) instruction's store goes out, then again after the resume | dbg_pc (`mem_valid`) |
| debug mode: a younger instruction behind the halt writes its register | dbg_reg |
| debug: resume at dpc + 4 (the killed instruction is skipped) | dbg_pc (`pc_cont`) |
| debug: a resume request while running redirects | dbg_pc (`pc_cont`) |
| an `nn.mac` held in EX counts once per cycle | nn_alu (`insn_rd_data`) |
| a read doesn't wait for older `nn.mac`s to land | alu (`insn_rd_data`) |
| a read takes its operand after the wait (stale forward) | reg |
| a read takes its operand during a load-use hold | reg (i0d1) |
| EX doesn't wait for a read | alu (`insn_rd_data`) |
| an `nn.mac` lands in the wrong accumulator | nn_alu (`insn_rd_data`) |
| an `nn.mac` killed by an interrupt or trap still counts | nn_trap |
| a read killed after its result was in still sets its accumulator | nn_trap |
| MMU: fetch lookups not masked while the flush lands | mmu_bmc (`i_ok`) |
| MMU: data lookups not masked while the flush lands | mmu_bmc (`d_ok`) |
| MMU: a killed walk still fills the TLB | mmu_bmc (`inv_ient`) |
| MMU: a flush doesn't kill a running walk | mmu_bmc (`inv_pte1`) |
| MMU: misaligned megapage accepted | mmu_bmc (`inv_dent`) |
| MMU: pointer at level 0 not a fault | mmu_bmc (`d_walk`) |
| MMU: leaf past 4 GiB accepted | mmu_bmc (`inv_dent`) |
| MMU: W without R accepted | mmu_bmc (`inv_dent`) |
| MMU: root table past 4 GiB accepted | mmu_bmc (`inv_rd1`) |
| MMU: S-mode may run U pages with SUM | mmu_bmc (`i_ok`) |
| MMU: MXR ignored | mmu_bmc (`d_ok`) |
| MMU: store to a page with D = 0 allowed | mmu_bmc (`d_ok`) |
| MMU: A = 0 allowed | mmu_bmc (`d_ok`) |
| MMU: megapage physical address without VPN[0] | mmu_bmc (`d_ok`) |
| MMU: every entry matched as a megapage | mmu_bmc (`i_ok`) |
| MMU: level-0 entry address from VPN[1] | mmu_bmc (`inv_rd0`) |
| MMU: remembered fetch fault kept across a flush | mmu_bmc (`i_walk`) |
| MMU: remembered fetch fault reported for any page | mmu_bmc (`i_walk`) |
| MMU: remembered fetch fault of the wrong kind | mmu_bmc (`i_walk`) |
| MMU: d_done for a fetch walk | mmu_bmc (`d_walk`) |
| MMU: a fetch walk goes before a waiting data walk | mmu_bmc (`d_first`) |

Two of the Xjfnn mutants passed the alu tasks at first: an `nn.mac` held for a cycle (or
followed by a second one) and then read back retires at step 12, one past their depth. They
have their own task, `nn_alu_i0d0`, the alu check at depth 14. It runs on ABC: yices needed
39 minutes for the last step on the container, `abc bmc3` proves all 14 in about 2.5.

The two `nn_trap` mutants passed every other task, `regtrap` included: `regtrap` runs with
interrupts and traps but checks registers only, and the tasks that check `nn.acc`/`nn.rq`
results (alu) run without them. `nn_trap_i0d0`/`nn_trap_i1d1` are the alu check with
`TRAPS=1` at depth 14 (ABC; about 2.5 minutes for i0d0), so the accumulators are checked
against `sh_acc` with interrupts killing `nn.mac`s and taken on finished reads.

The JALR mutant was first *missed*: the harness assumed the pipeline's own jump target was
aligned, which threw away exactly the traces where the pipeline got it wrong. The assumption
is now stated on the spec's target. Assumptions that talk about the design's outputs instead
of its inputs are the classic way a formal check goes blind.

Six of the branch-prediction mutants were first *missed* too, for two reasons worth
remembering. The pc check follows the pipeline's own redirects (`mem_next` is where the
pipeline really went), so it can't tell a redirect to the wrong place from a right one; only
the spec comparison (`insn_next`) can. And a replay needs a stale table entry: a taken branch
has to retire and then be fetched again as something else, ~9 steps, and what the replay then
does wrong reaches WB a few steps after that, past depth 12. A mutant that can't be reached
inside the depth passes for the wrong reason, so check where a mutant's first failure could
possibly appear before picking its task.

One M mutant is left to simulation on purpose: with `IMEM_SYNC=1`, not re-reading the
instruction memory at `if_id_q.pc` while the M unit is busy. Formal can't see it, because the
harness takes every fetched word as a free input and never checks which address was asked
for. `make fwsim IMEM_SYNC=1` catches it at once (`muldiv`, `arith_m`, `muldiv_m` fail).

No bugs were found in the pipeline itself.
