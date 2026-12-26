# Supervisor mode, virtual memory (Sv32) and atomics

With `MMU=1` the core has the three privilege levels a Unix-like kernel needs (machine,
supervisor, user), traps and interrupts that M-mode can hand down to S-mode, and Sv32 paging
with TLBs and a hardware page-table walker. `A_EXT=1` adds the A extension (`lr.w`, `sc.w` and
the nine `amo*.w`). Both default to 0, and the core is then the one it was before. The SoC
boots xv6, a small Unix, on this (JFPU-CNN-SOC `os/xv6`, guide 41).

Spec: The RISC-V Instruction Set Manual, Volume II: Privileged Architecture (20211203), chapters
3 (machine), 4 (supervisor, Sv32) and Volume I chapter 8 (A).

## What's there

| | |
|---|---|
| modes | M, S, U. `mstatus.MPP`/`SPP`, `mret`, `sret`. `ecall` raises 8, 9 or 11 by mode |
| delegation | `medeleg` (writable bits `0xB3FF`: everything but ecall from M and the reserved causes), `mideleg` (`0x222`: SSI, STI, SEI) |
| S CSRs | `sstatus`, `sie`, `sip`, `stvec`, `sscratch`, `sepc`, `scause`, `stval`, `scounteren`, `satp` |
| mstatus | SIE, SPIE, SPP, MPRV, SUM, MXR, TVM, TW, TSR (plus the M bits that were there) |
| counters | `mcounteren`/`scounteren` gate `cycle`/`time`/`instret` reads below M |
| satp | MODE (bit 31) and a 22-bit PPN. No ASID bits: `sfence.vma` empties both TLBs whatever its operands say (flushing more is allowed) |
| PMP | `pmpcfg0-3`, `pmpaddr0-15` exist so kernels can write them, read 0, and check nothing (no entries) |
| `misa` | gains S and U, and A with `A_EXT` |
| Sv32 | 4 KiB pages and 4 MiB megapages; R/W/X/U/A/D/V; SUM, MXR, MPRV; misaligned megapage is a page fault |
| A/D bits | **Svade**: an access with A=0, or a store with D=0, is a page fault. The hardware never writes a PTE; the kernel sets A and D (xv6's `mappages` does) |
| TLBs | ITLB and DTLB, 8 entries each (`ITLB_ENTRIES`, `DTLB_ENTRIES`), fully associative, round-robin replacement, megapages in one entry |
| walker | one, shared by both TLBs. It reads PTEs with ordinary word loads through the data cache |
| atomics | `lr.w`/`sc.w` with one reservation (word PA), the 9 AMOs. `aq`/`rl` need nothing on a single in-order hart. An atomic to the IO window is an access fault (5 for `lr`, 7 for the rest) |
| debug | `dcsr.prv` holds the mode the hart halted in; a debugger may change it before resuming |

Not there: Sstc (S-mode timer compare; M forwards the timer as xv6-riscv's older `timervec`
did), hardware A/D updates (Svadu), ASIDs, PMP entries, misaligned AMOs (they trap), a PLIC.

## How it fits the pipeline

The pipeline stays the 5-stage one in `pipeline_5stage_spec.md`, and EX stays the commit point:
a trap is taken in EX, MEM and WB never fault. Everything new hangs off that rule.

**Fetch.** The ITLB is looked up in IF on the pc (combinationally, all entries compared), and
the result is registered into IF/ID with the instruction: hit, page fault, walk fault, the
physical page. The instruction cache is indexed with the virtual address (its 256 sets x 16 B
span exactly a 4 KiB page, so index bits are untranslated) and tagged with the physical one
(`ptag`), so ID decides a hit from flops as before. In ID:

- a TLB miss acts like a cache miss: the instruction is dropped and refetched, and the walker
  gets the request. When the walk fills the ITLB, the refetch hits
- a fetch page fault (or an access fault: a PA outside the cached region, or past 4 GB in a
  PTE) turns the instruction into a trap carried to EX like an illegal instruction: cause 12
  or 1, `tval` = pc. Its bits are replaced by a nop so nothing else decodes
- the walker remembers a failed I-side walk (`ifault`), so the refetch faults instead of
  walking again forever. A trap or a flush forgets it

Fetch from M-mode, or with `satp.MODE` = 0, is untranslated as before.

**Loads and stores.** An untranslated load or store goes the old way (address in EX, access in
MEM). A translated one, and every atomic, takes a small state machine in EX (`xs` in
`rv32i_datapath`) while EX holds the pipeline:

```
X_ADDR  register the virtual address (waits for a load-use operand)
X_LOOK  look it up in the DTLB, register hit / fault / PA / is-it-IO / does-the-reservation-match
X_CHK   decide from those flops: misaligned, page fault or access fault -> trap now (EX);
        a miss -> X_WALK; an AMO or a storing sc -> X_MOP; anything else retires
X_WALK  the walker fills the DTLB (back to X_LOOK) or reports a fault (X_CHK traps)
X_MOP   AMO/sc: a micro-op goes down the pipe (valid = 0, so it isn't an instruction):
        the AMO's read into rd, or sc's rd = 0
X_AMEM  X_AWB  wait for the read data (the AMO's old value)
X_FIN   the instruction itself commits: the store (AMO: op(old, rs2))
```

Every decision is made from registers, so no TLB compare sits on the bus path. A plain
translated load or store stays 3 cycles in EX on a TLB hit (2 more than untranslated). Once an AMO has started its read
(`amo_lock`, from X_MOP on), interrupts and debug halts wait: the instruction finishes.

**The walker** (`rv32i_mmu`) reads a PTE as a word load on the data bus's "alt" port, the one
the debugger uses for system bus access (the walker has priority). It runs only in cycles MEM
leaves free, and because the read goes through the data cache, it sees PTEs the kernel has
just stored. Two levels: a leaf at level 1 is a megapage (its PPN[0] must be 0), a pointer at
level 0 is a fault. Permissions are not decided by the walker but at lookup time, from the
entry's bits and the current mode, SUM and MXR, so changing those needs no flush.

**Flushes.** `sfence.vma` decodes as a jump to pc+4: it retires in EX, empties both TLBs, and
the redirect throws away anything fetched behind it with the old mappings. A `satp` write
does the same (it also kills a walk already started from the old root). So does a debugger's
`satp` write while the hart is halted (`DEBUG=1`), so the hart resumes on the new page table
(`make sys-dbg-test`).
Neither flushes the instruction cache: it's tagged with physical addresses, so a new mapping
can't make it return the wrong bytes. Code written as data still needs `fence.i`, as before.
The TLBs empty a cycle after the flush retires (`fl_q`), and lookups miss in that cycle; a walk
running when it lands is marked killed and fills nothing.

**Reservations.** `lr.w` sets `res_v` and the word's physical address. `sc.w` succeeds when it
matches (and clears it either way). Any trap, `mret` or `sret` clears it, which the spec allows
and which makes a context switch safe without the kernel doing anything.

## Trap and interrupt rules (as implemented)

- a trap from S or U with its cause bit in `medeleg` (exceptions) goes to S: `sepc`, `scause`,
  `stval`, `SPP`, `SPIE`, `SIE` = 0, pc = `stvec`. Traps in M never go down
- interrupts: M-level ones (not in `mideleg`) are taken when the hart is below M, or in M with
  `MIE`. Delegated ones are taken in U always and in S with `SIE`, never in M. Priority MEI, MSI,
  MTI, SEI, SSI, STI. M writes `mip.SSIP/STIP/SEIP`, S writes `sip.SSIP`
- S-mode: M CSRs, `mret`, and the M counters without `mcounteren` are illegal; `satp` and
  `sfence.vma` with TVM, `sret` with TSR, `wfi` with TW are illegal. U: also `sret`, S CSRs
- `wfi` is a nop (allowed by the spec) where it's legal

## Tests

- `make sys-test` (needs `make sys-sim`, a Verilator model with `MMU=1 A_EXT=1` and caches,
  `tb/tb_sys.cpp`): riscv-tests pinned at d11abcf, the `p` env for rv32ui/um/ua/mi/si and the
  `v` env (the test in U mode under Sv32, with demand paging that sets A/D) for rv32ui/um/ua,
  140 tests, then `tests/sys/mmu.S`. `SYS_ARGS=+rand` gives the memory model random latency
  and ready. Skipped: `rv32ui-ma_data` (needs hardware misaligned access), `rv32mi-breakpoint`
  (triggers belong to the debugger), `rv32mi-pmpaddr` (no PMP entries)
- `tests/sys/mmu.S`: 31 subtests for what riscv-tests leaves out: megapages and a misaligned
  one, SUM, MXR, MPRV, A=0 and D=0 faults (and the PTE untouched), invalid PTEs, U/S page
  rules for loads and fetches, a fetch from a PA outside cached memory, `sfence.vma` (a load,
  and the instruction right behind the fence fetched from a remapped page), a `satp`
  switch seen by the very next load, LR/SC (a trap kills the reservation), AMO faults, atomics
  to IO, a delegated page fault, delegated software and timer interrupts in S and U (and not in
  M), the S/U privilege rules; and, added by the AI review: `medeleg` ignored in M (20), the
  walker sharing the data bus with MEM (21: an ITLB miss on every page boundary right behind
  loads and stores that take data walks of their own, 13 code and 24 data pages), a `satp`
  write while the walker reads under the old root (22: the walk for the instruction behind
  it; 24: one started on a mispredicted path before it), an interrupt pending as an AMO starts
  (23), the remembered fetch fault limited to its page (25), MPP = U after `mret` and MPRV
  cleared by `sret` (26), MPRV seen by the very next load (27), `sc` after `sc` (28), a pointer
  PTE at level 0 and a leaf past 4 GiB (29), no S fetch from a U page even with SUM (30), and
  `cycle`/`time`/`instret` from U against `mcounteren`/`scounteren` (31)
- `make sys-dbg-test`: the same model with `DEBUG=1`, and `tb_sys`'s own JTAG debugger (a
  store to `DBGREQ` asks it to halt the hart, write `satp` with an abstract command and resume).
  `tests/sys/debug/dbgsatp.S` fills both TLBs under one page table, has the debugger switch to
  another that maps the same pages elsewhere, and checks the next load and call see the new
  pages with no `sfence.vma`. With the debugger's flush taken out of the RTL it fails
- `python3 tests/sys/mutate.py [jobs]` (after `make sys-test`) builds the model with each of 29
  hand-made RTL bugs (one, `lk_rewait_after_walk`, built as one of two harts, docs/smp.md) (the list is in the script, each with the subtest that catches it) and
  checks that `mmu.S` fails with fixed and with random memory timing. The first 19 subtests
  caught 10 of them (the original testing); the review's mutants that got past them are what
  subtests 20-31 are for. Not in the list because no program can tell: the DTLB's mask during
  the late flush (a load reaches EX at least 3 cycles after the fence retires; the formal
  proof covers it), the walker's kill at the start of a walk while a flush retires (removed
  since: the kill in the cycle after covers the same walks), and forgetting the fetch fault on a trap (software must `sfence.vma` after
  making a page valid anyway)
- `tb/tb_sys.cpp +rvtrace` prints every retirement (`R pc instr pN`) and trap. Every cycle it
  also checks that the flop forms of two EX decisions made for timing (`xm_q`/`xmem`, `xb_q`/
  `xm_busy`, see Cost) agree with the direct forms (`xmem_ref`, `xm_busy_ref`)
- formal (`formal/mmu.sby`, `formal/README.md`): `rv32i_mmu` against the spec's Sv32 walk of
  one free page through a free page table, proved at any depth (k-induction): TLB hits give the
  spec's physical page and permission verdict (privilege level, SUM, MXR, A, D), data walks
  report the spec's fault, a remembered fetch fault is a real one, and after a flush nothing
  from the old table answers, including a walk that was running when it came. 21 hand-made
  RTL bugs in `formal/mutate.py` (`mmu_*`) are each caught. It covers the MMU block; how the
  datapath uses it is what `mmu.S` and riscv-tests check
- the default core (`MMU=0`) still passes `make test`, the dv regressions and formal; the ISA
  formal harness (`isa.sby`) runs the datapath without the MMU

## Cost

From the open-source flow (Yosys `synth_xilinx` + JFPU-CNN-SOC's `study/timing/depth.py`, which
tracks Vivado post-synthesis within a few percent; `study/timing/core/run_core_os.sh` there),
`rv32i_core` with 256+256-set caches, `IMEM_SYNC=DMEM_SYNC=1`. **Estimates: not checked in
Vivado.** The same logic moves by about 0.5 ns between synthesis runs (ABC), so each figure is
the spread of a few runs.

| | LUT | FF | longest path (est.) | nextpnr-xilinx (2 seeds, pessimistic) |
|---|---|---|---|---|
| `MMU=0 A_EXT=0` | ~7.5k | ~4.2k | 9.7-10.3 ns | 54-55 MHz |
| `MMU=1 A_EXT=1`, as first merged | ~8.9k | ~5.5k | 12.3-12.7 ns | 50-51 MHz |
| `MMU=1 A_EXT=1`, now | ~9.4k | ~5.5k | 9.9-10.1 ns | 56 MHz |

(LUT and FF counts include the timing wrapper's flops. nextpnr-xilinx reads 30-45% slow against
Vivado and moves about 10% between seeds; it only says the MMU build no longer lags the default.)

The MMU build's worst path is now the
same one the default core has: an operand forwarded into EX, the jump target adder, the
misaligned-target trap, and the commit enables. Five changes got it there, none costing a
cycle (`make sys-test`, riscv-tests and `tests/sys/mmu.S` with the MMU on, finish in the same
number of cycles as before, and `tb_sys` checks the two new flops against the logic they replace
every cycle; xv6 still reaches its shell prompt at about cycle 45.4 million, a figure that moves by
a few hundred cycles from run to run with the host's terminal timing), and none changing the default core, which `formal/equiv.sh` proves
logically identical to the one before them (also with caches and debug, and with `A_EXT=1` alone,
where the new EX flops are in use):

1. The page-table walker's data bus slot (`go_w`) selected the address that the data bus then
   decoded into timer / IO / cached, so the grant flop sat in front of a 16-bit compare on the
   way to the bus stall, and from there to nearly every pipeline enable. The walker's slave
   is now decoded a cycle ahead into a flop (`w_dec_q`, `rv32i_core`), and `rv32i_dbus` takes
   the decoded slave (`alt_dec`) instead of an address. 14.5 -> 13.2 ns before scaling.
2. `xmem` (this load or store takes EX's multi-cycle path) was worked out in EX from the
   instruction's bits and the translation mode; it is now a flop loaded with ID/EX (`xm_q`).
3. EX's busy signal for that path came from its state and verdict flops through two levels of
   logic; it is now a flop of its own (`xb_q`), set with each state change. 13.2 -> 12.4.
4. The walker took `flush` (the retiring sfence/satp write, late) into its kill flag when a walk
   started. That was redundant: the flush lands a cycle later (`fl_q`) and kills any walk
   then running. Only `fl_q` is used now.
5. The trap vector added the vectored interrupt offset after the S-or-M choice, which waits for
   the exception cause (`medeleg`). Both bases get their offset first now, and the choice is
   the last mux. 12.4 -> 11.7 (all before scaling).
