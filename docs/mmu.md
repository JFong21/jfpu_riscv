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
does the same (it also kills a walk already started from the old root). Neither flushes the
instruction cache: it's tagged with physical addresses, so a new mapping can't make it return
the wrong bytes. Code written as data still needs `fence.i`, as before.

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
- `python3 tests/sys/mutate.py [jobs]` (after `make sys-test`) builds the model with each of 28
  hand-made RTL bugs (the list is in the script, each with the subtest that catches it) and
  checks that `mmu.S` fails with fixed and with random memory timing. The first 19 subtests
  caught 10 of them (the original testing); the review's mutants that got past them are what
  subtests 20-31 are for. Not in the list because no program can tell: the DTLB's mask during
  the late flush (a load reaches EX at least 3 cycles after the fence retires), the walker's
  kill at the start of a walk while a flush retires (the kill in the cycle after covers the
  same walks), and forgetting the fetch fault on a trap (software must `sfence.vma` after
  making a page valid anyway)
- `tb/tb_sys.cpp +rvtrace` prints every retirement (`R pc instr pN`) and trap
- the default core (`MMU=0`) still passes `make test`, the dv regressions and formal; the formal
  harness doesn't cover `MMU=1` (it runs the datapath without the MMU)

## Cost

From the open-source flow (Yosys `synth_xilinx` + JFPU-CNN-SOC's `study/timing/depth.py`, which
tracks Vivado post-synthesis within a few percent), `rv32i_core` with 256+256-set caches,
`IMEM_SYNC=DMEM_SYNC=1`. Not checked in Vivado.

| | LUT | FF | longest path (est.) |
|---|---|---|---|
| `MMU=0 A_EXT=0` | ~7.6k | ~3.8k | ~9.7 ns |
| `MMU=1 A_EXT=1` | ~9.2k | ~5.1k | ~12.5 ns (12.3-12.7 across runs) |

The default build is unchanged. The MMU build's first version was ~13.4 ns: the walker's bus
request, the TLB flush and the translated access's verdict all fed `hold`, which enables nearly
every pipeline register. Each now comes from a flop (`go_w`, `fl_q`, `vd_*`, `xl_d_q`, the
registered `CsrFl` decode). What's left is the D-cache miss and the walker grant reaching the
pipeline enables through a deeper chain of stall terms: a follow-up (about 80 MHz as it is).
