# Several harts: coherent caches, atomics, shared timer

With `HARTS > 1` the core is one hart (`HART_ID`) of a small shared-memory multiprocessor. The
harts share memory through `rv32i_coh`, which keeps their caches coherent and gives atomics a bus
lock, and they share one timer, `rv32i_clint`, through which any hart can interrupt any other.
The SoC builds two harts with `HARTS=2` and boots xv6 on both (JFPU-CNN-SOC guide 42). With
`HARTS = 1` (the default) the new ports are ignored and the core is the one it was before:
`formal/equiv.sh` proves it, and `make sys-test` cycle counts are unchanged.

## The pieces

```
   hart 0 (rv32i_core)                 hart 1 (rv32i_core)
   I$  D$ (write-through)              I$  D$ (write-through)
     \  /     lk_req/gnt  snp            \  /     lk_req/gnt  snp
      m_*  --------+-------+--------      m_*  ------+--------+
                   v       ^                         v        ^
                +-------------------------------------------------+
                |  rv32i_coh: round-robin, read-order FIFO,        |
                |  bus lock, snoop broadcast of every write taken  |
                +-------------------------------------------------+
                                  | one m_* port
                                  v
                              memory (DDR2)

   Wishbone of both harts -> arbiter -> rv32i_clint (msip, mtimecmp per hart, one mtime) + IO
```

| block | what it does |
|---|---|
| `rv32i_csr` `HART_ID` | `mhartid` reads it |
| `rv32i_dcache` / `rv32i_icache` `SNOOP` | a snoop (`snp_v`, `snp_line`) drops the line if present. A snoop that hits the line being filled lets the fill finish but leaves the line invalid ("fill kill"), so a fill can't bring back data older than a write taken while it was in flight |
| `rv32i_dcache` `wt_idle` | no store waiting in the write buffer or the write stage: everything this hart has written has been taken by `rv32i_coh` |
| datapath `COH` | lock FSM for amo/sc, `fence` waits for `wt_idle`, `lr` waits for `wt_idle`, a snoop to the reserved word drops the reservation |
| `rv32i_coh` | one command a cycle to memory, round-robin among harts. Answers reads in order (FIFO of hart numbers). Tells every other hart about each write it takes, one cycle later. Holds the bus lock |
| `rv32i_clint` | `msip[h]` at `+4h`, `mtimecmp[h]` at `+0x4000 + 8h`, `mtime` at `+0xBFF8`. The core's own timer is left out (`TIMER_EN = 0`) and takes `irq_timer_i`, `irq_soft_i`, `mtime_i` (for `time`/`rdtime`) instead |

A multi-hart core needs `DCACHE_SETS > 0`, `DC_WB = 0` and `TIMER_EN = 0`; it stops with
`$fatal` otherwise.

## Coherence: write-through plus invalidate

Every store goes to memory (write-through), so memory always holds every write `rv32i_coh` has
taken, and caches only hold copies of memory. When `rv32i_coh` takes a write from one hart, the
others drop that line one cycle later. That makes `rv32i_coh` the single point where all writes
get their order, which is what coherence asks for: every hart sees the writes to one location in
the same order.

The one-cycle gap is safe because a hart only acts on a line it already had. A read that misses
goes through `rv32i_coh` too, and memory answers reads in the order `rv32i_coh` sends them, so
the fill carries every write taken before it. A write taken while the fill is in flight is
caught by the fill kill.

Write-through costs bus traffic, not cycles on the hart: a store goes into the write buffer and
the hart moves on. With MESI (write-back, ownership) a hart could write a line many times
without the bus, but the protocol is several times bigger, and two harts on one DDR2 port don't
need it. `DC_WB = 0` was within ~1% of write-back on the single-hart programs (docs/caches.md).

## Atomics: the bus lock

`lr`/`sc` and the AMOs need nothing else to happen to their word between the read (or the
reservation check) and the write. An amo or sc asks for the lock (`lk_req_o`) in EX and waits in
`X_LOOK` until:

- it has seen `lk_gnt_i` two cycles in a row: a write `rv32i_coh` took in the cycle it gave out
  the lock is snooped one cycle later, so the second cycle is the first one in which the
  reservation (or the line) is known up to date;
- `wt_idle` and no store in MEM: this hart's own earlier stores have all been taken (and so seen
  by the others).

While a hart holds the lock, `rv32i_coh` takes no other hart's write (reads still go). The hart
keeps the lock until its own store has been taken (`L_PEND`, `lk_wdone`), then lets go for at
least one cycle. Two details keep a spinning hart from starving the other:

- the lock FSM in the datapath goes back to `L_IDLE` after each atomic, even if the next
  instruction is another amo, so `lk_req` drops for a cycle and the other hart can win it;
- `rv32i_coh` doesn't grant the lock while another hart has a write waiting, so a hart
  releasing a spinlock with an ordinary store isn't blocked by the spinner's next amoswap.

The first version without either hung the spinlock test with hart 1 spinning forever.

A translated amo or sc (S or U mode, or M with MPRV) can miss in the data TLB after it has the
lock: `X_LOOK` goes on to `X_CHK`, which sends it to the walker, and the walker brings it back
to `X_LOOK` with the lock FSM in `L_HOLD`. It goes on at once from there (only `dr_ok` is
checked again; nothing of this hart's went down the pipe in between, and the lock was never let
go, so no other hart wrote). The walk's page-table reads run with the lock held: reads aren't
blocked by the lock, so this only delays the other hart's writes by one walk.

Before this was fixed (2026-12), `X_LOOK` in `L_HOLD` waited for `L_REQ`, which never came: the
hart sat in EX with the lock held forever, and the other hart then stalled on its next write.
xv6 on two harts froze before its shell as soon as an S-mode amo touched a page not in the
DTLB (its `devintr` swap on the timer flags). M-mode amos (smptest) are never translated, so the
SoC tests didn't see it, and a single hart (`HARTS = 1`) has no lock and was never affected.
`make sys-coh-test` (below) catches it.

`lr` takes no lock: it only waits for `wt_idle` (so its reservation is placed after this hart's
own earlier stores) and sets the reservation. Any write another hart makes to the word, seen as
a snoop, clears it, and the sc fails.

## Memory ordering

Each hart has one store in flight in its write buffer, so a later load can read the cache
before an earlier store to a different address reaches `rv32i_coh`: store-to-load reordering,
which RVWMO (and TSO) allow. Nothing else reorders: loads and stores issue in program order,
reads are answered in order, and writes are taken in order. A `fence` (any `fence`, `funct3`
000) waits in EX until `wt_idle`, which is stronger than needed for most fence kinds and cheap.
An amo or sc waits for `wt_idle` before it starts and holds the lock until its write is taken,
so it is ordered like `aq` and `rl` were both set: the extra bits need no work. `fence.i` cleans
the data cache (a no-op with write-through) and invalidates this hart's I-cache; the I-cache
snoop also drops lines another hart writes, so code one hart writes is seen by the other after
its own `fence.i`, as RISC-V requires. (smptest `code` even runs the rewritten routine with no
`fence.i`, which works here because of the snoop, but software must not count on it.) The I-cache
snoop is tested only in simulation; the formal check below covers the data caches.

## Checks

- `formal/coh.sby`: two snooping data caches (2 sets) behind `rv32i_coh` and a memory model,
  with any sequence of loads and stores from each hart to a small address space. The harness
  picks one word (any word) and tracks what memory holds there. `coh_c0`/`coh_c1`: whenever a
  hart's cache holds a valid line with that word, outside the snoop window, its copy equals
  memory, or this hart's own store not yet taken. `fill_c0`/`fill_c1`: a load that misses
  returns memory's value (or its own pending store). Also: the lock (no other hart's write taken
  while one holds it), the read answer goes to the hart that asked, and every taken write is
  snooped to the others and only them. `coh_prove` proves these at any depth (k-induction with
  invariants, about 1.5 min with z3); `coh_bmc` is BMC to depth 16 (yices, about 5 min);
  `coh_cover` reaches a snoop invalidate, a fill kill, both caches holding the line, and the lock
  held. `formal/mutate.py` has 9 `coh_*` mutants (no invalidate, no fill kill, kill checked a
  cycle late, fill kill missing in `S_RWAIT`, lr not draining, snooping its own writes, wrong
  line, no lock, read answer to the wrong hart); all are caught.
- `formal/lock.sby`: the datapath as one hart of several (MMU, A, debug) against a bounded
  environment (grant within 2 cycles, walker reads within 1, the locked store taken within 3),
  any program, data, interrupts and debug halts. `lock_bmc` (BMC to depth 64, ABC, about 20 s):
  the lock is never asked for or held 40 cycles in a row (the longest legal run found is 24-27,
  an amo walking under the lock), never by a halted hart, an amo leaves `X_LOOK` only after two
  cycles of grant, `L_HOLD` always has the grant, and the lock is kept until the locked store's
  write is taken. 4 `lock_*` mutants, including the walk bug above (caught by `lk_live` alone).
  `lock_cover` reaches a walk under the lock followed by the store, a trap with the lock held and
  a halt after a locked access.
- SoC `make smp-test` (fw/smptest.c on two harts in the full SoC model): mhartid, both harts
  running, message passing (data, then a release flag), 2 x 2,000 `amoadd.w`, 2 x 2,000 `lr`/`sc`
  increments, `lr`/`sc` on one hart against `amoadd.w` on the other (same word, varying gaps,
  both ways round: each amo must kill the reservation), 2 x 2,000 plain increments under an `amoswap` spinlock, byte stores from both harts
  into one line, an IPI each way through `msip`, a timer interrupt on each hart, code rewritten
  by one hart and run again by the other, and a 64 KiB checksum split in two:
  325,484 cycles on one hart, 194,298 on two (1.68x).
- SoC `make xv6-smp-test`: xv6 boots on both harts, runs the shell steps, and `^P` shows that
  each CPU ran processes.
- `make sys-coh-test`: everything `make sys-test` runs (riscv-tests p and v, `tests/sys/mmu.S`)
  on the core built as hart 0 of two (`HARTS=2 DC_WB=0 TIMER_EN=0`), alone on `tb_sys`, which
  grants the bus lock itself (a cycle after the request, or after a random delay with `+rand`).
  So the lock FSM sees every amo, sc and lr in M, S and U mode, with TLB misses and faults. No
  other hart writes, so it checks the lock's handshake, not coherence. With the old
  `L_HOLD`-after-walk rule, `rv32ua-v-lrsc` and `sys-mmu` (subtest 14, amos on fresh pages)
  hang; `tests/sys/mutate.py` keeps that as mutant `lk_rewait_after_walk`.
- `HARTS = 1`: `formal/equiv.sh origin/master` (default core, and caches + MMU + A + debug) and
  `make sys-test` (cycle counts identical).

## Limits

- Two harts were built and tested. `rv32i_coh` takes any `HARTS`, but more than two would share
  one memory port and one lock; MESI or a directory is the way past that.
- Not checked in Vivado. The Wishbone arbiter in front of the harts (SoC `wb_arb`) passes a
  token, so a hart's `wb_stall_i` comes from flops and the slave's registered ack, never from the
  other hart's request in the same cycle.
- `rv32i_coh` has no snoop filter: every write goes to every other hart.
- The lock isn't granted while another hart has a write waiting, so a hart storing every cycle
  (a long `memset`) holds off the other hart's atomics until its stores pause. That ends with the
  burst (nothing waits on the lock to be able to stop storing), so it is a delay, not a livelock.
- Formal covers the data caches and `rv32i_coh` with word accesses (its harness drives the
  caches directly, with no datapath, which is why it couldn't see the lock FSM bug above). The
  datapath's lock FSM has its own BMC check, `formal/lock.sby` (one hart against a bounded
  environment: the lock is never held 40 cycles in a row, never held while halted, kept from the
  check to the store's write, through walks, traps and interrupts; it fails on the old
  `L_HOLD`-after-walk rule). The `lr` reservation, byte stores and the I-cache snoop are checked
  in simulation only (smptest `lrsc`, `mix`, `bytes`, `code`; `make sys-coh-test` for the lock
  FSM in every privilege mode and through the MMU).
