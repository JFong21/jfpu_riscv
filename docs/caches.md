# Instruction and data caches (ICACHE_SETS, DCACHE_SETS)

With `ICACHE_SETS > 0` and `DCACHE_SETS > 0`, `rv32i_core` runs code and data from a big,
slow memory behind a simple 128-bit port (`m_*`): the Nexys A7's 128 MB DDR2 in the SoC. The
instruction and data memories (block RAM, "TCM") stay as they were for everything outside
the cached region. With both at 0 (the default) nothing is built and the core is the old one,
cycle for cycle. Both or neither: with only one cache, the other side's accesses to the cached region
would land in the on-chip memory (it decodes only the low address bits), so code fetched from
what a loader stored to DDR2 would come from the TCM instead. The core stops elaboration with
an error for that.

```
            fetch pc ──► cached region? ──yes──► rv32i_icache (SETS x 16 B) ─┐
                              │no                                            │ line reads
                              └──────────────► instruction memory (TCM)      ├─► m_* port ──► DDR2
 load/store addr ─► IO window? ─yes─► Wishbone (never cached)                │   (one read
                     │no                                                     │    in flight)
                     ├─ cached region? ─yes─► rv32i_dcache (SETS x 16 B) ────┘
                     └─ else ──────────────► data memory (TCM), timer
```

## Parameters (rv32i_core)

| parameter | default | meaning |
|---|---|---|
| `ICACHE_SETS` | 0 | instruction cache lines (a power of two, 0 = no cache). 16 bytes each: 256 = 4 KB |
| `DCACHE_SETS` | 0 | data cache lines, same |
| `DC_WB` | 1 | data cache write policy: 1 write-back + write-allocate, 0 write-through + no-allocate |
| `CACHE_BASE`, `CACHE_MASK` | `0x8000_0000`, `0xF800_0000` | the cached region: `(addr & CACHE_MASK) == CACHE_BASE`. The IO window wins where they overlap; `CACHE_MASK = 0` caches every address outside it |
| `CACHE_ABITS` | 27 | address bits the memory has (2^27 = 128 MB): the tags hold only those, and two addresses the memory treats as the same byte are the same line |

The caches need the block-RAM memory timing (`IMEM_SYNC = DMEM_SYNC = 1`); the core stops
elaboration otherwise. `fence.i` (Zifencei) is legal only in a core with a cache.

## The memory port

A command/response pair, 16-byte lines (one DDR2 burst on the Nexys A7):

- `m_valid`/`m_ready`: one command per handshake. `m_we = 0` reads the line at `m_addr` (byte
  address >> 4); `m_we = 1` writes the bytes of `m_wdata` that `m_wbe` selects.
- `m_rvalid`/`m_rdata`: read data, in the order the reads went out. The core never has more
  than one read in flight, so it doesn't need to tag them.
- The data cache goes first: its miss holds the whole pipeline, an instruction miss only
  starves fetch. A write may go out while the instruction cache's read is in flight.

## Instruction cache (rv32i_icache)

Direct mapped. The lookup has the same timing as the instruction block RAM: the fetch address
goes in every cycle, and on the edge IF/ID takes the pc the cache registers the instruction,
the line's tag and its valid bit. **Hit is computed in ID from those flops** and only reaches
flops, so nothing that steers the PC waits on the tag compare:

1. ID sees a miss (`if_miss`): the instruction goes into EX as a bubble and ID asks for the line.
2. `refetch_q` (a flop) steers the next PC back to the missed pc the way a predicted branch
   does (it goes in on the prediction input of the PC mux, so no new path to `pc_en`).
3. The fetch keeps retrying (miss, refetch) until the line is in. A redirect from EX is
   older and wins: it drops the refetch.

A fill reads one line (4 words), writes it in four cycles and marks it valid on the last one.
The set's old line is marked invalid when the fill starts, before its first word is
overwritten. Then one "cool" cycle ignores requests, because the lookup in ID then still
comes from before the line was valid.

## Data cache (rv32i_dcache)

Direct mapped, answers in WB like everything else on the data side:

- **Tag lookup in MEM** from LUTRAM tags (combinational), registered into WB as `hit_q`. The
  data RAM is read on the same edge as the block-RAM data memory would be.
- **A hit costs nothing.** A store hit writes its bytes in WB; a load right behind it to the
  same word gets the bytes through a bypass.
- **A miss holds the pipeline from WB** (`wait_o` from flops) until the line is in: write the
  dirty victim back (write-back only), read the line, write it in four cycles, one more cycle
  so the access now in MEM looks its tag up again.
- **Write-back** (`DC_WB = 1`): a store miss allocates and merges its bytes into the line as
  it comes in; a store hit only marks the line dirty.
- **Write-through** (`DC_WB = 0`): every store also goes to memory through a one-entry
  write buffer (a store waits only while it is full); a store miss doesn't allocate; a load
  miss waits for the buffer to drain first, so it sees every older store.

## fence.i, loaders and the debugger

Stores never touch the instruction cache, so code written as data (a boot loader, GDB's
software breakpoints) needs `fence.i`. It decodes as a jump to pc+4 (so it never goes into
the branch predictor) and, when it reaches MEM, `rv32i_core`'s sync sequencer holds the
pipeline while it:

1. cleans the data cache: walks every set and writes each dirty line back (one set a cycle,
   about five more cycles per dirty line), so the line is in memory;
2. invalidates the instruction cache (all valid bits are flops, cleared at once, between fills).

A debugger resuming the hart goes through the same two steps, since it may have written code
while the hart was halted (its memory accesses use the data bus, so they go through the data
cache like the program's).

## Performance counters

`cache_ev[4:0]` pulses once per event: `{dc write-back, dc miss, dc access, ic miss, ic access}`.
The SoC counts them in GPIO (`0x40..0x50`, any write there clears all five).

## Verification

- **dv** (`make -C dv cache-regress`): every directed test and 20 random programs per
  configuration, against the ISS, in four cache shapes (8x4 lines write-back, 8x4
  write-through, 64x32 write-back, 4x2 write-through), with a memory model that aliases its
  4 KB (1024 words) like the ISS so tiny caches thrash, and three latency profiles (none,
  light, heavy random `m_ready` delay and read latency). Random programs also write code over
  themselves, `fence.i`, and run the new code (`rvgen.py smc`). A few checks in the `csr`,
  `irq` and `muldiv` programs are on exact cycle counts, which a miss between two
  instructions changes: they are `CYCLE_CHECK`s (tests/env/test.h), which skip themselves when
  the testbench puts a non-zero word at `SLOW_FLAG` (0xFF4), as it does in cached configs.
  Every other check in those programs still runs and must pass (irq.S's timer-during-work
  subtest also re-arms every 500 ticks instead of 20 there, or a trip through its handler
  would outlast the re-arm and the loop would never move). The random interrupt rate is
  a tenth of the uncached one: at ~50 cycles an instruction the handler would otherwise
  outlast the gap between interrupts and the program would never get past it.
- **DebugTest with caches**: the debugger's memory accesses go through the data cache, so its
  system-bus reads are compared with the ISS's memory (the RAM behind a write-back cache is
  stale). Before its single steps it sometimes rewrites the instruction at dpc (an ALU op
  becomes `xori rd, rd, 1`, in the ISS's memory too) and puts the old one back after them, so
  the resume's clean + invalidate is checked: the core must run what the debugger wrote.
- **formal** (`ic_*` tasks, `ICACHE=1`): the solver decides when the instruction in ID
  missed, as often as it likes; the ALU, control, memory, register, pc, bus-wait and trap
  checks must all still hold. Four refetch mutants (`ic_*` in `formal/mutate.py`) are each
  caught by `ic_pc_i1d1`.
- Bugs the random tests found while this was built: a lookup of the old line of the set being
  filled could hit on half-written data (an interrupt sent the fetch there); a `fence.i` right
  behind a load miss deadlocked (the data cache waited in its done state for the pipeline to
  move, the pipeline waited for the clean).

## Not covered

- Only one read in flight and no critical-word-first: a miss costs the whole line's latency.
- No coherence with other masters writing the cached region (the SoC's accelerator reads its
  weights from another part of DDR2 through its own port; keep CPU data and accelerator data
  apart, or clean with `fence.i`).
- Timing on the FPGA (Vivado) has not been run with caches.
