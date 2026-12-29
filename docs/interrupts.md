# Traps, interrupts and the timer

The core implements the machine-mode trap architecture of the RISC-V privileged spec, for
one hart with only M-mode, plus Zicsr and the Zicntr counters. With it, firmware can react to
events instead of polling for them: a timer tick, a byte arriving at a UART, a software
interrupt, and can catch its own mistakes (an illegal instruction, `ecall`, `ebreak`, a
misaligned load, store or jump).

RTL: `rtl/rv32i_csr.sv` (CSRs, trap entry/return, the interrupt request),
`rtl/rv32i_timer.sv` (mtime/mtimecmp/msip), the trap logic in the EX stage of
`rtl/rv32i_datapath.sv`, and the decode in `rtl/rv32i_control_unit.sv`.

## What traps

| cause | `mcause` | `mepc` | `mtval` |
|---|---|---|---|
| instruction address misaligned: `jal`, `jalr` or a **taken** branch to a target with bit 1 set | 0 | the jump's pc | the target |
| illegal instruction | 2 | its pc | the instruction word (its low 16 bits for a 16-bit-length encoding, bits 1:0 ≠ 11) |
| load address misaligned: `lh`/`lhu` at an odd address, `lw` at one that isn't a multiple of 4 | 4 | its pc | the address |
| store address misaligned: `sh`/`sw`, likewise | 6 | its pc | the address |
| `ebreak` | 3 | its pc | its pc |
| `ecall` | 11 | its pc | 0 |
| machine software interrupt (msip) | `0x8000_0003` | the instruction it interrupted | 0 |
| machine timer interrupt (mtime ≥ mtimecmp) | `0x8000_0007` | " | 0 |
| machine external interrupt (`irq_ext_i`) | `0x8000_000B` | " | 0 |

Illegal means anything that isn't an RV32I or Zicsr encoding this core runs: an unknown
opcode, a bad funct3 or funct7, a compressed or all-zero word, `fence.i`, `sret`/`dret`, a CSR
that doesn't exist, or a write to a read-only CSR (address bits 11:10 = 11). `wfi` is legal and
runs as a nop, which the spec allows. `fence` is a nop.

A misaligned access never reaches memory, the bus or the timer, and a misaligned jump writes
no link register: the instruction is killed in EX like any other exception. A branch to a
misaligned target that is *not* taken doesn't trap (the spec's rule), and `jalr` clears bit 0
of its target first, as always, so only bit 1 counts. Without the C extension the pc is always
a multiple of 4, so the target is misaligned exactly when the offset's bit 1 is set (or, for
`jalr`, bit 1 of `rs1 + imm`). There is no hardware support for misaligned accesses: a
handler that wants them emulates them with byte loads and stores. gcc never emits one
unless the code casts a misaligned pointer.

The hardware performance counters (`mhpmcounter3..31`, `mhpmevent3..31`) and
`mcountinhibit` don't exist, so touching them is an illegal instruction; the spec expects
them to read as zero, which matters only to a compliance suite.

Priority among interrupts is the spec's: external, then software, then timer. An interrupt
beats an exception on the same instruction (the exception comes back when `mret` re-runs it).

## Trap entry and `mret`

On a trap: `mepc` = the pc of the instruction that didn't run, `mcause`, `mtval` as above,
`mstatus.MPIE` = `MIE`, `MIE` = 0, and the pc goes to `mtvec`:

- `mtvec.MODE` = 0 (direct): everything goes to `BASE`
- `mtvec.MODE` = 1 (vectored): interrupts go to `BASE + 4 * cause`, exceptions to `BASE`

`mret`: pc = `mepc`, `MIE` = `MPIE`, `MPIE` = 1. There is only M-mode, so `MPP` always reads 11.

The handler steps `mepc` over an `ecall` or an illegal instruction itself (`mepc += 4`) if it
wants to carry on after it.

## CSRs

| CSR | address | notes |
|---|---|---|
| `mstatus` | 0x300 | MIE (bit 3), MPIE (bit 7); MPP reads 11 |
| `misa` | 0x301 | reads `0x4000_0100` (RV32I); writes ignored |
| `mie` | 0x304 | MSIE (3), MTIE (7), MEIE (11) |
| `mtvec` | 0x305 | BASE[31:2], MODE bit 0 |
| `mstatush` | 0x310 | reads 0 |
| `mscratch` | 0x340 | |
| `mepc` | 0x341 | bits 1:0 read 0 |
| `mcause` | 0x342 | bit 31 and a 4-bit code |
| `mtval` | 0x343 | |
| `mip` | 0x344 | MSIP, MTIP, MEIP: read-only, they follow their sources |
| `mcycle`, `mcycleh` | 0xB00, 0xB80 | every clock |
| `minstret`, `minstreth` | 0xB02, 0xB82 | every instruction that retires (a trapped one doesn't; the counter itself adds a cycle after `retire`, reads include the pending count, JFPU-CNN-SOC guide 68) |
| `cycle`, `time`, `instret` (+`h`) | 0xC00-0xC02, 0xC80-0xC82 | read-only views; `time` is the timer's mtime |
| `mvendorid`, `marchid`, `mimpid`, `mhartid`, `mconfigptr` | 0xF11-0xF15 | read 0 |

A write to a counter replaces that cycle's increment, so the value written is what the next
instruction reads. `medeleg`/`mideleg`, `mcounteren` and the HPM counters don't exist (M-mode
only), so touching them is an illegal instruction.

## The timer (`TIMER_EN`, on by default)

A CLINT for one hart, at `TIMER_BASE` (default `0x1F00_0000`, inside the IO window but never
on the Wishbone bus):

| offset | register |
|---|---|
| `+0x0000` | `msip`: bit 0 raises the software interrupt |
| `+0x4000` / `+0x4004` | `mtimecmp` low / high, resets to all ones |
| `+0xBFF8` / `+0xBFFC` | `mtime` low / high, read/write |

`mtime` counts once every `TIMER_DIV` clocks; a SoC that sets `TIMER_DIV = CLK_HZ / 1_000_000`
gets microseconds. The timer interrupt is pending while `mtime >= mtimecmp`; a handler clears
it by moving `mtimecmp` on. Set it with the usual three writes, so it is never below both the
old and the new value: high word to all ones, then the low word, then the high word.

## Bus wait states

The data bus (`rv32i_dbus`) is a Wishbone B4 pipelined master with one access in flight. A
slave that acks on the very next cycle costs nothing; the access has moved on to WB by then.
A slower slave can:

- raise `wb_stall_i` while it can't take the request: `stb` stays up, and
- ack later than the next cycle: the access waits in WB.

Either way the core freezes the **whole pipeline** (`mem_stall`) until the bus is done: no
stage moves, nothing is flushed, the register file isn't written, and EX commits nothing (no
trap, no interrupt, no CSR write, no `mret`, `minstret` doesn't count). The cycle the wait
ends, everything moves on as if it had never happened. `mcycle` and the timer keep counting.
While frozen the MEM stage keeps presenting its access: a RAM store just repeats (same
address, same data), a timer access waits for the last cycle (a write to `mtime` must land
once), and a bus request goes out only once the one before it is acked. The WB load's data is
captured once it arrives (`held_d`), since the RAM's read register and the bus move on.

Interrupts wait too: one that is due while frozen is taken on the instruction in EX the cycle
the freeze ends. So a device that acknowledges an interrupt still has to drop its line by
the edge that acks the access (see below).

There is no timeout. A slave that never acks hangs the core.

The cost is two flops in `rv32i_dbus` plus a 32-bit hold register, and one more input on
the pipeline enables: `mem_stall` comes straight off `wb_ack_i` and `wb_stall_i`, so the
slave should drive both from flops (a combinational `stall_i` from `stb` is fine too, since
`stb` comes from flops). Timing at 100 MHz is not confirmed yet.

## Wiring the external interrupt

`irq_ext_i` is level-sensitive and must come **straight from flops in `clk`'s domain**, and the
device should drop it **on the same edge** that takes the write or read that acknowledges it.
Code that acknowledges the device and turns interrupts on in the very next instruction
(`sw ack; csrsi mstatus, 8`, common in a polled section or a nested handler) gives the
line no slack: the store is taken at the end of MEM while the `csrsi` is in EX, so the
instruction after it is in EX one cycle later, and a line that fell a cycle late would still
be high there and cause a spurious interrupt. (An `mret` right behind the acknowledgement is
more forgiving: its target takes three cycles to reach EX.) The timer and msip follow the same rule
inside the core (the timer's pending bit is computed from what mtime and mtimecmp become on
the edge, not what they were).

For more than one device, OR their requests into `irq_ext_i` and let the handler ask each one;
there is no PLIC.

## How it fits the pipeline

Everything happens in EX. Once an instruction leaves EX nothing can stop it any more:
MEM and WB never flush, loads and stores fault in EX (misalignment is the only fault), and a
bus wait only delays them. So EX is where an instruction commits, and that is where a CSR instruction reads and writes its CSR and where a
trap is taken:

- the trapping instruction is killed in EX: its RegWrite, MemRead, MemWrite and valid are
  cleared on the way into EX/MEM, so nothing it did reaches memory or the register file;
- IF/ID and ID/EX are flushed and the pc is redirected, exactly like a taken branch;
- the older instructions in MEM and WB finish normally.

An interrupt is taken on the next valid instruction to reach EX (a bubble can't be
interrupted, since it has no pc to return to). The request (`mstatus.MIE` & `mie` & `mip`) is
built from flops only, so it is early in the cycle; the only late signal in the redirect is
still the branch decision, which it is OR'd with.

The misaligned checks are cheap: a load/store or `jalr` needs only the low two bits of
`rs1 + imm` (a two-bit add after the forwarding mux; for `jalr` written out as
`rs1[1] ^ imm[1] ^ (rs1[0] & imm[0])`, so synthesis can't take it from the target adder's carry
chain, guide 68), `jal` and branches bit 1 of the target, `pc[1] ^ imm[1]`, from flops. A misaligned *branch* only traps if taken, which is the latest signal in EX, so it is
kept out of the early trap redirect: a taken branch redirects anyway, and an early flag only
switches that redirect's target to the trap vector. The late part used to reach the trap's CSR
writes, `minstret` and the EX/MEM valid bit, and in Vivado that was the board builds' longest
path (JFPU-CNN-SOC guide 64). So now a branch whose target has bit 1 set (known from flops:
`pc[1] ^ imm[1]`) waits one cycle in EX (`lc_hold`), which registers whether it is taken, and
traps or retires the next cycle from that flop. No compiler emits such a branch, so the cycle is
only spent by tests like riscv-tests' `ma_fetch`. A CSR write that enables interrupts takes
effect for the very next instruction.

Cost, counted from the RTL: the CSR file is about 260 flops (128 of them are
`mcycle`/`minstret`), the timer about 160 (64-bit `mtime` and `mtimecmp`, the read register,
the divider), and the pipeline carries 39 more bits from ID to EX. Plus three 64-bit
incrementers and one 64-bit comparator. Build with `TIMER_EN=0` to drop the timer.

## Firmware

```c
#define csr_read(c)     ({ uint32_t v; __asm__ volatile("csrr %0, " #c : "=r"(v)); v; })
#define csr_write(c, v) __asm__ volatile("csrw " #c ", %0" :: "rK"(v))

__attribute__((interrupt("machine"), aligned(4)))   // gcc saves what it uses, ends with mret
static void handler(void) {
    uint32_t cause = csr_read(mcause);
    ...
}

csr_write(mtvec, (uint32_t)&handler);
csr_write(mie, 1u << 7);          // MTIE
__asm__ volatile("csrsi mstatus, 8");
```

Build with `-march=rv32i_zicsr`. JFPU-CNN-SOC's `fw/irq.h` and `fw/irqdemo.c` are a complete
example (timer tick, UART receive by interrupt).

## Verification

- `tests/asm/csr.S`, `trap.S`, `irq.S`, `misalign.S`: directed, in `make fwsim` and the cocotb `FirmwareTest`
- `dv/`: the ISS models every CSR and trap; random programs (`dv/tb/rvgen.py`) install a
  handler, use every CSR op, illegal words, `ecall`/`ebreak`/`mret`/`wfi`, the timer, and the
  testbench raises the external interrupt at random. The core's interrupts are replayed into
  the ISS at the same instruction. The testbench also keeps a cycle-accurate model of the
  timer (fed by the core's stores) and the cycle every instruction was in EX, so reads of
  `mcycle`, `time`, `mip` and the timer registers are predicted exactly, every interrupt
  taken must be the highest-priority one due in that cycle, and no instruction may run
  while one is due. The timer's `mtip`, `msip` and `mtime` are compared with the model
  every cycle. Every program also runs against a Wishbone slave with its own wait-state
  profile (none, light or heavy: random `stall_i`, acks up to 8 cycles late), and random
  programs make misaligned accesses and jumps on purpose
- `formal/`: `trap_*` checks the trap architecture against a spec shadow of the CSRs (see
  `formal/README.md`); `regtrap_*` re-runs the forwarding/hazard check with traps and
  interrupts in the instruction stream. `mem_stall` is a free input in every task (raised
  only while a load or store is in MEM or WB), so every check also holds under bus waits
