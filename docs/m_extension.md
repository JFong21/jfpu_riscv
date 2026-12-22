# M extension: hardware multiply and divide

`rv32i_mdu` adds the RISC-V M extension: `mul`, `mulh`, `mulhsu`, `mulhu`, `div`, `divu`,
`rem` and `remu`. It is on by default (`M_EXT = 1` on `rv32i_core`); with `M_EXT = 0` the unit
is not built, those encodings are illegal instructions again, and `misa` drops the M bit.
Build firmware with `-march=rv32im_zicsr` to use it.

## Cost in cycles

| instruction | extra cycles in EX | total, issue to issue |
|---|---|---|
| `mul`, `mulh`, `mulhsu`, `mulhu` | 4 | 5 |
| `div`, `divu`, `rem`, `remu` | 35 | 36 |

Fixed, whatever the operands. A dependent instruction right behind gets the result
forwarded with no further stall. Compared with the libgcc routines an rv32i build calls
(`__mulsi3` is a shift-and-add loop, `__divsi3` a shift-and-subtract one, each tens to a
few hundred cycles), both are several times faster. `tests/asm/muldiv.S` checks the
numbers in the table against `mcycle`.

## Where it sits in the pipeline

```
          IF      ID      EX                         MEM     WB
                          +-----------------------+
  op_a, op_b (forwarded)->| rv32i_mdu             |
                          |  a_q, b_q latched     |--> mdu_result --> ex_result --> EX/MEM
                          |  at the start          |
                          +-----------------------+
                               busy (flops only)
                                  |
           <----- hold IF/ID/EX --+--> EX/MEM gets bubbles; MEM and WB keep moving
```

When an M instruction reaches EX the unit takes its operands, after the forwarding mux,
into its own registers (`a_q`, `b_q`). From then on it doesn't care what the forwarding mux
does: the producers in MEM and WB drain into the register file while it works, and the
mux moves on to stale values, which nothing reads any more.

`busy` = "EX holds a valid M instruction and the result isn't in yet" is built from two
flops (the ID/EX register's `Mdu`/`valid` bits and the unit's `done_q`), so it is early in
the cycle. While it is high:

- `rv32i_hazard_unit` holds the PC, IF/ID and ID/EX (`ex_busy`, the same way a bus wait
  holds them). With `IMEM_SYNC` the instruction memory re-reads the IF/ID address.
- EX commits nothing: no retire, no trap, no CSR write (`ex_go` is low).
- EX/MEM takes a bubble each cycle (`valid` and `RegWrite` low), so MEM and WB drain.

When the result is in, `busy` drops, `ex_result` takes the unit's result register, and the
instruction leaves EX like any ALU op. The next M instruction can start the cycle after.

A bus wait (`mem_stall`) still freezes everything, the unit included: it doesn't start
during one, and keeps its finished result through one. A bus wait can't land in the middle
of a computation: an older load or store in MEM waits before the unit starts, and once it
has started EX/MEM only carries bubbles.

## Interrupts

A computation that has started runs to the end. An interrupt that comes due meanwhile waits
(at most 35 cycles) and is then taken on the M instruction itself, so `mepc` points at it
and it runs again from scratch after `mret`. That keeps the trap decision where it always
was (EX, all flops) and costs a little interrupt latency. Nothing else can kill an M
instruction in EX: only EX redirects, and while the M instruction is there it is the one
in EX.

## Inside

Multiply, 4 cycles after the start:

1. `a_q`, `b_q` <- `op_a`, `op_b`. Each is sign- or zero-extended to 33 bits by the op
   (`mulh` signed x signed, `mulhsu` signed x unsigned, `mulhu` and `mul` unsigned), then
   split into a 16-bit unsigned low half and a 17-bit signed high half.
2. Four partial products, `ll` (16x16 unsigned), `lh`, `hl` (17x17 signed) and `hh`, each
   registered. Each fits one DSP48E1 (25x18), with the operand registers above as its A/B
   registers and this one as its M register.
3. `mid` <- `lh + hl` (35 bits); `ll` and `hh` move along.
4. `result` <- low or high word of `ll + (mid << 16) + (hh << 32)`: one 64-bit three-input
   add, which is the longest step.

Divide, 35 cycles: restoring division on the magnitudes.

1. `a_q`, `b_q` latched.
2. Setup: magnitudes (`div`/`rem` negate a negative operand), the quotient's sign
   (`a ^ b`) and the remainder's (`a`), divide-by-zero.
3. 32 steps, one quotient bit each: shift the remainder left with the next dividend bit,
   subtract the divisor (33 bits), keep the difference if it didn't go negative.
4. Fix-up: negate quotient or remainder per their signs, or the spec's divide-by-zero
   answer (quotient all ones, remainder = the dividend).

The spec's two special cases don't trap. Divide by zero is fixed up at the end. Signed
overflow (`INT_MIN / -1`) needs nothing: `|INT_MIN|` is `0x80000000` as an unsigned
magnitude, divided by 1 is `0x80000000`, and the signs cancel, so the quotient comes out
`INT_MIN` and the remainder 0, as the spec says.

## Timing

Nothing in the unit is on an existing path: its inputs are registered right after the
forwarding mux (the same depth the ALU's inputs already have), and its outputs are a flop
(`busy` from `done_q`) and a register (`result`) feeding the `ex_result` mux. The longest
new paths are inside it: the 64-bit three-input add in the last multiply step, and the
33-bit subtract plus mux in each divide step. Both are short of 10 ns on an Artix-7 by a
wide margin on paper. **Not yet confirmed in Vivado**: like the bus-wait change before it,
this needs the next board build's `timing.rpt` (see `scripts/ooc_sweep.sh`).

Expected size: 4 DSP48E1s for the multiplier, and roughly 250-350 LUTs and 250 flops for
the divider, the operand registers and the control. Also unconfirmed.

## Verification

- `tb/tb_rv32i_mdu.cpp`: the unit alone. Every op crossed with 21 corner operands, then
  40,000 random ones, against a C model written from the spec's table; exact latency;
  operands that change after the start (as the forwarding mux does); a bus wait before the
  start and after the result; back-to-back instructions. `make sim MODULE=rv32i_mdu`.
- `tests/asm/muldiv.S`: forwarding into and out of M instructions, back-to-back dependent
  ones, a load right ahead, a branch on the result, one killed in a branch shadow or
  written to x0, MMIO around it, an interrupt while divides run, the cycle counts, and a
  168-entry corner table. `tests/c/arith_m.c` and `tests/c/muldiv_m.c` are C built for
  rv32im.
- `M_EXT=0`: `tests/asm/mext.S` checks that `misa`'s M bit matches the core (all eight
  encodings run, or all eight trap as illegal with `mtval` = the word and `rd` untouched).
  `make test` ends with the firmware suite, minus the programs that need mul/div, on an
  `M_EXT=0` core.
- `dv/`: the ISS knows M; random programs use it everywhere an ALU op can go, as a RAW
  producer and consumer, in branch shadows, and around bus waits and interrupts. Coverage
  adds per-op operand and special-case bins and `pipe:mdu:*` events read off the RTL
  (forwarded operands at the start, a bus wait before/during/after, an interrupt waiting
  and then taken on it, back-to-back starts, result forwarding).
- `formal/`: the ISA checks run with `RV32I_MDU_ALTOPS`, which swaps the arithmetic for
  cheap stand-ins the harness computes the same way and shortens the divide to 2 steps. So
  the solver checks everything around the unit (stall, operand capture, forwarding, flushes,
  interrupts) for every instruction sequence up to the bound, and leaves the arithmetic to
  simulation, as riscv-formal does with its ALTOPS.
