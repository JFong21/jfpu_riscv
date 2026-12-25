# Neural-network instructions (Xjfnn, `NN_EXT`)

Three custom instructions for int8 neural networks, in the RISC-V custom-0 opcode space
(`0001011`), carried out by `rv32i_nnu` in EX. They do the inner loop of a quantized
convolution or fully connected layer: four int8 x int8 products added into a 32-bit
accumulator per instruction, and the int32 -> int8 requantize step at the end of each output.

On the JFPU-CNN-SOC MNIST network (`fw/swnn.c` there) the same C code runs **18x faster**
with the instructions than with the plain rv32im code it falls back to, and 29x faster than
the existing software CNN (`swbase_m`). The hardware accelerator is still 2.7x faster.

| | cycles per image | |
|---|---:|---|
| `swbase_m` (the existing rv32im software CNN) | 4,938,119 | |
| `swnn_soft` (`swnn.c` with the instructions emulated in C) | 3,110,275 | same packing and loop order |
| `swnn_rqsoft` (nn.mac in hardware, requantize in C) | 793,873 | |
| `swnn` (all three instructions) | 169,257 | mean of 100 images, all match the accelerator |
| `infer` (the systolic-array accelerator) | ~62,000 | including the copies and software pools |

## The instructions

All three are R-type with opcode `0001011`. `funct7` is `00000aa`: `aa` picks one of four
accumulators, which live inside the unit, not in the register file.

| instruction | funct3 | does | must be |
|---|---|---|---|
| `nn.mac aa, rs1, rs2` | 000 | `acc[aa] += Σ int8(rs1.byte[i]) * int8(rs2.byte[i])`, i = 0..3 | rd = x0 |
| `nn.acc rd, aa, rs1` | 001 | `rd = acc[aa]; acc[aa] = rs1` | rs2 = x0 |
| `nn.rq rd, aa, rs1, rs2` | 010 | `rd = requant(acc[aa], rs1); acc[aa] = rs2` | |

Every other custom-0 encoding is an illegal instruction, and so is all of custom-0 with
`NN_EXT = 0`. `misa` sets bit 23 (X, non-standard extensions present) with `NN_EXT = 1`, so it
reads `0x4080_1100`.

`requant(acc, cfg)` is the accelerator's requantizer (JFPU-CNN-SOC `rtl/accel/requant.sv`,
`ml/intmodel.py`): `cfg = m[15:0] | s[20:16] << 16 | relu[24] << 24`, `p = acc * m` (m
unsigned, 48-bit product), rounded right shift by s (`(p + 2^(s-1)) >>> s`, no rounding for
s = 0), clamped to [-128, 127] or, with relu, [0, 127], and returned sign-extended. The bits
of cfg outside those fields are ignored.

The "set" half of `nn.acc` and `nn.rq` is what makes a layer loop cheap: `nn.rq` returns one
output and loads the next output's bias into the same accumulator, so there is no separate
clear or bias step. `nn.acc rd, aa, x0` reads and clears.

In assembly (GNU as knows nothing about them, `.insn` builds them):

```
.insn r 0x0b, 0, 2, x0, a0, a1     # nn.mac 2, a0, a1
.insn r 0x0b, 1, 0, a2, a3, x0     # nn.acc a2, 0, a3
.insn r 0x0b, 2, 1, a4, a5, a6     # nn.rq  a4, 1, a5, a6
```

JFPU-CNN-SOC `fw/nn.h` wraps them as C macros (`NN_MAC`, `NN_ACC`, `NN_RQ`, `NN_CFG`), with a
C fallback (`-DNN_SOFT`) for checking.

## Why the accumulators are inside the unit

A multiply-accumulate with the accumulator in the register file would read three registers
(rs1, rs2 and rd), and this core has two read ports and a forwarding path for two operands.
A third port and forwarding path is a lot of LUTs and wiring on the core's longest paths.
Keeping four accumulators in the unit means an `nn.mac` reads two registers and writes none,
like a store, so the pipeline does not change at all. Four is enough to keep the multiply
pipeline busy (one output each) and to compute a 2x2 block of outputs that a max pool then
reduces, which is what `swnn.c`'s conv1 does.

The cost is that the accumulators are state the ISA doesn't know about. An interrupt
handler that uses the instructions has to save them (`nn.acc t0, k, x0` reads one and clears
it) and put them back (`nn.acc x0, k, t0`). Nothing in the SoC firmware uses them from an
interrupt, and FreeRTOS tasks don't use them, so no context switch saves them today.

## The pipeline

`nn.mac` is fire-and-forget: it retires from EX in one cycle like an ALU instruction, so one
can issue every cycle. Its operands are latched in EX; the four 8x8 products are taken the
next cycle (four small multipliers, DSP48s on the FPGA), and the sum of the four is added to
the accumulator the cycle after that. Only an `nn.mac` that retires counts (a trap, an
interrupt or a flush that kills it in EX means it never happened): its write is two cycles
behind the retire.

`nn.acc` and `nn.rq` return a value, so they wait in EX the way an M instruction does
(`ex_busy = mdu_busy | nnu_busy` holds IF, ID and EX, MEM and WB drain). They wait for the
`nn.mac`s still in the pipeline to land, then `nn.acc` takes 1 cycle and `nn.rq` 4 (32x16
multiply; shift by s-1; round, clamp). The two halves of the rounding shift are in different
cycles because one stage doing the 49-bit add and the barrel shift together was the core's
longest path. Their operands are taken in their first cycle in EX that isn't held by a bus
wait or a load, while the forwarding paths still have them (the first version took them after
the wait, from a forwarding mux whose producer had already left; random DV found it).

The accumulator write of `nn.acc`/`nn.rq` happens when it retires. An interrupt taken on one
of them after its result is ready changes nothing; it runs again after `mret`.

Cycle costs, measured by `tests/asm/nn.S` with `mcycle`:

| | cycles |
|---|---|
| 16 `nn.mac` back to back | 16 (+1 for the read of mcycle) |
| `nn.mac` then `nn.acc` of the same accumulator | 6 |
| `nn.rq` alone | 6 |

## Cost

Open-source estimate (Yosys `synth_xilinx` + JFPU-CNN-SOC `study/timing`, not Vivado), core
with `IMEM_SYNC = DMEM_SYNC = 1`, against master before it:

| | master | `NN_EXT = 1` |
|---|---:|---:|
| DSP48 | 4 | 10 (4 for the products, 2 for the requantize multiply) |
| LUTs (Yosys, ~20% high) | 3,877 | 4,614 |
| flip-flops | 2,360 | 2,685 |
| worst post-synthesis path (estimate) | 9.94 ns | 9.92 ns |
| nextpnr-xilinx, 3 seeds (median, ±10% noise) | 63.8 MHz | 71.1 MHz |

Two paths had to be fixed to get there: the requantizer's add-and-shift in one cycle
(10.98 ns, split as above) and the unit's result as a fifth input of EX's result mux in front
of the late ALU result (10.25 ns; the ALU result now has the last 2:1 mux to itself).

## Verification

- `tb/tb_rv32i_nnu.cpp`: the unit alone against a C model, 200k random operations with
  holds, kills and back-to-back traffic, and the latency of every read.
- `tests/asm/nn.S`: every instruction, signed corners, requantize rounding/saturation/relu,
  forwarding into and out of the unit, the cycle costs above, the illegal
  encodings, and (with `NN_EXT=0`, in `make test`) that all of custom-0 traps.
- `dv/`: the ISS (`iss.py`) models the instructions and the accumulators; `rvgen` writes them
  into random programs and into the RAW hazard walk (the unit as producer and consumer);
  `fcov` has bins for the operations, dot-product and requantize corners and 14 pipeline
  events (`pipe:nn:*`), among them interrupts killing an `nn.mac` and taken on a waiting read.
- formal (`formal/isa.sby`): built with `RV32I_NNU_ALTOPS` (nn.mac adds `rs1 ^ rs2`, nn.rq
  returns `acc ^ cfg`, same timing), the harness keeps its own copy of the four
  accumulators from retired instructions and checks every `nn.acc`/`nn.rq` result against
  it; `nn_live` bounds the wait. `nn_trap_*` runs that check with interrupts and traps.
  `formal/mutate.py` has 8 Xjfnn mutants.
