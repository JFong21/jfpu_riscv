# F extension: single-precision floating point (`F_EXT`)

`rv32i_fpu` and 32 floating-point registers add the RISC-V F extension (version 2.2): every
F instruction (`flw`, `fsw`, `fadd.s`, `fsub.s`, `fmul.s`, `fdiv.s`, `fsqrt.s`, the four fused
multiply-adds, `fsgnj*`, `fmin`/`fmax`, the compares, `fclass`, `fcvt` to and from 32-bit
integers, `fmv`), the `fflags`/`frm`/`fcsr` CSRs and `mstatus.FS`. It is off by default
(`F_EXT = 0` on `rv32i_core`): the core is then the one it was before, gate for gate
(`formal/equiv.sh`), and F encodings stay illegal. With `F_EXT = 1`, `misa` gains the F bit
(`0x40801120` with M and Xjfnn). Build firmware with `-march=rv32imf_zicsr -mabi=ilp32f`;
`sw/crt0.S` turns `mstatus.FS` on when it is built that way.

What IEEE 754 and the F chapter ask for, all of it in hardware: the five rounding modes
(static in the instruction or dynamic from `frm`; the reserved ones trap), the five flags,
subnormal inputs and outputs (no flush to zero; tininess after rounding, as RISC-V says),
the canonical NaN `0x7fc00000` for every NaN result, `fmin`/`fmax` as IEEE 754-2019
minimumNumber/maximumNumber (-0 < +0, a NaN loses to a number), quiet `feq` and signaling
`flt`/`fle`, saturating `fcvt.w[u].s` with NV, and fused multiply-add with one rounding
(including NV for inf x 0 + qNaN). NaN boxing does not apply: FLEN = 32 = XLEN, there is no D.

## Cost in cycles

The unit does one operation at a time while the instruction waits in EX, like `rv32i_mdu`.

| instruction | extra cycles in EX |
|---|---|
| `fsgnj*`, `fmin`/`fmax`, compares, `fclass`, `fmv.x.w`, `fmv.w.x` | 2 |
| any arithmetic op whose result a special operand decides (NaN, infinity, zero) | 2 |
| `fcvt.w.s`, `fcvt.wu.s` | 4 |
| `fcvt.s.w`, `fcvt.s.wu` | 5 |
| `fadd.s`, `fsub.s`, `fmul.s`, `fmadd.s` / `fmsub.s` / `fnmsub.s` / `fnmadd.s` | 7 |
| `fdiv.s`, `fsqrt.s` | 18 |
| `flw`, `fsw` | 0 (they are loads and stores) |

An F instruction that reads an f register an `flw` ahead of it is still loading waits for
the load to reach WB (two bubbles right behind it, one with one instruction between). An
integer result (`fmv.x.w`, `feq`, `fcvt.w.s`, ...) is forwarded to the next instruction like
an ALU result. `tests/asm/fpu.S` checks the table against `mcycle`.

On a real workload (`fw/fpbench.c` in the SoC: an FFT, a Kalman filter, quaternion attitude
integration and a dense layer) the FPU is 10.5x faster than libgcc's soft-float, 14.2x with
fused multiply-adds, and its results are bit-identical to soft-float's and to a PC's (SoC
guide 43). The unit isn't pipelined: a stream of independent multiply-adds pays the full 7
cycles each. That is the next thing to buy if float throughput matters.

## The unit

```
 S    latch op, rm, rs1/rs2/rs3 (f registers), rs1 (x register)
 S+1  UNP   unpack, normalize subnormals, decide special cases; one-cycle ops finish
 S+2  MUL   24 x 24 significand product; the addend aligned beside it (76-bit window)
 S+3  ADD   sum or |difference|, sticky
 S+4  NORM  leading-zero count, shift
 S+5  DEN   subnormal results shifted down; tininess after rounding
 S+6  RND   round, pack, overflow, flags
 fdiv/fsqrt: UNP, 13 x 2 quotient/root bits (restoring), NORM, DEN, RND
 fcvt.s.w: UNP, NORM, DEN, RND      fcvt.w.s: UNP, CVT1 (shift), CVT2 (round, saturate)
```

`fadd`/`fsub` are `a * 1.0 + b`, `fmul` is `a * b + 0` (with the zero's sign chosen so
`-0` comes out right), so every add and multiply goes through the one fused datapath and
gets exactly one rounding. The header of `rtl/rv32i_fpu.sv` explains the 76-bit window.

## In the pipeline

```
          ID           EX                                  MEM        WB
 fregs[rs1/rs2/rs3] -> rv32i_fpu (operands latched at start) -> result
                       |   F result: into fregs the cycle after it retires in EX
                       |   x result: ex_result -> EX/MEM -> WB like an ALU op
 flw: an ordinary load; WB writes fregs (FpW down the pipe)
 fsw: an ordinary store; its data is fregs[rs2]
```

- **Registers**: 32 x 32 flops (`fregs` in `rv32i_datapath`), read in EX. An F result is
  written the cycle after its instruction retires (EX is the commit point, see `rv32i_csr`),
  from a register of its own (`fw_v`/`fw_rd`/`fw_d`), and the reads take it from there for
  that one cycle. That keeps the 32-way write decode out from behind `retire`, which is
  behind every hold in EX; it cost 2 ns in the timing estimate.
- **flw hazard** (`fp_pend`): an F instruction or `fsw` in EX that names (as rs1, rs2, rs3 or
  rd) a register an `flw` in MEM or WB is about to write waits. Naming rd too keeps the two
  write ports of `fregs` (F results and WB) off the same register, and `fp_pend` comes from
  flops, worked out a cycle ahead as instructions move (like the load-use flags), because it
  holds EX. While it waits the integer operand is refreshed from WB like a load-use wait.
- **flags and FS**: the flags of a retiring F instruction OR into `fflags`. `mstatus.FS`
  goes Dirty when an F instruction writes an f register or raises a flag (`fsw`, `fmv.x.w`,
  `fclass` and quiet compares that raise nothing leave it as it was), and on any write of
  `fflags`/`frm`/`fcsr`. `SD` reads 1 while FS is Dirty; `sstatus` shows both.
- **Illegal**: while FS is Off every F instruction and every access to `fflags`/`frm`/`fcsr`
  is an illegal-instruction trap (so an OS can switch FP state lazily), and so is dynamic
  rounding with `frm` 5-7. Reserved static modes (101, 110) are illegal at decode.
- **Interrupts**: like every multi-cycle instruction, an F instruction in EX holds the
  pipeline until the unit is done (an interrupt can wait up to 18 cycles for it). An interrupt
  that came due meanwhile is then taken on that instruction and kills it (no write, no flags,
  FS unchanged): `mepc` points at it and it runs again after `mret`.
- **Debugger**: abstract commands reach f0-f31 at regno `0x1020`-`0x103f` (the debug spec's
  numbers; OpenOCD and GDB find them through `misa`), and `fflags`/`frm`/`fcsr` as CSRs,
  whatever FS is. `make debug-ftest` runs the GDB test with them.

`rv32i_control_unit` decodes the F instructions (`Fpu`, `FpOp`, `FpWr`, `FpLd`, `FpSt`,
`FpAny`, `FpDyn`). They go down beside ID/EX in a register of their own (`idf_q`, type
`id_ex_f_t`), and "WB writes an f register" beside EX/MEM and MEM/WB (`emf_q`, `mwf_q`), all
built only with `F_EXT`. The pipeline structs are untouched, which is what lets the
equivalence check match every flop of the default core with the one before.

## Size and timing (estimates)

Open-source flow (SoC guide 31: Yosys `synth_xilinx -abc9`, `depth.py`, raw x 0.865 is the
Vivado post-synthesis estimate), core with synchronous memories, no caches, no debug:

| | LUT | FF | DSP | worst path (est) |
|---|---|---|---|---|
| `F_EXT = 0` (unchanged) | 4.5k | 2.7k | 10 | 9.1 ns |
| `F_EXT = 1` | 9.6k | 4.5k | 12 | 13.4 ns (~75 MHz) |

The F build's worst path is the core's own: a bus access in MEM decides `mem_stall`, which
holds EX (`retire`), which gates the next enables. It has the same logic depth with and
without F; the extra loads on those nets make the mapper do worse (the same path in the
default core estimates anywhere from 9.1 to 11.4 ns depending on Yosys's delay target). The
FPU's own worst, unpack to the product stage, is 12.6 ns est. A 100 MHz F build would need
another stage in the unit and that core path looked at in Vivado; not done.

## Verification

- **Against SoftFloat** (`tb/tb_rv32i_fpu.cpp`, `make sim MODULE=rv32i_fpu`): the unit on
  its own against Berkeley SoftFloat 3 (specialized for RISC-V), with TestFloat's generator
  (`testfloat_gen`, level 1: every op, all five modes, including fused multiply-add with its
  three operands) plus corner cases and random operands, random holds and flushes, and the
  latency of every operation. 32 million checks (results, flags, latency), no mismatch.
  `tools/softfloat.sh` fetches and builds both at fixed commits.
- **riscv-tests** `rv32uf` in the `p` and `v` environments (`make sys-ftest`, all 163 tests of
  the OS build pass with F on).
- **`tests/asm/fpu.S`** (in `make test` with `F_EXT=1`): FS Off traps, FS states and SD, flags,
  dynamic and static rounding, reserved modes, every `flw`/`fsw` hazard, an interrupt killing
  a waiting `fdiv`, misaligned `flw`/`fsw`, the cycle table; with `F_EXT = 0`, that every F
  encoding traps.
- **Formal, the unit** (`formal/fpu.sby`): for every operand and rounding mode, against a spec
  written independently of the RTL (`formal/rv32i_fpu_formal.sv`): sign injection, min/max,
  compares, `fclass` and the moves exactly; both directions of `fcvt` exactly, results and
  flags, in all five modes; and for the arithmetic, every case the spec decides outright (NaN
  in, invalid operations, division by zero, infinities, signed zeros, x - x) plus "a NaN result
  is always the canonical one, and NV/DZ only where the spec says". Each with random holds
  and flushes. Rounding general products and quotients is left to SoftFloat (proving a
  multiplier or divider against a second one is out of an SMT solver's reach).
- **Formal, the pipeline** (`formal/isa.sby` `f_*` tasks): with the arithmetic swapped for a
  cheap stand-in (`RV32I_FPU_ALTOPS`), every F instruction's result goes to the right register
  file, its flags reach `fflags`, FS is Dirty exactly when it should be, `flw`/`fsw` addresses
  and data, and a watched f register (like the x one) is never read stale or overwritten by a
  killed instruction: `fp_pend`, held operands, interrupts and bus waits included. The trap
  tasks (`f_trap_*`, any instruction word, free interrupts) add F to the trap spec: it
  shadows `mstatus.FS`, `frm` and `fflags` from the retired instructions, so an F instruction
  or an `fflags`/`frm`/`fcsr` access while FS is Off, and dynamic rounding while `frm` holds
  5-7, must trap as illegal with the instruction in `mtval`, nothing else F does may trap, and
  CSR reads of `mstatus` (FS, SD) and the three F CSRs return the shadow's values.
- **Equivalence** (`formal/equiv.sh`): `F_EXT = 0` builds the same logic as before the
  extension: 14,219 points proven, none unproven, for the default core, and 20,339 for a
  caches + MMU + A + debug build.
- **Mutants** (`formal/mutate.py`, `f_*`): 10 hand-made bugs (hazard flag, the write bypass,
  `fsw` data, FS Dirty on `flw`, the FS Off trap dropped, the `frm` check moved from 4 to 5;
  sign injection, rounding stickies, NV for inf x 0) each fail the task named for them.
  `tests/asm/fpu.S` checks the two traps in simulation too (its subtest 34 catches the `frm`
  one).

## Not done

Double precision (D) and the half-precision extensions; a pipelined unit; `misa.F` is not
writable (F can't be switched off at run time; FS Off does that job). Not checked in Vivado:
size and timing are open-source estimates (above, and SoC guide 43), and the F build is
slower than the default one.
