# Vectors: the RISC-V V extension 1.0, Zve32x profile (`V_EXT`)

`rv32i_vec` (with `rv32i_vlane`, one per lane) adds the ratified RISC-V vector extension 1.0 in
its embedded integer profile **Zve32x**, with **VLEN = 128** bits (Zvl128b) and ELEN = 32. It is
off by default (`V_EXT = 0` on `rv32i_core`): the core is then the one it was before, gate for
gate (`formal/equiv.sh`, below), and vector encodings stay illegal. Build firmware with
`-march=rv32im_zicsr_zve32x -mabi=ilp32` (gcc 13 or clang 18 both know it); `sw/crt0.S` turns
`mstatus.VS` on when it is built that way. `misa` doesn't change: the Zve profiles don't set
the V bit (that means the full V extension, with 64-bit elements and floats).

## What is in it

Everything Zve32x has, and nothing it doesn't:

- 32 vector registers of 128 bits; SEW 8, 16 and 32; LMUL 1/4, 1/2, 1, 2, 4, 8 (1/8 needs ELEN
  64 and sets `vill`); tail and mask agnostic or undisturbed (agnostic leaves the old values,
  which the spec allows).
- `vsetvli`, `vsetivli`, `vsetvl` (a reserved `vtype` sets `vill`; vl = min(AVL, VLMAX)).
- loads and stores: unit-stride, strided, indexed ordered and unordered, segment (2 to 8 fields)
  of all of those, whole-register (`vl<n>re<w>`, `vs<n>r`), mask (`vlm`, `vsm`), and
  fault-only-first; masked or not; element widths 8, 16, 32 independent of SEW.
- integer arithmetic: add/sub/reverse-sub, add-with-carry and its mask outputs, min/max,
  logic, shifts, compares into masks, merge and move, multiply (low, high signed/unsigned/mixed),
  divide and remainder, multiply-add (`vmacc`, `vnmsac`, `vmadd`, `vnmsub`), widening add/sub/
  multiply/multiply-add, narrowing shifts, sign/zero extension (`vsext`/`vzext` .vf2 .vf4).
- fixed point: saturating add/sub, averaging add/sub, `vsmul`, scaling shifts, narrowing clips,
  with `vxrm` rounding and `vxsat`.
- reductions (sum, and/or/xor, min/max, widening sum), mask logic, `vcpop`, `vfirst`,
  `vmsbf`/`vmsif`/`vmsof`, `viota`, `vid`.
- permutations: `vmv.x.s`, `vmv.s.x`, slides (up/down, by register or immediate, and `slide1`),
  `vrgather` (.vv .vx .vi and `vrgatherei16`), `vcompress`, `vmv<n>r`.
- CSRs `vstart` (0x008), `vxsat` (0x009), `vxrm` (0x00A), `vcsr` (0x00F), `vl` (0xC20), `vtype`
  (0xC21), `vlenb` (0xC22, reads 16), and `mstatus.VS` / `sstatus.VS` (bits 10:9).

Illegal (an illegal-instruction trap): every encoding with 64-bit elements (SEW = 64 in `vtype`
sets `vill`; EEW = 64 loads, stores and index widths trap), every vector float instruction, and
anything reserved: overlapping source/destination groups where the spec forbids them, misaligned
register groups, `vstart` != 0 on an arithmetic instruction (Spike does the same), a vector
instruction or CSR access while `mstatus.VS` is Off or `vill` is set.

`mstatus.VS` works like `FS`: Off at reset; Off makes every vector instruction and vector CSR
illegal, so an OS can save the 512 bytes of vector state only for programs that use it; any
vector instruction or CSR write makes it Dirty, and so does a load or store stopped part way
(a trap or an interrupt after it wrote some elements), and `mstatus.SD` includes it. No OS in
these repositories saves vector state yet: the FreeRTOS port and xv6 don't, so under them only
one task may use vectors (FreeRTOS), and xv6 leaves VS Off, so a vector instruction in a user
program there is an illegal instruction.

## Cost in cycles

Each vector instruction enters EX like any other. Measured on tb_sys (warm caches), back to
back, `VLANES = 4`:

| instruction | cycles |
|---|---|
| `vsetvli` | 3 |
| arithmetic, vl = 4 (e32 m1) / 8 (m2) / 16 (m4) / 32 (m8) | 4 / 5 / 6.8 / 10.6 |
| `vadd.vv` e8 m1 (16 elements) / e8 m8 (128) | 6.8 / 34.6 |
| `vwmacc.vx` e16 -> e32, vl 8 / 16 / 32 | 5 / 6.8 / 10.6 |
| `vredsum.vs` e32 m8 | 11.6 |
| `vle8.v` 16 bytes / `vle16.v` 32 bytes / `vle32.v` m8 (128 bytes) | 8 / 12 / 36 |
| `vse32.v` m8 | 36 |
| `vlse32.v` m4 (16 elements, one access each) | 21 |

The rule underneath: the engine does P = min(`VLANES`, VLEN / the widest element width the
instruction touches) elements a cycle, plus about 3 cycles to get in and drain its three
stages. Unit-stride loads and stores move one aligned 32-bit word a cycle; strided, indexed and
segment accesses one element a cycle. So with 4 lanes, e32 runs at the full 128 bits a cycle,
e8 and e16 at 4 elements a cycle (`VLANES = 8` or 16 widens those).

Arithmetic **retires as soon as it starts** (it can't trap any more): the engine finishes it
in the background while the scalar instructions behind it go on. The next vector instruction
waits until the engine is free, and so does a vector CSR access (`vxsat` is only final then).
Loads and stores stay in EX until they finish, because they can trap part way.

On a real program, the SoC's MNIST network (`fw/swvec.c`, written with the standard RVV C
intrinsics; SoC guide 54) takes 146k cycles an image: 34x fewer than the same network in plain
C on the scalar core (4.94M) and a little faster than the core's own `nn.mac` instructions
(169k), with scores identical to the integer model on 100 images. Those are cycles at the same clock:
with the unit in, the core does not reach 100 MHz today (~36 MHz estimated, "Size and timing"
below), and in wall time `nn.mac` at 100 MHz is about 2.4x faster than the vector unit at 36 MHz. Four 32-bit lanes multiply
four int8 pairs a cycle, the same as `nn.mac`; what the vector unit adds is that loads, the
requant and the pooling are vector instructions too, and that stock compilers generate it.

## In the pipeline

```
  ID       control unit: Vec / VecMem / VecAny (rv32i_control_unit; nothing when V_EXT = 0)
  EX       rv32i_vec: ST_DEC  decode, latch rs1/rs2 at the first cycle their values are good
                      ST_GO   legal?  single-cycle ops finish; arithmetic starts the engine
                              and retires; loads/stores go to ST_RUN
                      ST_RUN  loads/stores: one micro-op per element (or word) into EX/MEM
                      ST_DONE retire, or trap / stop for an interrupt
  MEM, WB  the micro-ops are ordinary loads and stores: data cache, MMU (data TLB, per page),
           Wishbone, wait states all unchanged. Load data come back in WB with a tag
           (vme_q/vmw_q beside the pipeline registers) that says where in the vector registers
           they go.
```

The register file is 16 byte-wide columns of 32 x 8 LUTRAM, each with its own address, so a
word that straddles two registers (a misaligned unit-stride base) is one write. v0 is also kept
in flops for the mask bits.

**Traps and restart.** A load or store that faults (page fault, access fault, misaligned
element) stops at that element: `vstart` = its index, `mtval`/`stval` = its address, everything
before it done, nothing after it. The handler fixes the cause and `mret`/`sret`s to the same
instruction, which goes on from `vstart`. Fault-only-first loads trim `vl` instead, unless the
fault is at element 0. An interrupt doesn't wait for a long load or store: it stops it between
elements the same way (`vstart` = the next element) and the instruction resumes after `mret`.
That makes interrupt latency a few cycles even during a 128-element strided load. Debug halt
requests stop it the same way.

**What `V_EXT = 0` leaves.** The control unit's vector outputs, the CSR additions and every
vector signal in the datapath sit behind `V_EXT` (generate blocks, or `V_EXT &&` in front of
every use), and the vector decode bits are flops of their own (`idv_q`) rather than new fields
in the pipeline structs, so the default netlist is the old one.

## Size and timing (estimates)

Open-source synthesis (Yosys + `depth.py`, SoC `study/timing`, the method of SoC guide 31),
core alone, `IMEM_SYNC = DMEM_SYNC = 1`:

| | LUTs | flops | DSPs | LUT RAM | worst path |
|---|---|---|---|---|---|
| `V_EXT = 0` | 4.7k | 2.7k | 10 | 8 RAM32M | ~9.4 ns |
| `V_EXT = 1`, 4 lanes | 23.2k | 4.8k | 38 | 72 RAM32M | ~27 ns (~36 MHz) |

(depth.py raw x 0.865; Yosys 0.33's ABC hit an internal assertion once in each run and
carried on, so both mappings are a little worse than they could be. Not run in Vivado.)

The unit is five times the core in logic and nowhere near 100 MHz. The worst paths start at
the decoded instruction (`dq`) and run through the load/store sequencer's element and byte
arithmetic into the register file's write data (~27 ns), and from the instruction in EX through
the decode (~20 ns); the lanes themselves are ~11 ns. The LUTs go to the register file's three
rotating read ports and write steering (byte columns, each at its own address), the per-lane
element selection, and the sequencer. The first synthesis also found two outright mistakes,
fixed: the register file had come out as 4,096 flip-flops (one memory addressed per column in
a loop; now one 32 x 8 memory per column, which maps to LUT RAM), and `vcpop`/`vfirst`/`vmsbf`
were a 128-step ripple (~200 ns; now an adder tree and `m & -m`).

So today a `V_EXT = 1` SoC would have to run at about a third of the clock. At that clock the
vector MNIST (146k cycles) takes ~4 ms against ~1.7 ms for `nn.mac` at 100 MHz. Closing timing
(registering the decode, pipelining the sequencer's address and byte-lane arithmetic, a
simpler read rotation) is the main piece of work left.

## Verification

- **riscv-vector-tests** (chipsalliance, commit f76bff1): the integer suite generated for
  VLEN = 128, XLEN = 32, Zve32x: 1111 self-checking tests (Spike's results built in), every
  instruction at every SEW and LMUL, masked and not, with tails. All pass
  (`tests/vec/rvv_suite.sh`, `make sys-vtest RVV_TESTS=<dir>`; building the suite takes Go and
  about an hour, so it isn't fetched automatically).
- **Random programs against Spike** (`tests/vec/vrand.py`, `vrand.sh`): each seed is 300 random
  instructions (every vset variant including reserved `vtype`s, every integer op, every kind of
  load and store with random strides, indices and `vstart`, the 64-bit encodings that must trap),
  run on Spike (`--isa=rv32im_zicsr_zifencei_zve32x_zvl128b`) and on tb_sys; the signatures
  (memory, every vector register, the vector CSRs, scalar results and a log of every trap's
  cause, value and `vstart`) must match. 110+ seeds pass, also with random memory timing
  (`+rand`) and with `VLANES = 1` and `8`.
- **Traps and restart** (`tests/vec/vtrap.S`, 17 directed tests): page faults in the middle of
  unit-stride, strided, indexed and segment loads and stores under Sv32, fault-only-first,
  misaligned elements, timer interrupts at a high rate during long loads and stores in M and S
  mode (taken mid-instruction, data still right), VS Off, `vstart` != 0, `vill`, VS Dirty
  after a load trapped part way from VS = Clean.
- **A stock compiler's own vector code** (`tests/vec/autovec.c`): plain C loops (saxpy, int8
  and int16 dot products, a max, saturating byte adds, a conditional strided pick, division)
  vectorized by clang 18 itself, every length from 0 to 40 and some long ones, checked against
  the same loops with the vectorizer off; passes on the core and on Spike.
- **The scalar core with the unit in**: `make sys-vtest` first runs everything `sys-test` runs
  (riscv-tests p and v) on the `V_EXT = 1` build; the SoC's `make vec-test` runs five programs
  on CPUs with and without the unit (identical output and cycle counts).
- **Unchanged when off**: `formal/equiv.sh origin/master` proves the default core equivalent
  (14,924 points), and a caches + MMU + A + DEBUG build too (21,044 points). The
  first run of the second left 4 points unproven: the debugger's reads of the vector CSR
  addresses returned different (ignored, error-flagged) data than before; they now go through
  the old default arm when `V_EXT = 0`.
- `make sys-vtest` runs the riscv-tests, vtrap (plain and `+rand`), autovec and 20 vrand seeds
  (when Spike is there).

Not proven formally: the vector unit itself has no SymbiYosys proof; its evidence is the
reference-model comparison above.

## Not done

- Timing: ~27 ns estimated against the 10 ns the SoC needs (Size and timing, above).
- No overlap between vector instructions: each one waits for the engine to drain the previous
  one (about 3 cycles each). Chaining would buy ~30% on short vectors.
- Loads move one word a cycle (no 128-bit path to the data cache).
- No 64-bit elements, no floats (Zve32f / Zve64x would be next).
- Not with `ISSUE = 2` (`$fatal`); not tried with `HARTS = 2`.
- The debugger reads and writes the vector CSRs but not the vector registers.
- gcc 13.2 rejects every reduction intrinsic when built for zve32x ("invalid argument to
  built-in function"); clang 18 is fine, and assembly works (`fw/swvec.c` uses it for one dot
  product).
