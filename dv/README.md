# dv: cocotb + pyuvm testbench for rv32i_core

This testbench checks the whole core against a Python reference model, one
instruction at a time. It sits on top of the C++ module testbenches in `tb/`
rather than replacing them: `make test` is still the fast smoke run, and this is
the deeper one.

```sh
pip install -r dv/requirements.txt         # Verilator 5.020+ and riscv64-unknown-elf-gcc too
make -C dv                                 # firmware suite, 50 random programs, 20 resets; IMEM_SYNC=0 DMEM_SYNC=0
make -C dv regress RAND_COUNT=200          # all four memory configs
make -C dv TESTCASE=RandomTest RAND_SEED=1234 RAND_COUNT=1 WAVES=1   # replay one seed, with an FST
make -C dv TESTCASE=FirmwareTest TEST=recurse
make -C dv cov-regress RAND_COUNT=100      # all four configs with Verilator coverage, then both reports
make -C dv TESTCASE=ResetTest RESET_COUNT=10
```

`COVERAGE.md` has the current numbers, what each waiver is for, and what the
model still can't reach.

## What's in it

```
tb/rv32i_tb_top.sv   wraps rv32i_core; pulls a retire trace out with hierarchical refs, so no RTL debug ports
tb/iss.py            RV32I reference model with the core's address map (4 KiB aliased RAM + 16 IO regs)
tb/env.py            the pyuvm env:
                       WbSlave        reactive Wishbone B4 slave, next-cycle ack, protocol checks
                       RetireMonitor  register writes leaving WB, stores leaving MEM -> analysis port
                       Scoreboard     steps the ISS lazily and compares every event
tb/fcov.py           the functional coverage model, ~920 enumerated bins (below)
tb/rvgen.py          constrained-random program generator, steered at those bins
tests/test_core.py   FirmwareTest (tests/build/*.bin), RandomTest (rvgen), ResetTest
scripts/cov_report.py   merges Verilator coverage.dat files, per-file line/branch/toggle, waivers
scripts/func_report.py  merges the functional JSONs across tests and memory configs
coverage_waivers.txt    every code-coverage point taken out of the denominator, and why
```

**How the comparison works.** Register writes leave the pipeline in program
order, and so do stores. The two streams don't interleave the same way the ISS
runs, though, because a store is in MEM while the instruction ahead of it is
still in WB. So each stream is checked on its own. When the core produces an
event, the scoreboard steps the ISS until the ISS has one of the same kind, then
compares the two. After the `tohost` write it checks that nothing is left over,
then compares all 31 registers against the ISS.

A mismatch reports the cycle, the PC and instruction word on the ISS side, both
values, and the last eight PCs the ISS ran. Failing random programs keep their
source in `dv/build/rand/rand_<seed>.S`.

## Coverage

**Functional** (`tb/fcov.py`). Every bin is listed up front, so a hole is a bin
with a zero count rather than one nobody named. Three samplers feed it:

- the ISS's instruction stream, with the register values each instruction read
  and wrote: all 40 opcodes; rd/rs x0 and rd==rs1 for each ALU op; operand value
  classes (0, 1, -1, INT_MIN, INT_MAX, +, -) and immediate classes per op; shift
  amounts 0/1/31/other, and rs2 >= 32 for register shifts; add/sub overflow,
  carry and borrow, slt/sltu sign splits; every branch taken and not taken, both
  directions, with equal operands and sign-split operands; jal/jalr link, LSB
  clearing and immediate sign; every load and store width at every byte offset,
  in RAM, through an aliased address and on the bus; store-then-load to the same
  word at distance 1-3; every register written and read on both ports;
- the RAW cross: producer (ALU, load, lui, auipc, jal, jalr) x consumer (ALU
  rs1/rs2, branch rs1/rs2, load base, store base, store data, jalr base) x
  distance 1-3, plus forwarding priority, both operands hazarded at once, x0
  producers, IO-load consumers, and what kind of instruction sits in each of the
  two slots a redirect squashes;
- the RTL itself, one bit vector a cycle from `rv32i_tb_top` (`cov_ev`): which
  forwarding mux leg fired for which consumer, the register-file bypass, each
  stall kind, stall with redirect, each redirect kind; and from the Wishbone
  slave, every lane pattern for reads and writes and back-to-back pairs.

Some bins only exist in one memory config (the LATE_LOAD stall, the WB load
forward) and are left out of the others. Two are illegal and fail the test if
hit: a `lw x0` stalling its consumer, and a WB load forward with `DMEM_SYNC=1`
(the timing fix depends on that never happening).

Each test writes `build/coverage_<test>_<cfg>.json` and logs its holes.

**Code** (`VCOV=1`). Verilator line, branch and toggle coverage, one
`build/cov/<cfg>.dat` per config. `cov_report.py` merges them, counts a point hit if
any instance in any config hit it, and applies `coverage_waivers.txt`. Waived
points stay listed in the report.

## ResetTest

Starts a random program, waits until a Wishbone cycle is open, a load-use stall
is up, or a redirect is resolving, and asserts `rst_n` mid-cycle. While reset is
held it checks that cyc/stb are low, the data RAM isn't written, every pipeline
valid is clear and the PC is 0, and after it that all 31 registers read 0. Then a
fresh program runs from that reset and has to match the ISS like any other.

## Has it been shown to catch bugs?

Yes. `COVERAGE.md` has the current 14-mutant comparison against the previous
testbench, including three bugs only the new stimulus finds. The original five,
each of which made both tests fail on the first bad instruction:

| mutant | first catch |
|---|---|
| EX/MEM forwarding disabled | `alu_imm`, cycle 9 |
| load-use stall removed | `array`, cycle 2790 |
| register-file write-first bypass removed | `alu_imm`, cycle 27 |
| `sra` computes `srl` | `alu_imm`, cycle 134 |
| `lb` zero-extends | `ld_st`, cycle 7191 |

## Not covered yet

- `wb_stall_i`, wait states and late acks. The core has no MEM-stage stall, so it
  ignores `stall_i` and reads a late ack as 0 (see the top-level README). The slave
  always acks on the next cycle, and backpressure can't be tested until the core
  can take it.
- Interrupts, CSRs, and exceptions on illegal instructions, misaligned fetches or
  misaligned accesses. They aren't in the core. Misaligned loads and stores *are*
  generated: the core drops the low address bits, and the ISS does the same.
  `fence`/`ecall`/`ebreak` run as no-ops on both sides.
- Reserved encodings (unknown opcodes, branch funct3 010/011, load funct3
  3/6/7, store funct3 3-7). The ISS refuses them, because what the core should do
  is a trap that doesn't exist yet.
- Self-modifying code. The two memories are separate arrays; the generator's data
  islands in the code region are only ever loaded and stored, never executed.
- Toggle coverage of the memory arrays and the register file's `reg_list`:
  Verilator 5.020 doesn't instrument unpacked arrays. The functional `rd:`/`rs1:`/
  `rs2:` bins cover every register being written and read instead.
