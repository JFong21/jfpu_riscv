# dv: cocotb + pyuvm testbench for rv32i_core

This testbench checks the whole core against a Python reference model, one
instruction at a time. It sits on top of the C++ module testbenches in `tb/`
rather than replacing them: `make test` is still the fast smoke run, and this is
the deeper one.

```sh
pip install -r dv/requirements.txt         # Verilator 5.020+ and riscv64-unknown-elf-gcc too
make -C dv                                 # firmware suite + 50 random programs, IMEM_SYNC=0 DMEM_SYNC=0
make -C dv regress RAND_COUNT=200          # all four memory configs
make -C dv TESTCASE=RandomTest RAND_SEED=1234 RAND_COUNT=1 WAVES=1   # replay one seed, with an FST
make -C dv TESTCASE=FirmwareTest TEST=recurse
```

## What's in it

```
tb/rv32i_tb_top.sv   wraps rv32i_core; pulls a retire trace out with hierarchical refs, so no RTL debug ports
tb/iss.py            RV32I reference model with the core's address map (4 KiB aliased RAM + 16 IO regs)
tb/env.py            the pyuvm env:
                       WbSlave        reactive Wishbone B4 slave, next-cycle ack, protocol checks
                       RetireMonitor  register writes leaving WB, stores leaving MEM -> analysis port
                       Scoreboard     steps the ISS lazily and compares every event
                       Coverage       instruction / branch-direction / RAW-distance / load-use / IO bins
tb/rvgen.py          constrained-random program generator (small register pool, so lots of hazards)
tests/test_core.py   FirmwareTest (tests/build/*.bin) and RandomTest (rvgen)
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

**Coverage** is written to `dv/build/coverage_<test>_<cfg>.json`, and the holes
get logged at the end of each test.

## Has it been shown to catch bugs?

Yes. Each of these mutants made both tests fail on the first bad instruction:

| mutant | first catch |
|---|---|
| EX/MEM forwarding disabled | `alu_imm`, cycle 9 |
| load-use stall removed | `array`, cycle 2790 |
| register-file write-first bypass removed | `alu_imm`, cycle 27 |
| `sra` computes `srl` | `alu_imm`, cycle 134 |
| `lb` zero-extends | `ld_st`, cycle 7191 |

## Not covered yet

- `wb_stall_i` and late acks. The core doesn't support them yet (see README), so
  the slave always acks on the next cycle.
- Interrupts, CSRs, and exceptions on illegal or misaligned accesses. They aren't
  in the core. The generator only emits naturally aligned accesses, and the ISS
  treats `fence`/`ecall`/`ebreak` as no-ops.
- Self-modifying code. The two memories are separate arrays.
