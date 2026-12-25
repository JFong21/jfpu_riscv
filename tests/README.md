# Tests

Two harnesses, for two different jobs.

| | driven by | checked by |
|---|---|---|
| `hand_asm/*.hex` | `tb_cpu_top.cpp`, `tb_datapath.cpp` | expectation tables in the testbench |
| `asm/*.S`, `c/*.c` | `tb_firmware.cpp` | the program checks itself |

The hand-assembled programs stay because they need no toolchain and the
testbench sees the memory ports directly, which is how the flushed-access
and commit-cycle checks work. Everything new goes in `asm/` or `c/`.

```sh
make fw               # build asm/ and c/ into build/*.hex
make fwsim            # build, then run every .hex through rv32i_core
make fwsim FWTRACE=1  # same, plus waves/firmware.vcd (tens of MB)
make test             # every module testbench, then the firmware suite
```

Needs `gcc-riscv64-unknown-elf` (`apt install gcc-riscv64-unknown-elf`).
Override the prefix with `make fw RISCV=riscv32-unknown-elf-` if yours is
named differently.

## How a test reports

`env/test.h` puts the result in one word of data memory at `0x0000_0ff8`.
The testbench polls it after every cycle and stops as soon as it is
non-zero: `1` passed, anything else odd means subtest `value >> 1` failed.
Same encoding riscv-tests uses, so the harness will carry over when real
compliance binaries show up.

Assembly tests jump to `pass` or `fail`; `x27` holds the current subtest
number and `x28` is the compare scratch, so a test may use every other
register. C tests return 0 from `main`, or the number of the check that
failed.

## Memory map

`env/link.ld` links everything flat into the low 4 KiB, and
`tb_firmware.cpp` writes the same image into both memories - instruction
fetch only ever reads the text at the bottom, data accesses see the whole
thing. That is also what makes a switch jump table work: the table is a
load out of `.rodata` and the target is a fetch, and both memories hold it.

```
0x0000_0000  .text          (must fit rv32i_instr_mem, currently 4 KiB)
             .rodata .data .bss
0x0000_0ff0  stack top, growing down
0x0000_0ff8  tohost
0x1000_0000  MMIO_BASE      Wishbone port. tb_firmware puts 16 rw scratch
                            registers here (+0x00..+0x3c), zeroed per test
```

`tb_firmware` also checks the bus itself - `stb` without `cyc`, `cyc` dropped before
the ack, a request outside
the IO range, a misaligned address or an empty `sel` fails the test even if the
program passed. `asm/mmio.S` is the one that exercises it.

Both `ASSERT`s in the linker script fire at link time rather than leaving
you to debug a silent truncation.

## Writing one

Drop a `.S` in `asm/` or a `.c` in `c/`; `make fw` picks it up from the
wildcard, no list to update. Number the checks sequentially - the number
is the only thing a failure reports.

C tests are compiled `-march=rv32i_zicsr -mabi=ilp32 -Os`, with no multiply
or divide instruction, so `*` and `/` become libgcc calls, which is useful
coverage in itself. A C test whose name ends in `_m.c` is compiled
`-march=rv32im_zicsr` instead, so gcc emits the M extension's instructions
(`arith_m.c` reruns `arith.c` that way, `muldiv_m.c` checks them against
shift-and-add references). `asm/muldiv.S` covers the M instructions and the
pipeline around rv32i_mdu directly. `asm/mext.S` checks that misa's M bit
agrees with what the eight M encodings do, and `make test` runs it (with
everything else that doesn't need mul/div) on an `M_EXT=0` core too. Wrap operands in `opaque()` where the point is to make
the *core* do the work - otherwise gcc folds the whole test to a constant
and it proves nothing.

`asm/nn.S` covers the neural-network instructions (docs/nn_extension.md) and the pipeline
around rv32i_nnu, built with `.insn` since the assembler doesn't know them; with `NN_EXT=0`
`make test` reruns it to check that custom-0 traps.

`csr.S`, `trap.S` and `irq.S` cover the CSRs, traps and interrupts (docs/interrupts.md).
A test that traps installs its own `mtvec`. MMIO registers 14 and 15 double as the
external interrupt line: writing 1 to 14 raises it, any write to 15 drops it (test.h).
