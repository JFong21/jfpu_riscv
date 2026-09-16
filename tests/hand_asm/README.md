# Hand-assembled test programs

RV32I programs encoded by hand, as `.hex` files `$readmemh` can load straight
into a memory array. These predate the cross toolchain and were kept rather than
replaced: they need no toolchain to build, and `tb_datapath.cpp` checks them at
the memory ports instead of only in the register file, which is the only way to
see a flushed access die or catch the exact cycle a result commits.

Newer tests are real assembly and C under `tests/asm` and `tests/c` - see
`tests/README.md`.

`tb_cpu_top.cpp` loads each of these over `rv32i_instr_mem`'s array and checks
the register file after the pipeline drains. `pipe_nop_padded`,
`pipe_branch_shadow` and `pipe_false_stall` are also run by
`tb_datapath.cpp`, which can see the memory ports and the exact cycle a
result commits.

## program1.hex

The original single-cycle integration program: every RV32I instruction
group in sequence, with each branch arranged to skip one instruction so a
wrong taken/not-taken decision shows up in the register file. Final state
is x1..x31 as listed in `tb_cpu_top.cpp`.

## pipe_nop_padded.hex

Bring-up program for the pipeline registers, five nops between every real
instruction so nothing can ever depend on anything in flight. Passing this
with no forwarding or hazard logic proves the rv32i_datapath split on its own.
Ends with x1=5, x2=7, x3=12, x4=2, x5=12, x6=0x12345000, x7=0xa8,
x8=0xffffffff, x9=0, x10=1, x11=0, x12=42, x13=0x154, x14=0, x15=55,
x16=0xff.

## pipe_fwd_priority.hex

Two and three writers to the same `rd` in flight at once, then a reader.
The EX/MEM value is the younger one and has to win over MEM/WB. Also
covers a nop (writing x0) sitting between producer and consumer, which
must not forward. Ends with x1=22, x2=22, x3=7, x4=7, x5=8, x6=8, x7=4,
x8=8.

## pipe_load_use.hex

A load feeding each of the four consumer positions in turn: ALU operand,
store data, store address, branch operand. Each one takes a 1-cycle
bubble and then forwards from MEM/WB. Ends with x1=64, x2=85, x3=76,
x4=85, x5=170, x6=85, x7=76, x8=85, x9=85, x10=85, x11=1.

## pipe_fold.hex

`lui`, `jal`, `jalr` and `auipc` each followed by a dependent instruction.
Without the EX-stage result fold the ALU output is garbage for the first
three, so the link and immediate values never reach WB. The `jalr` also
takes its base register from the instruction right before it, which only
works if `rv32i_target_adder` sees the forwarded `rs1`. Ends with
x1=0x12345000, x2=0x12345010, x3=0x0c, x4=0, x5=0x10, x6=0x21, x7=0x1c,
x8=0, x9=0x1d, x10=0x1000, x11=0x2000, x12=0x2c, x13=0x30.

## pipe_branch_shadow.hex

A taken `beq` with a load in its shadow and a taken `bne` with a store in
its shadow, then a not-taken branch whose shadow must survive. The flush
has to kill both accesses before MEM - `tb_datapath.cpp` counts the
`dmem_re`/`dmem_we` strobes and expects exactly one of each. Ends with
x1=128, x2=7, x3=0, x4=0, x5=55, x6=132, x7=0, x8=0, x9=1, x10=42, x11=43.

## pipe_stall_chain.hex

A load-use stall immediately followed by an instruction dependent on the
instruction that stalled, twice. Catches an off-by-one in the interaction
between the injected bubble and the forwarding muxes. Ends with x1=160,
x2=3, x3=3, x4=4, x5=5, x6=6, x7=3, x8=9, x9=12, x10=3.

## pipe_three_apart.hex

Producers and consumers exactly three instructions apart, so the producer
is in WB during the consumer's ID cycle. Neither forwarding path reaches
that far - only `rv32i_regfile`'s write-first bypass does. Covers a register
operand and a store data operand. Ends with x1=41, x2=7, x3=7, x4=41,
x5=100, x6=101, x7=200, x8=201.

## pipe_false_stall.hex

A `lui` and an `auipc` whose immediates happen to put the value 31 and 30
in the `rs1` field, right after loads into x31 and x30. Neither
instruction reads a register, so `uses_rs1` must keep the hazard unit from
stalling. Wrong results are impossible here, so `tb_datapath.cpp` checks
the exact cycle the following `addi` commits instead. Ends with x1=256,
x2=0x000f8000, x3=1, x4=0x000f0014, x5=2, x30=0, x31=0.

