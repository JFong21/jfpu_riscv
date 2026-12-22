# Control Unit Spec — rv32i_control_unit.sv

## Summary

Decodes `opcode` / `funct3` / `funct7` (from the instruction word) into
every control signal the rest of the rv32i_datapath needs. Pure combinational
logic — no clock, no state.

## Two rv32i_datapath additions this table requires (flag before implementing)

Building this table surfaced two signals the original rv32i_datapath diagram
didn't have a mux for. Add these before wiring the control unit in:

1. **ALUSrcA mux** — `auipc` needs the ALU's *first* input to be `PC`,
   not `rs1` (computing `PC + imm`). Every other instruction uses `rs1`
   as ALU input A. This means input A needs its own 2-way mux
   (`rs1` vs `PC`), not just input B like we designed originally.
2. **WBSel gets a 4th option for `lui`** — `lui` just needs `imm` written
   directly to `rd`, with no ALU computation at all. Rather than forcing
   the ALU through a zero-plus-immediate add, route `imm` directly into
   the write-back mux as its own selectable input.
3. **JumpSrc** — `jal`'s target is `PC + imm`; `jalr`'s target is
   `rs1 + imm`. Both are "jumps" for the `Jump`/PC-mux-select signal, but
   the *target adder* itself needs to know which base to use.

## Signal legend

| Signal | Width | Meaning |
|---|---|---|
| `ALUOp` | 4 | ALU operation select (matches rv32i_alu.sv encoding: 0000=ADD ... 1001=AND) |
| `ALUSrcA` | 1 | ALU input A: 0=`rs1`, 1=`PC` |
| `ALUSrcB` | 1 | ALU input B: 0=`rs2`, 1=`imm` |
| `imm_fmt` | 3 | Immediate format (matches rv32i_imm_gen.sv: 000=I,001=S,010=B,011=U,100=J) |
| `RegWrite` | 1 | Register file write enable |
| `MemRead` | 1 | Data memory read enable |
| `MemWrite` | 1 | Data memory write enable |
| `WBSel` | 2 | Write-back mux: 00=ALU result, 01=Mem data, 10=PC+4, 11=imm (lui) |
| `Branch` | 1 | This is a branch instruction (PC-mux uses it + ALU flag together) |
| `Jump` | 1 | This is an unconditional jump (jal/jalr) — PC always takes target |
| `JumpSrc` | 1 | Target adder base: 0=`PC` (jal), 1=`rs1` (jalr) |

## Truth table

Opcode field is `instr[6:0]`. Grouped by opcode; ALUOp varies by
`funct3`/`funct7` within R-type and I-type-ALU groups (see sub-tables
below the main table).

| Instr group | opcode | ALUOp | ALUSrcA | ALUSrcB | imm_fmt | RegWrite | MemRead | MemWrite | WBSel | Branch | Jump | JumpSrc |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| R-type (add/sub/sll/slt/sltu/xor/srl/sra/or/and) | `0110011` | *(see sub-table)* | 0 | 0 | xxx | 1 | 0 | 0 | 00 | 0 | 0 | x |
| I-type ALU (addi/slti/sltiu/xori/ori/andi/slli/srli/srai) | `0010011` | *(see sub-table)* | 0 | 1 | 000 | 1 | 0 | 0 | 00 | 0 | 0 | x |
| Load (lb/lh/lw/lbu/lhu) | `0000011` | 0000 (ADD) | 0 | 1 | 000 | 1 | 1 | 0 | 01 | 0 | 0 | x |
| Store (sb/sh/sw) | `0100011` | 0000 (ADD) | 0 | 1 | 001 | 0 | 0 | 1 | xx | 0 | 0 | x |
| Branch (beq/bne/blt/bge/bltu/bgeu) | `1100011` | *(see sub-table)* | 0 | 0 | 010 | 0 | 0 | 0 | xx | 1 | 0 | x |
| `jal` | `1101111` | xxxx | x | x | 100 | 1 | 0 | 0 | 10 | 0 | 1 | 0 |
| `jalr` | `1100111` | xxxx | x | 1 | 000 | 1 | 0 | 0 | 10 | 0 | 1 | 1 |
| `lui` | `0110111` | xxxx | x | x | 011 | 1 | 0 | 0 | 11 | 0 | 0 | x |
| `auipc` | `0010111` | 0000 (ADD) | 1 | 1 | 011 | 1 | 0 | 0 | 00 | 0 | 0 | x |
| `fence` | `0001111` | — | — | — | — | 0 | 0 | 0 | — | 0 | 0 | — |
| `ecall`/`ebreak` | `1110011` | — | — | — | — | 0 | 0 | 0 | — | 0 | 0 | — |

`x` = don't care (safe to tie to 0 in your default case). `fence` is a nop.
`ecall`/`ebreak` set the `Ecall`/`Ebreak` outputs and nothing else; SYSTEM also decodes
`mret` and the six Zicsr instructions (`Csr`, `RegWrite`, `uses_rs1` for the register forms),
and anything that isn't a legal encoding raises `Illegal` with every other output off. The
datapath turns those into traps in EX: see [interrupts.md](interrupts.md).

### R-type ALUOp sub-table (needs funct3 + funct7)

| Instr | funct3 | funct7 | ALUOp |
|---|---|---|---|
| `add` | 000 | 0000000 | 0000 |
| `sub` | 000 | 0100000 | 0001 |
| `sll` | 001 | 0000000 | 0010 |
| `slt` | 010 | 0000000 | 0011 |
| `sltu` | 011 | 0000000 | 0100 |
| `xor` | 100 | 0000000 | 0101 |
| `srl` | 101 | 0000000 | 0110 |
| `sra` | 101 | 0100000 | 0111 |
| `or` | 110 | 0000000 | 1000 |
| `and` | 111 | 0000000 | 1001 |

### I-type ALU ALUOp sub-table (needs funct3, and funct7 only for shifts)

| Instr | funct3 | funct7 (shifts only) | ALUOp |
|---|---|---|---|
| `addi` | 000 | — | 0000 |
| `slti` | 010 | — | 0011 |
| `sltiu` | 011 | — | 0100 |
| `xori` | 100 | — | 0101 |
| `ori` | 110 | — | 1000 |
| `andi` | 111 | — | 1001 |
| `slli` | 001 | 0000000 | 0010 |
| `srli` | 101 | 0000000 | 0110 |
| `srai` | 101 | 0100000 | 0111 |

### Branch ALUOp sub-table (drives the comparison; PC-mux additionally needs the ALU's flag output combined with `Branch`)

| Instr | funct3 | ALUOp used | Taken condition |
|---|---|---|---|
| `beq` | 000 | 0001 (SUB) | `zero` flag == 1 |
| `bne` | 001 | 0001 (SUB) | `zero` flag == 0 |
| `blt` | 100 | 0011 (SLT) | ALU result == 1 |
| `bge` | 101 | 0011 (SLT) | ALU result == 0 |
| `bltu` | 110 | 0100 (SLTU) | ALU result == 1 |
| `bgeu` | 111 | 0100 (SLTU) | ALU result == 0 |

Note: this means the ALU needs to expose both its `zero` flag *and* its
raw 1-bit comparison result (from SLT/SLTU) to the control/PC-mux logic
— `zero` alone only covers `beq`/`bne`.

## Test vectors to cover in tb_control_unit.cpp

1. One representative instruction per opcode group — confirm every
   output signal matches this table exactly, not just the "important"
   ones (easy to check ALUOp and forget to check e.g. `imm_fmt` or
   `WBSel` on the same vector).
2. Both `sub`-vs-`add` and `srl`-vs-`sra` (same funct3, different
   funct7) — confirms funct7 is actually being checked where it needs
   to be, not just funct3.
3. All six branch instructions — confirm correct ALUOp selection per
   the branch sub-table above.
4. `jal` vs `jalr` — confirm `JumpSrc` differs between them while
   `Jump` is 1 for both.
5. An unrecognized/reserved opcode — confirm all control outputs default
   to safe/inactive values (RegWrite=0, MemRead=0, MemWrite=0, Branch=0,
   Jump=0) rather than `X` or leftover values from a previous case.
