# Formal ISA checks for the rv32i pipeline

A small, home-made [riscv-formal](https://github.com/YosysHQ/riscv-formal): the pipeline's
*retired instructions* are checked against the RV32I spec, for every instruction sequence the
solver can find, up to 12 cycles from reset (20 for the register checks). The harness and the reasoning behind every check
are in `rv32i_isa_formal.sv`; the JFPU-CNN-SOC repo's `docs/learn/15-formal.md` (section 15.11)
explains the method for beginners.

## What is checked

The harness builds an RVFI-style record of each retiring instruction by watching the
datapath's own pipeline registers (no new ports in the RTL): instruction word, pc, the rs1/rs2
values it used after forwarding, rd and the value written, the next pc EX chose, the memory
access MEM made. Then:

| check | task prefix | property |
|---|---|---|
| insn | `alu_`, `ctrl_`, `mem_` | rd, next pc, load/store address and store data match the spec for that instruction (OP/OP-IMM; LUI/AUIPC/JAL/JALR/branches; loads/stores/FENCE) |
| reg | `reg_` | rs1/rs2 values used equal what the last writer of that register wrote (catches forwarding and hazard bugs) |
| pc | `pc_` | each retired pc is the previous one's next pc, from the reset vector |
| live | `pc_` | an instruction retires at least every 7 cycles |
| mem | `pc_`, `trap_` | only valid instructions drive a store onto the data bus |
| trap | `trap_` | the trap architecture (docs/interrupts.md) against a shadow of the CSRs kept from the spec: no illegal/ecall/ebreak retires and each traps with the right mcause/mtval; traps are precise (the killed instruction is the next on the path, mepc is its pc, the pc goes to mtvec or BASE+4*cause); an interrupt is taken only when enabled and pending and is the highest priority, and no instruction retires while one was due; mret goes to mepc; CSR reads return the shadow's value |
| reg, with traps | `regtrap_` | the reg check with any instruction word and free interrupt lines: forwarding into and out of CSR instructions, and around traps |

Each runs in all four memory configurations, suffix `iXdY` = `IMEM_SYNC=X, DMEM_SYNC=Y`.
`covertrap` shows an interrupt (direct and vectored), an illegal instruction, an ecall, an mret,
a forwarded CSR source and an interrupt on a taken branch are all reachable.
`cover` shows the hazards the checks exist for actually happen: EX/MEM and MEM/WB forwards, a
load-use stall, a taken branch, a store, a JALR depending on a recent write.

Assumptions: without traps (`alu_` to `pc_`), legal RV32I encodings only and interrupt lines low;
the `trap_`/`regtrap_` tasks take any instruction word and any interrupt lines. Spec
jump/branch targets are 4-byte aligned everywhere. Loads are checked at the datapath
boundary: rd receives `dmem_rdata`; the byte-lane extraction in `rv32i_dbus` is not included.

## Running

```sh
pip install yowasp-yosys yices-solver     # then link yosys, yosys-smtbmc, sby to the yowasp-* names
apt install yosys-abc                     # ABC, for the reg_* tasks (see isa.sby)
formal/run_all.sh 4                       # all 30 tasks, 4 at a time; writes formal/results.txt
cd formal && sby -f isa.sby reg_i0d1      # one task
python3 formal/mutate.py 4                # inject 18 known bugs (6 pipeline, 12 trap), check each is caught
```

Results on the cloud container (4 cores), 2026-12-22: all 30 tasks pass, about 25 minutes in
total with 3 jobs (another simulation was sharing the cores). alu/ctrl/mem tasks take 1.5 to
4 minutes each, pc under 1, reg (ABC, depth 20) about 15 seconds, trap/regtrap (ABC, depth 16)
about 5 minutes each.

## Bug injection

`mutate.py` checks the checks. Every mutant must make its task fail:

| mutant | caught by |
|---|---|
| forwarding prefers MEM/WB over the newer EX/MEM result | reg (`reg_rs1`) |
| IF/ID not flushed on a taken branch | pc (`pc_cont`) |
| DMEM_SYNC: consumer two behind a load not stalled | reg (`reg_rs2`, i0d1) |
| SRA computed as SRL | alu (`insn_rd_data`) |
| load-use stall ignores rs2 | reg (`reg_rs2`) |
| JALR target without bit 0 cleared | ctrl (`insn_next`) |
| a trapped store still reaches memory | trap (`mem_valid`) |
| mepc = pc + 4 | trap (`trap_mepc`, `mret_next`) |
| interrupts ignore mstatus.MIE | trap (`irq_enabled`) |
| software interrupt ahead of external | trap (`irq_enabled`) |
| vectored mode ignored | trap (`trap_vector`) |
| no flush behind a trap | trap (`pc_cont`) |
| csrrc sets instead of clears | trap (`csr_read`) |
| CSR write takes rs1 unforwarded | trap (`csr_read`) |
| store funct3 011 (sd) accepted | trap (`trap_no_illegal`) |
| mret leaves MIE off | trap (`irq_not_missed`) |
| ebreak mtval 0 | trap (`exc_tval`) |
| CSR rs1 not counted for the load-use stall | regtrap (`reg_rs1`) |

The JALR mutant was first *missed*: the harness assumed the pipeline's own jump target was
aligned, which threw away exactly the traces where the pipeline got it wrong. The assumption
is now stated on the spec's target. Assumptions that talk about the design's outputs instead
of its inputs are the classic way a formal check goes blind.

No bugs were found in the pipeline itself.
