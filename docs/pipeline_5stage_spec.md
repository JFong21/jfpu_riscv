# 5-Stage Pipeline Spec — jfpu_riscv

## Summary

Converts the existing single-cycle RV32I core to a classic 5-stage
in-order pipeline: **IF | ID | EX | MEM | WB**. Full forwarding, a
1-cycle load-use stall, and EX-stage branch resolution with a 2-cycle
flush penalty.

`rv32i_core.sv` needs **no changes** — `rv32i_datapath.sv`'s port list stays
identical, only what drives those ports moves stage-ward.

---

## Stage assignment of existing modules

| Stage | Modules / logic | Notes |
|---|---|---|
| **IF** | `rv32i_pc_reg`, `rv32i_pc_mux`, `pc_plus_4` adder, `rv32i_instr_mem` | `rv32i_instr_mem` is `SYNCHRONOUS=0` (async read) — instruction is available the same cycle as the PC. Keep it that way for first bring-up. |
| **ID** | `rv32i_control_unit`, `rv32i_regfile` (read), `rv32i_imm_gen` | All three are already pure functions of the instruction word — no logic changes needed beyond one `rv32i_regfile` fix. |
| **EX** | `rv32i_alu`, `rv32i_target_adder`, new `rv32i_branch_unit`, forwarding muxes, EX result fold | `rv32i_target_adder` **relocates here from ID** — JALR needs a forwarded `rs1`. |
| **MEM** | `rv32i_data_mem` | `SYNCHRONOUS=0`, so read data is combinational within the stage. |
| **WB** | `rv32i_wb_mux`, `rv32i_regfile` write port | |

---

## Files to edit

### 1. `rtl/rv32i_regfile.sv` — add write-first internal bypass *(required)*

**Problem.** `reg_list` is a flop array read combinationally. A write
committed at the posedge of cycle N is not visible to a read in cycle N.
In a 5-stage pipeline, WB and ID of instructions 3 apart land in the
*same* cycle, so the consumer reads stale data.

**Two ways to fix it:**

- (a) Internal write-first bypass in `rv32i_regfile.sv` — 2 lines.
- (b) A third forwarding source (MEM/WB → ID) in the forwarding unit.

**Choose (a).** It's smaller, it keeps the forwarding unit to two
sources instead of three, and it matches how real FPGA distributed RAM
behaves in WRITE_FIRST mode, so it costs nothing in synthesis.

```systemverilog
always_comb begin : readDriver
    rd1 = (rs1 == 5'h00)              ? '0 :
          (we && (rd == rs1))         ? wd : reg_list[rs1];
    rd2 = (rs2 == 5'h00)              ? '0 :
          (we && (rd == rs2))         ? wd : reg_list[rs2];
end
```

The `rs == 0` check already comes first, so the existing `rd != 0`
write gate stays correct — x0 can never be bypassed.

**Test to add:** write `rd=xN, wd=V` and read `rs1=xN` in the same
cycle; expect `V`, not the previous contents. Your current
`tb_regfile.cpp` almost certainly does not cover this, because it was
never wrong in a single-cycle core.

---

### 2. `rtl/rv32i_pc_reg.sv` — add stall enable *(required)*

```systemverilog
module rv32i_pc_reg (
    input  logic         clk,
    input  logic         rst_n,
    input  logic         en,       // NEW: 0 = hold PC (stall)
    input  logic [31:0]  pc_next,
    output logic [31:0]  pc
);
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)   pc <= 32'b0;
        else if (en)  pc <= pc_next;
    end
endmodule
```

---

### 3. `rtl/rv32i_pc_mux.sv` — strip branch decision out, keep the select *(required)*

The taken/not-taken decision depends on ALU flags, which now live in EX.
The PC mux itself lives in IF. Split them.

New `rv32i_pc_mux` is a plain 2-way mux:

```systemverilog
module rv32i_pc_mux (
    input  logic [31:0] pc_plus_4,
    input  logic [31:0] redirect_target,   // from EX rv32i_target_adder
    input  logic        redirect_taken,    // from EX rv32i_branch_unit
    output logic [31:0] pc_next
);
    assign pc_next = redirect_taken ? redirect_target : pc_plus_4;
endmodule
```

Your existing `raw_flag` / `funct3[0]` decision logic is correct for all
six branch conditions — move it verbatim into the new `rv32i_branch_unit`,
don't rewrite it.

---

### 4. `rtl/rv32i_wb_mux.sv` — narrow from 4-way to 2-way *(required)*

This one is not cosmetic — see the forwarding section for *why* the
4-way mux cannot stay in WB.

```systemverilog
module rv32i_wb_mux (
    input  logic [31:0] ex_result,   // folded ALU / PC+4 / imm from EX
    input  logic [31:0] mem_data,
    input  logic [1:0]  WBSel,
    output logic [31:0] wb_data
);
    assign wb_data = (WBSel == 2'b01) ? mem_data : ex_result;
endmodule
```

`rv32i_control_unit.sv` needs **no encoding change** — WBSel keeps
`00=ALU, 01=Mem, 10=PC+4, 11=imm`. EX uses bits `10`/`11` for the fold,
WB uses bit pattern `01` to pick memory.

---

### 5. `rtl/rv32i_datapath.sv` — the bulk of the work

Rewritten as five stage blocks with pipeline registers between them. The
port list is unchanged; the following assignments change source stage:

| Port | Was driven by | Now driven by |
|---|---|---|
| `imem_addr` | `pc` | `pc` (unchanged, IF) |
| `dmem_addr` | combinational `result` | `ex_mem.alu_result` |
| `dmem_wdata` | `rd2` (ID read) | `ex_mem.store_data` (forwarded rs2) |
| `dmem_we` / `dmem_re` | ID-stage control | `ex_mem.MemWrite` / `ex_mem.MemRead` |
| `funct3` | `imem_rdata[14:12]` | `ex_mem.funct3` |

That last one is easy to miss. `funct3` leaves `rv32i_datapath` to select the
load/store width in `rv32i_data_mem` — it must be the **MEM-stage**
instruction's `funct3`, not the instruction currently in IF.

---

### 6. `rtl/rv32i_control_unit.sv` — add `uses_rs1` / `uses_rs2` *(recommended, not required)*

The hazard unit compares `rd` in EX against `rs1`/`rs2` fields decoded
from the IF/ID instruction word. For LUI, AUIPC, and JAL, those bit
positions aren't register specifiers at all — they're immediate bits.
A coincidental match causes a **spurious stall**.

It does not cause *wrong results* in this design: LUI takes `WBSel=11`,
AUIPC takes `ALUSrcA=1`, and JAL takes `WBSel=10`, so the bogus `rs1`
value is never consumed. This is purely a performance leak — but it's a
silent one, and it'll skew any CPI measurement you take later.

Adding two output bits set per opcode group costs one line per case:

| Instr group | uses_rs1 | uses_rs2 |
|---|---|---|
| R-type | 1 | 1 |
| I-type ALU | 1 | 0 |
| Load | 1 | 0 |
| Store | 1 | 1 |
| Branch | 1 | 1 |
| `jal` | 0 | 0 |
| `jalr` | 1 | 0 |
| `lui` | 0 | 0 |
| `auipc` | 0 | 0 |

Skip this on the first pass if you want, but expect false stalls in
waveforms until you add it.

---

## Files to add

### 7. `rtl/rv32i_pkg.sv` — pipeline register payload typedefs *(recommended)*

Four `typedef struct packed` definitions, one per pipeline register.
The alternative is ~40 loose signals per stage boundary in `rv32i_datapath.sv`,
which is where wiring bugs come from. Structs also make bubble injection
a single `'0` assignment instead of 20 individual clears.

---

### 8. `rtl/rv32i_pipe_if_id.sv`

| Field | Width | Purpose |
|---|---|---|
| `pc` | 32 | Branch/jump target base in EX, AUIPC operand |
| `pc_plus_4` | 32 | JAL/JALR link value |
| `instr` | 32 | Decoded in ID |
| `valid` | 1 | Debug/retire tracking |

Control inputs: `en` (stall), `flush`.

You can drop `pc_plus_4` and recompute `pc + 4` downstream, trading 32
flops for a second adder. On Artix-7 the flops are effectively free
(they're already in the slices holding `pc`), so carrying it is the
better trade.

---

### 9. `rtl/rv32i_pipe_id_ex.sv`

| Field | Width |
|---|---|
| `pc`, `pc_plus_4`, `rs1_val`, `rs2_val`, `imm` | 32 each |
| `rs1`, `rs2`, `rd` | 5 each |
| `funct3` | 3 |
| `ALUOp` | 4 |
| `ALUSrcA`, `ALUSrcB`, `RegWrite`, `MemRead`, `MemWrite`, `Branch`, `Jump`, `JumpSrc`, `valid` | 1 each |
| `WBSel` | 2 |

`rs1` and `rs2` must be carried — the forwarding unit compares them
against downstream `rd` values, and they're no longer available from
`imem_rdata` by the time the instruction reaches EX.

Control inputs: `en`, `flush` (flush and bubble are the same action here).

---

### 10. `rtl/rv32i_pipe_ex_mem.sv`

| Field | Width |
|---|---|
| `ex_result` | 32 |
| `store_data` | 32 |
| `rd` | 5 |
| `funct3` | 3 |
| `WBSel` | 2 |
| `RegWrite`, `MemRead`, `MemWrite`, `valid` | 1 each |

`Branch`, `Jump`, `JumpSrc`, `ALUOp`, `imm`, `pc` all die at EX — don't
carry them further.

---

### 11. `rtl/rv32i_pipe_mem_wb.sv`

| Field | Width |
|---|---|
| `ex_result` | 32 |
| `mem_data` | 32 |
| `rd` | 5 |
| `WBSel` | 2 |
| `RegWrite`, `valid` | 1 each |

---

### 12. `rtl/rv32i_branch_unit.sv` — EX-stage branch resolution

```systemverilog
module rv32i_branch_unit (
    input  logic       zero,
    input  logic       less_than,
    input  logic [2:0] funct3,
    input  logic       Branch,
    input  logic       Jump,
    output logic       redirect_taken
);
    logic raw_flag, branch_taken;
    assign raw_flag     = funct3[2] ? less_than : zero;
    assign branch_taken = raw_flag ^ funct3[0];
    assign redirect_taken = Jump || (Branch && branch_taken);
endmodule
```

Straight lift from your current `rv32i_pc_mux`. Redirect target comes from
`rv32i_target_adder`, now instantiated in EX with `rs1` driven by the
**forwarded** value, not the raw ID-stage read.

---

### 13. `rtl/rv32i_forwarding_unit.sv`

**Ports**

| Direction | Signal | Width | Source |
|---|---|---|---|
| in | `ex_rs1`, `ex_rs2` | 5 | ID/EX |
| in | `mem_rd` | 5 | EX/MEM |
| in | `mem_RegWrite` | 1 | EX/MEM |
| in | `wb_rd` | 5 | MEM/WB |
| in | `wb_RegWrite` | 1 | MEM/WB |
| out | `fwd_a`, `fwd_b` | 2 each | to EX operand muxes |

**Encoding:** `00` = ID/EX register value, `01` = EX/MEM `ex_result`,
`10` = MEM/WB `wb_data`.

```systemverilog
assign fwd_a = (mem_RegWrite && (mem_rd != 5'd0) && (mem_rd == ex_rs1)) ? 2'b01 :
               (wb_RegWrite  && (wb_rd  != 5'd0) && (wb_rd  == ex_rs1)) ? 2'b10 :
                                                                          2'b00;
```

Same shape for `fwd_b` against `ex_rs2`.

**Priority is not arbitrary:** EX/MEM must win over MEM/WB. If two
in-flight instructions both write the same `rd`, the one in EX/MEM is
younger and holds the correct value. Getting this backwards forwards
stale data with no simulation error — it just computes the wrong answer.
This is the single highest-value directed test in the whole conversion.

**The x0 gate is required, not defensive.** `rv32i_regfile` returns 0 for
`rs == 0` and suppresses writes to `rd == 0`. Without the `!= 5'd0`
check, an instruction with `rd = x0` (a common discard idiom) would
forward its result into a consumer reading x0, which must always be zero.

---

### 14. Mandatory EX-stage result fold

**This is the part that isn't in the textbook version of this design,
because the textbook core doesn't have your 4-way `WBSel`.**

The forwarding unit hands EX/MEM's value to a consumer. In a 3-source
WBSel design that value is always `alu_result`. In yours it is:

| Instruction | Actual writeback value | Is `alu_result` correct? |
|---|---|---|
| R-type, I-type ALU, AUIPC | ALU result | yes |
| `lui` | `imm` | **no** — ALUOp is a don't-care, ALU output is garbage |
| `jal`, `jalr` | `pc_plus_4` | **no** — same problem |
| Load | memory data | not available until MEM |

So forwarding raw `alu_result` breaks `lui`/`jal`/`jalr` followed by a
dependent instruction. Fix it by folding the three non-memory sources
into one value **in EX**, before the EX/MEM register:

```systemverilog
always_comb begin
    case (id_ex.WBSel)
        2'b10:   ex_result = id_ex.pc_plus_4;  // jal/jalr link
        2'b11:   ex_result = id_ex.imm;        // lui
        default: ex_result = alu_result;       // 00 = ALU, 01 = load (fixed up in WB)
    endcase
end
```

Loads are the one case the fold can't cover — that's exactly what the
load-use stall exists for.

Side benefit: EX/MEM and MEM/WB each carry 64 fewer bits, because
`imm` and `pc_plus_4` no longer need to survive to WB.

---

### 15. `rtl/rv32i_hazard_unit.sv`

> **Current design differs.** This section is the original plan: load-use checked in ID
> against the load in EX. The core now checks it one stage later, in EX against the load in
> MEM (or WB with `DMEM_SYNC=1`), from flops only, so the instruction memory's read stays off
> the PC enable; the consumer waits in EX with the same bubbles. See the header of
> `rtl/rv32i_hazard_unit.sv` and the operand refresh in `rtl/rv32i_pipe_id_ex.sv`.

**Ports**

| Direction | Signal | Source |
|---|---|---|
| in | `id_rs1`, `id_rs2` | IF/ID instruction fields |
| in | `id_uses_rs1`, `id_uses_rs2` | `rv32i_control_unit` (or tie to 1'b1) |
| in | `ex_MemRead`, `ex_rd` | ID/EX |
| in | `redirect_taken` | `rv32i_branch_unit` (EX) |
| out | `pc_en`, `if_id_en` | stall controls |
| out | `if_id_flush`, `id_ex_flush` | flush controls |

**Load-use detection:**

```systemverilog
assign load_use = ex_MemRead && (ex_rd != 5'd0) &&
                  ((id_uses_rs1 && (ex_rd == id_rs1)) ||
                   (id_uses_rs2 && (ex_rd == id_rs2)));
```

**Stall/flush resolution — flush must dominate stall:**

```systemverilog
assign pc_en       = redirect_taken || !load_use;
assign if_id_en    = redirect_taken || !load_use;
assign if_id_flush = redirect_taken;
assign id_ex_flush = redirect_taken || load_use;
```

The `redirect_taken ||` term on `pc_en` is the subtle one. If a
load-use stall and a branch redirect fire in the same cycle, the stalled
instructions are wrong-path anyway — the PC must still accept the
redirect target, or the pipeline deadlocks holding a PC that will never
be taken.

**Why load-use needs a stall even though `rv32i_data_mem` is async.**
With `SYNCHRONOUS=0`, memory read data *is* combinationally available
during the MEM cycle, so a MEM→EX same-cycle forward path is logically
possible. Don't build it. That path would be
`EX/MEM reg → rv32i_data_mem address decode → memory array → sign-extend →
forward mux → ALU → EX/MEM reg` in a single cycle, which puts a full
memory access and a full ALU op in series. On Artix-7 that will dominate
your critical path and cost you more in Fmax than the stall costs you in
CPI. Take the 1-cycle bubble.

---

### 16. Bubble / flush semantics

A flushed or bubbled pipeline register must be architecturally inert.
Zeroing the whole struct works with your `rv32i_control_unit`, since all-zero
control is exactly its default case (`RegWrite=0`, `MemRead=0`,
`MemWrite=0`, `Branch=0`, `Jump=0`).

Minimum required to clear: `RegWrite`, `MemWrite`, `MemRead`, `Branch`,
`Jump`, `valid`. Zeroing everything is simpler and equally correct.

For IF/ID specifically you can instead inject `32'h00000013`
(`addi x0, x0, 0`) as the instruction word, which decodes to a real NOP
and reads more clearly in waveforms. Slightly larger, noticeably easier
to debug.

---

## Resulting hazard behavior

| Case | Handling | Penalty |
|---|---|---|
| ALU → ALU, back-to-back | Forward EX/MEM → EX | 0 |
| ALU → ALU, 1 apart | Forward MEM/WB → EX | 0 |
| ALU → ALU, 3 apart | `rv32i_regfile` write-first bypass | 0 |
| `lui`/`jal`/`jalr` → dependent | Forward folded `ex_result` | 0 |
| Load → any use | Stall 1, then forward MEM/WB → EX | 1 cycle |
| Load → store *data* | Same stall (not optimized separately) | 1 cycle |
| Store data (rs2) → any producer | Forward rs2 **before** the ALUSrcB mux | 0 |
| Branch/jump taken | Flush IF/ID + ID/EX | 2 cycles |
| Branch operand from ALU | Forward to EX | 0 |
| Branch operand from load | Load-use stall, then forward | 1 cycle |
| Structural (I-mem vs D-mem) | Already Harvard — separate `rv32i_instr_mem`/`rv32i_data_mem` | none |
| WAR / WAW | Structurally impossible in-order | none |

**The store-data forwarding detail:** `fwd_b` selects the rs2 value
*upstream* of the `ALUSrcB` mux. Stores set `ALUSrcB=1` (address =
rs1 + imm), so the ALU never sees rs2 — but `store_data` must be the
forwarded rs2, not the raw ID-stage read. Wiring `store_data` off the
post-`ALUSrcB` node is a real and easy mistake here.

---

## Testbench work

**Will break and need updating:**

- `tb/tb_datapath.cpp` — results now appear 4 cycles later than the
  driving instruction; needs pipeline drain at end of test.
- `tb/tb_cpu_top.cpp` — same, plus `tests/hand_asm/program1.hex` will
  produce correct final state but at a different cycle count.

**New per-module testbenches (both pure combinational, cheap to write):**

- `tb/tb_forwarding_unit.cpp` — exhaustive over `{ex_rs1, ex_rs2,
  mem_rd, wb_rd}` is 2^20 combinations, entirely feasible. Prioritize
  the double-hazard case (`mem_rd == wb_rd == ex_rs1`) and every x0 case.
- `tb/tb_hazard_unit.cpp` — small enough to be exhaustive. Cover
  `load_use && redirect_taken` simultaneously.
- `tb/tb_branch_unit.cpp` — all six funct3 branch encodings × both flag
  polarities.

**New directed assembly tests under `tests/hand_asm/`:**

1. Forward-priority: two writes to the same `rd` in flight, then a read.
2. Load-use in all four consumer positions (ALU operand, store address,
   store data, branch operand).
3. `jal` / `lui` immediately followed by a dependent instruction —
   catches a missing EX result fold.
4. Taken branch with a load in its shadow — confirms the flush kills the
   load before it drives `dmem_re`.
5. Stall immediately followed by a dependent instruction — catches
   off-by-one in the bubble/forward interaction.
6. Instructions exactly 3 apart with a dependency — catches a missing
   `rv32i_regfile` write-first bypass.

---

## Suggested build order

Each step should pass before starting the next.

1. `rv32i_regfile` write-first bypass + its test — independent of everything
   else, do it first.
2. `rv32i_pc_reg` enable, `rv32i_pc_mux` narrowing, `rv32i_wb_mux` narrowing — small,
   mechanical.
3. Pipeline registers + `rv32i_pkg`, wired with **no** hazard handling.
   Run a hand-written NOP-padded program (5 NOPs between every real
   instruction) and confirm correct results. This proves the rv32i_datapath
   split before hazards are in play.
4. `rv32i_forwarding_unit` + EX result fold. Re-run the padded program, then
   remove padding from ALU-only sequences.
5. `rv32i_branch_unit` + flush logic. Add branch tests.
6. `rv32i_hazard_unit` + load-use stall. Remove all remaining NOP padding.
7. `rv32i_control_unit` `uses_rs1`/`uses_rs2` to eliminate false stalls.

Step 3 is worth not skipping. Bringing up the pipeline registers with
manually padded code separates "did I split the rv32i_datapath correctly" from
"is my hazard logic correct," and those are very different debug
problems to be facing at the same time.

---

## Open decisions

**`rv32i_instr_mem` SYNCHRONOUS=0 vs 1.** Async read keeps IF to one stage
and is right for simulation bring-up. But on Artix-7 it infers
distributed RAM (LUTRAM) rather than block RAM — fine at DEPTH=256,
not fine when you grow it. Switching to `SYNCHRONOUS=1` makes the
instruction arrive one cycle after the PC, which restructures IF (the
BRAM output register effectively *becomes* the IF/ID boundary) and
changes redirect timing. Decide this before you write `constraints/`
and go to Vivado, not after.

**Reset style.** `rv32i_pc_reg` uses async reset (`negedge rst_n`), `rv32i_regfile`
uses sync reset. Pick one for the new pipeline registers and ideally
converge the existing two. Async assert / sync deassert is the
conventional FPGA choice, and Vivado's default synthesis strategy
handles it well.

**`valid` bit.** Not strictly needed for a core with no exceptions, but
carry it anyway. It makes waveform debug dramatically easier (you can
see bubbles directly instead of inferring them from cleared control
bits), and it's the hook you'll need for precise exceptions and CSRs
later.
