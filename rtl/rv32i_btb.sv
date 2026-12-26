// branch target buffer: predicts taken branches and jal in IF, so a correctly predicted one
// costs no bubbles instead of two (docs/branch_prediction.md)
//
// ENTRIES direct-mapped entries, indexed by pc[IDX+1:2]. Each one holds:
//   tag   the rest of the pc, all of it: a hit is always the exact instruction that was put in
//   off   the instruction's offset, imm[20:2] (a branch's 13-bit offset sign-extends into it).
//         IF adds it to the pc for the predicted target; ID checks it against the decoded imm
//   ctr   a 2-bit saturating counter: predict taken when it is 2 or 3. jal counts up like an
//         always-taken branch, so it is predicted from its second fetch on
// The entries sit in distributed RAM read without a clock (RAM32M on Artix-7). The valid
// bits are flops, so reset empties the table.
//
// Nothing here has to be right. Every prediction is checked in EX (rv32i_datapath, "branch
// prediction"): a wrong guess costs the same two bubbles as an unpredicted taken branch did.
// jalr is never put in (its target is a register), and only a retired taken branch or jal is.
//
// Updates are registered: EX hands over what it found at the end of the cycle, and the table
// is written on the next edge. That keeps the branch compare (the latest signal in EX) off
// the RAM's write enable. An entry with an update waiting reads as a miss, so IF never uses
// what is about to change.

module rv32i_btb #(
    parameter int ENTRIES = 32,         // a power of two, at least 2
    parameter int PORTS   = 1           // 2: a second lookup (pc2), for the dual-issue core's
                                        // second fetch slot. Same table, another read of it
)(
    input  logic        clk,
    input  logic        rst_n,

    // lookup, in IF
    input  logic [31:0] pc,
    output logic        hit,            // the table has this pc
    output logic        taken,          // ... and its counter says taken
    output logic [1:0]  ctr,
    output logic [18:0] off,            // imm[20:2]
    output logic [31:0] target,         // pc + imm

    // the second lookup (PORTS = 2), the same outputs for pc2
    input  logic [31:0] pc2,
    output logic        hit2,
    output logic        taken2,
    output logic [1:0]  ctr2,
    output logic [18:0] off2,
    output logic [31:0] target2,

    // update, from EX (registered here)
    input  logic        upd_en,         // write an entry, or drop one
    input  logic        upd_drop,       // clear the entry's valid bit instead of writing it
    input  logic [31:0] upd_pc,
    input  logic [18:0] upd_off,
    input  logic [1:0]  upd_ctr
);

    localparam int IDX = $clog2(ENTRIES);
    localparam int TW  = 30 - IDX;      // tag: pc[31:IDX+2]

    typedef struct packed {
        logic [TW-1:0] tag;
        logic [18:0]   off;
        logic [1:0]    ctr;
    } entry_t;

    entry_t             mem [ENTRIES];
    logic [ENTRIES-1:0] valid;

    // the registered update
    logic           w_en, w_drop;
    logic [IDX-1:0] w_idx;
    entry_t         w_ent;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            w_en   <= 1'b0;
            w_drop <= 1'b0;
            w_idx  <= '0;
            w_ent  <= '0;
        end else begin
            w_en   <= upd_en;
            w_drop <= upd_drop;
            w_idx  <= upd_pc[IDX+1:2];
            w_ent  <= '{tag: upd_pc[31:IDX+2], off: upd_off, ctr: upd_ctr};
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)    valid        <= '0;
        else if (w_en) valid[w_idx] <= !w_drop;
    end

    // no reset on the RAM itself: valid covers it
    always_ff @(posedge clk)
        if (w_en && !w_drop) mem[w_idx] <= w_ent;

    // lookup
    logic [IDX-1:0] r_idx;
    entry_t         r_ent;
    assign r_idx = pc[IDX+1:2];
    assign r_ent = mem[r_idx];

    assign hit    = valid[r_idx] && (r_ent.tag == pc[31:IDX+2]) && !(w_en && w_idx == r_idx);
    assign taken  = hit && r_ent.ctr[1];
    assign ctr    = r_ent.ctr;
    assign off    = r_ent.off;
    assign target = pc + {{11{r_ent.off[18]}}, r_ent.off, 2'b00};

    generate
        if (PORTS > 1) begin : g_port2
            logic [IDX-1:0] r_idx2;
            entry_t         r_ent2;
            assign r_idx2  = pc2[IDX+1:2];
            assign r_ent2  = mem[r_idx2];
            assign hit2    = valid[r_idx2] && (r_ent2.tag == pc2[31:IDX+2]) && !(w_en && w_idx == r_idx2);
            assign taken2  = hit2 && r_ent2.ctr[1];
            assign ctr2    = r_ent2.ctr;
            assign off2    = r_ent2.off;
            assign target2 = pc2 + {{11{r_ent2.off[18]}}, r_ent2.off, 2'b00};
        end else begin : g_no_port2
            assign hit2    = 1'b0;
            assign taken2  = 1'b0;
            assign ctr2    = 2'b00;
            assign off2    = '0;
            assign target2 = '0;
        end
    endgenerate

endmodule
