// ID/EX boundary. flush and bubble are the same thing here - all-zero control
// is already rv32i_control_unit's inactive default
//
// the flush reaches the control bits only, and the payload rides through it
// untouched. Nothing acts on that payload once RegWrite/MemRead/MemWrite/Branch/
// Jump are low: rd is gated by RegWrite, funct3 by MemRead/MemWrite, and rs1/rs2
// only steer a forwarding mux whose result is discarded with the rest of the
// bubble. So the bits are garbage for a cycle, and inert.
//
// that matters because redirect_taken resolves late in EX - it is the last thing
// on the longest path in the design. Driving it into all 193 bits put a LUT and a
// ~190-load net at the end of that path; against the eight control bits it's a
// short net into flops that were going to need the logic anyway. The payload flops
// come out with no control set at all.
//
// operand refresh: while EX is held on a load (rv32i_hazard_unit load_use), the instruction
// there keeps its place but the producers ahead of it drain out of MEM and WB, and with them
// the values the forwarding mux was giving it. upd1/upd2 write what WB writes to the register
// file into rs1_val/rs2_val as it leaves, so the held instruction ends up with the same
// operands the register file would now give it. upd_val is WB's data, all flops and the data
// memory's read; nothing on the EX paths.

module rv32i_pipe_id_ex import rv32i_pkg::*; (
    input  logic   clk,
    input  logic   rst_n,
    input  logic   en,
    input  logic   flush,
    input  id_ex_t d,
    input  logic        upd1,       // held: rs1_val <= upd_val
    input  logic        upd2,       // held: rs2_val <= upd_val
    input  logic [31:0] upd_val,
    output id_ex_t q
);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            q <= '0;
        end else begin
            if (en) q <= d;
            else begin
                if (upd1) q.rs1_val <= upd_val;
                if (upd2) q.rs2_val <= upd_val;
            end

            // after the en, so a flush still wins when both land together
            if (flush) begin
                q.RegWrite <= 1'b0;
                q.MemRead  <= 1'b0;
                q.MemWrite <= 1'b0;
                q.Branch   <= 1'b0;
                q.Jump     <= 1'b0;
                q.bp_pt    <= 1'b0;
                q.bp_rp    <= 1'b0;
                q.WBSel    <= 2'b00;
                q.valid    <= 1'b0;
            end
        end
    end

endmodule
