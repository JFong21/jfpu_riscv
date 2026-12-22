// load-use stalls and redirect flushes
//
// LATE_LOAD=1 is for a block-RAM data memory, and rv32i_datapath sets it from DMEM_SYNC.
// A load's data then comes out of the BRAM's clock-to-out late in WB, and forwarding it
// into EX put BRAM -> load extend -> forward mux -> branch compare -> redirect -> PC/IF-ID
// enable all in one cycle. That path missed 100 MHz by 0.7-1.4 ns post-route.
// So a consumer that is two behind a load also waits, here in ID, until the load reaches WB
// and the register file's write-first bypass hands it the data. Nothing forwards a load
// out of WB any more, which lets rv32i_datapath cut that path out of the mux altogether.
// The cost is one more bubble: two for a consumer right behind a load, one for a
// consumer two behind.
//
// ex_busy (rv32i_mdu: an M instruction in EX has no result yet) holds IF, ID and EX but lets
// MEM and WB drain; rv32i_datapath sends bubbles into EX/MEM meanwhile. It is all flops, and
// nothing redirects while it is high (the instruction in EX is the M one, and it commits
// nothing until its result is in).
//
// mem_stall (rv32i_dbus: a Wishbone access is waiting on the bus) freezes everything: no
// stage moves, nothing is flushed, and the redirect waits too (EX doesn't commit while
// frozen, see rv32i_datapath). It outranks both the load-use stall and the redirect.

module rv32i_hazard_unit #(
    parameter LATE_LOAD = 0
)(
    input  logic [4:0] id_rs1,
    input  logic [4:0] id_rs2,
    input  logic       id_uses_rs1,
    input  logic       id_uses_rs2,
    input  logic       ex_MemRead,
    input  logic [4:0] ex_rd,
    input  logic       mem_MemRead,  // only looked at with LATE_LOAD
    input  logic [4:0] mem_rd,
    input  logic       redirect_taken,
    input  logic       mem_stall,
    input  logic       ex_busy,
    output logic       pc_en,
    output logic       if_id_en,
    output logic       if_id_flush,
    output logic       id_ex_en,
    output logic       id_ex_flush,
    output logic       load_use      // raw stall, no redirect in it - IMEM_SYNC steers rv32i_instr_mem's address off this
);

    // no MEM->EX bypass on purpose, so a load's consumer just waits a cycle
    logic ex_hit, mem_hit;
    assign ex_hit  = ex_MemRead && (ex_rd != 5'd0) &&
                     ((id_uses_rs1 && (ex_rd == id_rs1)) ||
                      (id_uses_rs2 && (ex_rd == id_rs2)));
    assign mem_hit = LATE_LOAD && mem_MemRead && (mem_rd != 5'd0) &&
                     ((id_uses_rs1 && (mem_rd == id_rs1)) ||
                      (id_uses_rs2 && (mem_rd == id_rs2)));
    assign load_use = ex_hit || mem_hit;

    // redirect outranks the stall - whatever's stalled is wrong-path anyway,
    // and holding the PC would deadlock on a target that never gets fetched
    logic hold;
    assign hold = mem_stall || ex_busy;

    assign pc_en       = !hold && (redirect_taken || !load_use);
    assign if_id_en    = !hold && (redirect_taken || !load_use);
    assign if_id_flush = !hold && redirect_taken;
    assign id_ex_en    = !hold;
    assign id_ex_flush = !hold && (redirect_taken || load_use);

endmodule
