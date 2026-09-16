// load-use stalls and redirect flushes

module rv32i_hazard_unit (
    input  logic [4:0] id_rs1,
    input  logic [4:0] id_rs2,
    input  logic       id_uses_rs1,
    input  logic       id_uses_rs2,
    input  logic       ex_MemRead,
    input  logic [4:0] ex_rd,
    input  logic       redirect_taken,
    output logic       pc_en,
    output logic       if_id_en,
    output logic       if_id_flush,
    output logic       id_ex_flush,
    output logic       load_use      // raw stall, no redirect in it - IMEM_SYNC steers rv32i_instr_mem's address off this
);

    // no MEM->EX bypass on purpose, so a load's consumer just waits a cycle
    assign load_use = ex_MemRead && (ex_rd != 5'd0) &&
                      ((id_uses_rs1 && (ex_rd == id_rs1)) ||
                       (id_uses_rs2 && (ex_rd == id_rs2)));

    // redirect outranks the stall - whatever's stalled is wrong-path anyway,
    // and holding the PC would deadlock on a target that never gets fetched
    assign pc_en       = redirect_taken || !load_use;
    assign if_id_en    = redirect_taken || !load_use;
    assign if_id_flush = redirect_taken;
    assign id_ex_flush = redirect_taken || load_use;

endmodule
