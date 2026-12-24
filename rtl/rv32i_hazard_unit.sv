// load-use stalls and redirect flushes
//
// A load's consumer is caught in EX, not in ID. Everything here comes from pipeline flops
// (ID/EX, EX/MEM, MEM/WB), so nothing that steers the PC or the pipeline enables waits on the
// instruction memory's read. With a block-RAM instruction memory (IMEM_SYNC=1) the instruction
// in ID comes straight out of the BRAM, 2.5 ns after the clock, and checking it against the
// load in EX put BRAM -> decode -> register compare -> pc_en in one cycle: the longest path in
// the core (about 11 ns in the detector SoC, estimated). Checking the consumer one stage later
// uses only flops, and costs the same bubbles, because the consumer waits in EX for exactly
// the cycles it used to wait in ID.
//
// The compare itself is done a cycle ahead (rv32i_datapath, "load-use flags"): hit_mem and
// hit_wb are flops that say whether the instruction in EX reads the register of a load in MEM
// or in WB. They are worked out while those instructions are still one stage back (the one in
// ID against the one in EX or MEM), so load_use here is one LUT from flops and the compare's
// depth sits on the flags' D inputs instead of in front of every pipeline enable.
// rv32i_datapath checks them against the direct compare every cycle in simulation and formal.
//
// load_use: the instruction in EX reads a register that a load ahead of it hasn't delivered:
//   - the load is in MEM (its data comes back in WB, see rv32i_dbus), or
//   - LATE_LOAD and the load is in WB. LATE_LOAD is for a block-RAM data memory, and
//     rv32i_datapath sets it from DMEM_SYNC. A load's data then comes out of the BRAM's
//     clock-to-out late in WB, and forwarding it into EX would put BRAM -> load extend ->
//     forward mux -> branch compare -> redirect -> PC enable all in one cycle. So nothing
//     forwards a load out of WB: the consumer waits in EX one more cycle, and ID/EX takes the
//     load's data as it is written (rv32i_datapath, "operand refresh").
// The cost is the same as before: two bubbles for a consumer right behind a load, one for a
// consumer two behind (LATE_LOAD), or one bubble right behind and none two behind (without).
//
// load_use and ex_busy (rv32i_mdu: an M instruction in EX has no result yet) hold IF, ID and
// EX but let MEM and WB drain; rv32i_datapath sends bubbles into EX/MEM meanwhile and the
// instruction in EX commits nothing. Both are all flops.
//
// mem_stall (rv32i_dbus: a Wishbone access is waiting on the bus) freezes everything: no
// stage moves, nothing is flushed, and the redirect waits too (EX doesn't commit while
// frozen, see rv32i_datapath).
//
// refetch (rv32i_datapath, instruction cache): fetch goes back for an instruction that missed,
// so what IF/ID would take is dropped, the same as for a redirect. Only IF/ID: the missed
// instruction already went into EX as a bubble.
//
// A redirect from EX only happens when EX isn't held: a held instruction's branch compare may
// be looking at a stale operand, and hold outranks redirect_taken below. The instruction that
// redirects is the one in EX, so nothing younger needs to be kept.

module rv32i_hazard_unit #(
    parameter LATE_LOAD = 0
)(
    input  logic       ex_valid,
    input  logic       refetch,      // the instruction cache fetches a missed pc again (a flop)
    input  logic       hit_mem,      // EX reads the register the load in MEM writes (a flop)
    input  logic       hit_wb,       // EX reads the register the load in WB writes (a flop, LATE_LOAD)
    input  logic       redirect_taken,
    input  logic       mem_stall,
    input  logic       ex_busy,
    output logic       pc_en,
    output logic       if_id_en,
    output logic       if_id_flush,
    output logic       id_ex_en,
    output logic       id_ex_flush,
    output logic       load_use      // EX waits on a load: hold IF/ID/EX, bubble into EX/MEM
);

    assign load_use = ex_valid && (hit_mem || (LATE_LOAD && hit_wb));

    logic hold;
    assign hold = mem_stall || ex_busy || load_use;

    assign pc_en       = !hold;
    assign if_id_en    = !hold;
    assign if_id_flush = !hold && (redirect_taken || refetch);
    assign id_ex_en    = !hold;
    assign id_ex_flush = !hold && redirect_taken;

endmodule
