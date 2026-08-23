// tb_datapath.cpp - Verilator testbench for rtl/datapath.sv
//
// datapath.sv is the integration point for pc_reg/alu/regfile/imm_gen/
// control_unit and is clocked, so this testbench toggles a mock clock.
//
// rtl/datapath.sv is currently an empty stub with no submodules wired up,
// so this just exercises reset + a few free-running cycles. Once the
// individual modules are implemented and integrated (see README.md build
// order), feed a hand-assembled instruction stream via imem_rdata and add
// directed checks against dmem_addr/dmem_wdata/dmem_we.

#include <cstdio>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vdatapath.h"

static int pass_count = 0;
static int fail_count = 0;
static vluint64_t sim_time = 0;

static void tick(Vdatapath* dut, VerilatedVcdC* tfp) {
    dut->clk = 0; dut->eval(); tfp->dump(sim_time++);
    dut->clk = 1; dut->eval(); tfp->dump(sim_time++);
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Verilated::traceEverOn(true);

    const char* vcd_path = (argc > 1) ? argv[1] : "waves/datapath.vcd";

    Vdatapath* dut = new Vdatapath;
    VerilatedVcdC* tfp = new VerilatedVcdC;
    dut->trace(tfp, 99);
    tfp->open(vcd_path);

    // Reset
    dut->rst_n      = 0;
    dut->imem_rdata = 0;
    dut->dmem_rdata = 0;
    tick(dut, tfp);
    dut->rst_n = 1;

    // --- Directed test program ---------------------------------------
    // TODO: once datapath.sv is implemented, load a hand-assembled hex
    // program (see tests/hand_asm/) into a mock imem, step the clock, and
    // check register/memory state after each instruction retires.
    for (int i = 0; i < 10; i++) {
        tick(dut, tfp);
    }
    pass_count++;  // placeholder: ran without crashing
    // -------------------------------------------------------------------

    tfp->close();
    delete tfp;
    delete dut;

    printf("\n=== tb_datapath results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
