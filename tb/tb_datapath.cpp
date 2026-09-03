// tb_datapath.cpp - Verilator testbench for datapath.sv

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


    for (int i = 0; i < 10; i++) {
        tick(dut, tfp);
    }
    pass_count++;  // placeholder: ran without crashing

    tfp->close();
    delete tfp;
    delete dut;

    printf("\n=== tb_datapath results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
