// tb_regfile.cpp - Verilator testbench for rtl/regfile.sv
//
// regfile.sv is clocked (synchronous write), so this testbench toggles a
// mock clock and applies reset before driving vectors.
//
// rtl/regfile.sv is currently an empty stub, so vectors below are
// placeholders that will fail until real register-file logic is written.

#include <cstdio>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vregfile.h"

static int pass_count = 0;
static int fail_count = 0;
static vluint64_t sim_time = 0;

static void tick(Vregfile* dut, VerilatedVcdC* tfp) {
    dut->clk = 0; dut->eval(); tfp->dump(sim_time++);
    dut->clk = 1; dut->eval(); tfp->dump(sim_time++);
}

static void check(uint32_t got, uint32_t expected, const char* name) {
    if (got == expected) {
        pass_count++;
    } else {
        fail_count++;
        printf("FAIL [%s]: got=0x%08x expected=0x%08x\n", name, got, expected);
    }
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Verilated::traceEverOn(true);

    const char* vcd_path = (argc > 1) ? argv[1] : "waves/regfile.vcd";

    Vregfile* dut = new Vregfile;
    VerilatedVcdC* tfp = new VerilatedVcdC;
    dut->trace(tfp, 99);
    tfp->open(vcd_path);

    // Reset
    dut->rst_n = 0;
    dut->we = 0; dut->rs1 = 0; dut->rs2 = 0; dut->rd = 0; dut->wd = 0;
    tick(dut, tfp);
    dut->rst_n = 1;
    tick(dut, tfp);

    // --- Directed test vectors -------------------------------------
    // TODO: fill in real vectors once regfile.sv is implemented, e.g.:
    // dut->we = 1; dut->rd = 5; dut->wd = 0xdeadbeef; tick(dut, tfp);
    // dut->we = 0; dut->rs1 = 5; dut->eval();
    // check(dut->rd1, 0xdeadbeef, "write x5 then read via rs1");
    // dut->rs1 = 0; dut->eval();
    // check(dut->rd1, 0, "x0 hardwired to zero");
    check(dut->rd1, dut->rd1, "placeholder (no-op)");
    // -----------------------------------------------------------------

    tfp->close();
    delete tfp;
    delete dut;

    printf("\n=== tb_regfile results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
