// tb_alu.cpp - Verilator testbench for rtl/alu.sv
//
// alu.sv is purely combinational, so no clock toggling is needed here.
// Drive inputs, call eval(), compare against expected results.
//
// rtl/alu.sv is currently an empty stub, so all vectors below are
// placeholders that will fail until real ALU logic is written - that's
// expected at this stage of the project.

#include <cstdio>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Valu.h"

static int pass_count = 0;
static int fail_count = 0;
static vluint64_t sim_time = 0;

static void check(Valu* dut, VerilatedVcdC* tfp,
                   uint32_t a, uint32_t b, uint32_t op,
                   uint32_t expected_result, const char* name) {
    dut->a      = a;
    dut->b      = b;
    dut->alu_op = op;
    dut->eval();
    tfp->dump(sim_time++);

    if (dut->result == expected_result) {
        pass_count++;
    } else {
        fail_count++;
        printf("FAIL [%s]: a=0x%08x b=0x%08x alu_op=%u -> result=0x%08x expected=0x%08x\n",
               name, a, b, op, dut->result, expected_result);
    }
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Verilated::traceEverOn(true);

    const char* vcd_path = (argc > 1) ? argv[1] : "waves/alu.vcd";

    Valu* dut = new Valu;
    VerilatedVcdC* tfp = new VerilatedVcdC;
    dut->trace(tfp, 99);
    tfp->open(vcd_path);

    // --- Directed test vectors -------------------------------------
    // TODO: fill in real vectors once alu_op encoding is finalized in
    // rtl/alu.sv, e.g.:
    // check(dut, tfp, 5, 3, 0b0000, 8,          "ADD");
    // check(dut, tfp, 5, 3, 0b0001, 2,          "SUB");
    // check(dut, tfp, 0xF0F0F0F0, 0x0F0F0F0F, 0b1000, 0xFFFFFFFF, "OR");
    check(dut, tfp, 0, 0, 0, 0, "placeholder (stub always returns 0)");
    // -----------------------------------------------------------------

    tfp->close();
    delete tfp;
    delete dut;

    printf("\n=== tb_alu results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
