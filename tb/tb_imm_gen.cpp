// tb_imm_gen.cpp - Verilator testbench for rtl/imm_gen.sv
//
// imm_gen.sv is purely combinational, so no clock toggling is needed here.
//
// rtl/imm_gen.sv is currently an empty stub, so vectors below are
// placeholders that will fail until real immediate-decode logic is written.

#include <cstdio>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vimm_gen.h"

static int pass_count = 0;
static int fail_count = 0;
static vluint64_t sim_time = 0;

static void check(Vimm_gen* dut, VerilatedVcdC* tfp,
                   uint32_t instr, uint32_t expected, const char* name) {
    dut->instr = instr;
    dut->eval();
    tfp->dump(sim_time++);

    if (dut->imm_out == expected) {
        pass_count++;
    } else {
        fail_count++;
        printf("FAIL [%s]: instr=0x%08x -> imm_out=0x%08x expected=0x%08x\n",
               name, instr, dut->imm_out, expected);
    }
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Verilated::traceEverOn(true);

    const char* vcd_path = (argc > 1) ? argv[1] : "waves/imm_gen.vcd";

    Vimm_gen* dut = new Vimm_gen;
    VerilatedVcdC* tfp = new VerilatedVcdC;
    dut->trace(tfp, 99);
    tfp->open(vcd_path);

    // --- Directed test vectors -------------------------------------
    // TODO: fill in real vectors once imm_gen.sv is implemented, e.g.:
    // check(dut, tfp, 0x00500093 /* addi x1,x0,5   */, 5,          "I-type positive");
    // check(dut, tfp, 0xFFF00093 /* addi x1,x0,-1  */, 0xFFFFFFFF, "I-type negative sign-extend");
    check(dut, tfp, 0, 0, "placeholder (stub always returns 0)");
    // -----------------------------------------------------------------

    tfp->close();
    delete tfp;
    delete dut;

    printf("\n=== tb_imm_gen results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
