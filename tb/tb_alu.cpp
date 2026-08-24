// tb_alu.cpp - Verilator testbench for rtl/alu.sv
//
// alu.sv is purely combinational, so no clock toggling is needed here.
// Drive inputs, call eval(), compare against expected results.
//
// alu_op encoding (must match rtl/alu.sv):
//   0000 ADD   0001 SUB    0010 SLL   0011 SLT
//   0100 SLTU  0101 XOR    0110 SRL   0111 SRA
//   1000 OR    1001 AND

#include <cstdio>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Valu.h"

enum : uint32_t {
    OP_ADD  = 0b0000,
    OP_SUB  = 0b0001,
    OP_SLL  = 0b0010,
    OP_SLT  = 0b0011,
    OP_SLTU = 0b0100,
    OP_XOR  = 0b0101,
    OP_SRL  = 0b0110,
    OP_SRA  = 0b0111,
    OP_OR   = 0b1000,
    OP_AND  = 0b1001,
};

static int pass_count = 0;
static int fail_count = 0;
static vluint64_t sim_time = 0;

// Drives (a, b, alu_op), evals, and checks both `result` and the `zero`
// flag (zero must always equal (result == 0), so this is checked on
// every vector rather than needing a separate parameter for it).
static void check(Valu* dut, VerilatedVcdC* tfp,
                   uint32_t a, uint32_t b, uint32_t op,
                   uint32_t expected_result, const char* name) {
    dut->a      = a;
    dut->b      = b;
    dut->alu_op = op;
    dut->eval();
    tfp->dump(sim_time++);

    bool ok = true;
    if (dut->result != expected_result) {
        printf("FAIL [%s]: a=0x%08x b=0x%08x alu_op=%u -> result=0x%08x expected=0x%08x\n",
               name, a, b, op, dut->result, expected_result);
        ok = false;
    }
    uint32_t expected_zero = (expected_result == 0) ? 1 : 0;
    if (dut->zero != expected_zero) {
        printf("FAIL [%s]: zero=%u expected=%u (result=0x%08x)\n",
               name, dut->zero, expected_zero, dut->result);
        ok = false;
    }
    ok ? pass_count++ : fail_count++;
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

    // ADD
    check(dut, tfp, 5, 3, OP_ADD, 8, "ADD basic");
    check(dut, tfp, 0xFFFFFFFF, 1, OP_ADD, 0, "ADD wraps to zero (tests zero flag)");

    // SUB
    check(dut, tfp, 5, 3, OP_SUB, 2, "SUB basic");
    check(dut, tfp, 5, 5, OP_SUB, 0, "SUB equal operands -> zero");
    check(dut, tfp, 3, 5, OP_SUB, 0xFFFFFFFE, "SUB underflow wraps");

    // SLL
    check(dut, tfp, 1, 4, OP_SLL, 16, "SLL basic");
    check(dut, tfp, 1, 31, OP_SLL, 0x80000000, "SLL into MSB");
    check(dut, tfp, 1, 32, OP_SLL, 1, "SLL shift amount masked to b[4:0] (32 == 0)");

    // SLT (signed)
    check(dut, tfp, 3, 5, OP_SLT, 1, "SLT 3<5 signed");
    check(dut, tfp, 5, 3, OP_SLT, 0, "SLT 5<3 signed false");
    check(dut, tfp, 0xFFFFFFFF, 1, OP_SLT, 1, "SLT -1<1 signed");

    // SLTU (unsigned)
    check(dut, tfp, 0xFFFFFFFF, 1, OP_SLTU, 0, "SLTU 0xFFFFFFFF<1 unsigned false");
    check(dut, tfp, 3, 5, OP_SLTU, 1, "SLTU 3<5 unsigned");

    // XOR
    check(dut, tfp, 0xF0F0F0F0, 0x0F0F0F0F, OP_XOR, 0xFFFFFFFF, "XOR complementary bits");
    check(dut, tfp, 0x12345678, 0x12345678, OP_XOR, 0, "XOR self -> zero");

    // SRL (logical)
    check(dut, tfp, 0x80000000, 4, OP_SRL, 0x08000000, "SRL zero-fills MSB");

    // SRA (arithmetic, sign-extends)
    check(dut, tfp, 0x80000000, 4, OP_SRA, 0xF8000000, "SRA sign-extends negative");
    check(dut, tfp, 0x00000010, 4, OP_SRA, 0x00000001, "SRA on positive matches SRL");

    // OR
    check(dut, tfp, 0xF0F0F0F0, 0x0F0F0F0F, OP_OR, 0xFFFFFFFF, "OR complementary bits");

    // AND
    check(dut, tfp, 0xFF00FF00, 0x0FF00FF0, OP_AND, 0x0F000F00, "AND basic");
    check(dut, tfp, 0xAAAAAAAA, 0x55555555, OP_AND, 0, "AND disjoint bits -> zero");

    // -----------------------------------------------------------------

    tfp->close();
    delete tfp;
    delete dut;

    printf("\n=== tb_alu results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
