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
#include <cstdlib>
#include <random>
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

struct AluExpect { uint32_t result; uint32_t less_than; };

// Independent reference impl, not derived from the RTL's ternary chain - a real oracle for the random loop below.
static AluExpect ref_alu(uint32_t a, uint32_t b, uint32_t op) {
    int32_t as = (int32_t)a, bs = (int32_t)b;
    uint32_t shamt = b & 0x1F;
    uint32_t lt_signed   = as < bs ? 1 : 0;
    uint32_t lt_unsigned = a  < b  ? 1 : 0;

    switch (op) {
    case OP_ADD:  return { a + b, 0 };
    case OP_SUB:  return { a - b, 0 };
    case OP_SLL:  return { a << shamt, 0 };
    case OP_SLT:  return { lt_signed, lt_signed };
    case OP_SLTU: return { lt_unsigned, lt_unsigned };
    case OP_XOR:  return { a ^ b, 0 };
    case OP_SRL:  return { a >> shamt, 0 };
    case OP_SRA:  return { (uint32_t)(as >> shamt), 0 };
    case OP_OR:   return { a | b, 0 };
    case OP_AND:  return { a & b, 0 };
    default:      return { 0, 0 };
    }
}

static int pass_count = 0;
static int fail_count = 0;
static vluint64_t sim_time = 0;

// Checks result, zero (always == result==0, so no separate param for it),
// and less_than (only meaningful for SLT/SLTU, so it's passed in explicitly).
static void check(Valu* dut, VerilatedVcdC* tfp,
                   uint32_t a, uint32_t b, uint32_t op,
                   uint32_t expected_result, uint32_t expected_less_than,
                   const char* name) {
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
    if (dut->less_than != expected_less_than) {
        printf("FAIL [%s]: less_than=%u expected=%u (result=0x%08x)\n",
               name, dut->less_than, expected_less_than, dut->result);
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

    // ADD
    check(dut, tfp, 5, 3, OP_ADD, 8, 0, "ADD basic");
    check(dut, tfp, 0, 0, OP_ADD, 0, 0, "ADD 0+0");
    check(dut, tfp, 0xFFFFFFFF, 1, OP_ADD, 0, 0, "ADD wraps to zero (tests zero flag)");
    check(dut, tfp, 0x7FFFFFFF, 1, OP_ADD, 0x80000000, 0, "ADD signed overflow, no saturation");
    check(dut, tfp, 0xFFFFFFFF, 0xFFFFFFFF, OP_ADD, 0xFFFFFFFE, 0, "ADD -1 + -1");

    // SUB
    check(dut, tfp, 5, 3, OP_SUB, 2, 0, "SUB basic");
    check(dut, tfp, 5, 5, OP_SUB, 0, 0, "SUB equal operands -> zero");
    check(dut, tfp, 3, 5, OP_SUB, 0xFFFFFFFE, 0, "SUB underflow wraps");
    check(dut, tfp, 0, 1, OP_SUB, 0xFFFFFFFF, 0, "SUB 0-1");
    check(dut, tfp, 0x80000000, 1, OP_SUB, 0x7FFFFFFF, 0, "SUB INT_MIN - 1 wraps to INT_MAX");

    // SLL
    check(dut, tfp, 1, 4, OP_SLL, 16, 0, "SLL basic");
    check(dut, tfp, 1, 0, OP_SLL, 1, 0, "SLL shift by 0 is identity");
    check(dut, tfp, 1, 31, OP_SLL, 0x80000000, 0, "SLL into MSB");
    check(dut, tfp, 1, 32, OP_SLL, 1, 0, "SLL shift amount masked to b[4:0] (32 == 0)");
    check(dut, tfp, 1, 33, OP_SLL, 2, 0, "SLL shift amount masked to b[4:0] (33 == 1)");
    check(dut, tfp, 0xFFFFFFFF, 31, OP_SLL, 0x80000000, 0, "SLL all-ones shifted down to MSB");

    // SLT (signed)
    check(dut, tfp, 3, 5, OP_SLT, 1, 1, "SLT 3<5 signed");
    check(dut, tfp, 5, 3, OP_SLT, 0, 0, "SLT 5<3 signed false");
    check(dut, tfp, 5, 5, OP_SLT, 0, 0, "SLT equal operands false");
    check(dut, tfp, 0xFFFFFFFF, 1, OP_SLT, 1, 1, "SLT -1<1 signed");
    check(dut, tfp, 0x80000000, 0x7FFFFFFF, OP_SLT, 1, 1, "SLT INT_MIN<INT_MAX signed");
    check(dut, tfp, 0x7FFFFFFF, 0x80000000, OP_SLT, 0, 0, "SLT INT_MAX<INT_MIN signed false");

    // SLTU (unsigned)
    check(dut, tfp, 0xFFFFFFFF, 1, OP_SLTU, 0, 0, "SLTU 0xFFFFFFFF<1 unsigned false");
    check(dut, tfp, 3, 5, OP_SLTU, 1, 1, "SLTU 3<5 unsigned");
    check(dut, tfp, 5, 5, OP_SLTU, 0, 0, "SLTU equal operands false");
    check(dut, tfp, 0, 0xFFFFFFFF, OP_SLTU, 1, 1, "SLTU 0<0xFFFFFFFF unsigned");

    // XOR
    check(dut, tfp, 0xF0F0F0F0, 0x0F0F0F0F, OP_XOR, 0xFFFFFFFF, 0, "XOR complementary bits");
    check(dut, tfp, 0x12345678, 0x12345678, OP_XOR, 0, 0, "XOR self -> zero");
    check(dut, tfp, 0xDEADBEEF, 0, OP_XOR, 0xDEADBEEF, 0, "XOR with 0 is identity");

    // SRL (logical)
    check(dut, tfp, 0x80000000, 4, OP_SRL, 0x08000000, 0, "SRL zero-fills MSB");
    check(dut, tfp, 0xFFFFFFFF, 0, OP_SRL, 0xFFFFFFFF, 0, "SRL shift by 0 is identity");
    check(dut, tfp, 0xFFFFFFFF, 31, OP_SRL, 1, 0, "SRL down to LSB");
    check(dut, tfp, 0x80000000, 32, OP_SRL, 0x80000000, 0, "SRL shift amount masked (32 == 0)");

    // SRA (arithmetic, sign-extends)
    check(dut, tfp, 0x80000000, 4, OP_SRA, 0xF8000000, 0, "SRA sign-extends negative");
    check(dut, tfp, 0x00000010, 4, OP_SRA, 0x00000001, 0, "SRA on positive matches SRL");
    check(dut, tfp, 0x80000000, 31, OP_SRA, 0xFFFFFFFF, 0, "SRA all the way fills with sign bit");
    check(dut, tfp, 0x80000000, 0, OP_SRA, 0x80000000, 0, "SRA shift by 0 is identity");
    check(dut, tfp, 0xFFFFFFFF, 33, OP_SRA, 0xFFFFFFFF, 0, "SRA shift amount masked (33 == 1)");

    // OR
    check(dut, tfp, 0xF0F0F0F0, 0x0F0F0F0F, OP_OR, 0xFFFFFFFF, 0, "OR complementary bits");
    check(dut, tfp, 0x12345678, 0, OP_OR, 0x12345678, 0, "OR with 0 is identity");
    check(dut, tfp, 0x12345678, 0xFFFFFFFF, OP_OR, 0xFFFFFFFF, 0, "OR with all-ones saturates");

    // AND
    check(dut, tfp, 0xFF00FF00, 0x0FF00FF0, OP_AND, 0x0F000F00, 0, "AND basic");
    check(dut, tfp, 0xAAAAAAAA, 0x55555555, OP_AND, 0, 0, "AND disjoint bits -> zero");
    check(dut, tfp, 0x12345678, 0xFFFFFFFF, OP_AND, 0x12345678, 0, "AND with all-ones is identity");
    check(dut, tfp, 0x12345678, 0, OP_AND, 0, 0, "AND with 0 -> zero");

    // alu_op outside 0000-1001 falls through to the ternary chain's default arm
    check(dut, tfp, 0x12345678, 1, 0b1010, 0, 0, "undefined alu_op 1010 -> 0");
    check(dut, tfp, 0x12345678, 1, 0b1111, 0, 0, "undefined alu_op 1111 -> 0");

    // Randomized cross-check against an independent reference model
    std::mt19937 rng(argc > 2 ? std::strtoul(argv[2], nullptr, 10) : 1);
    std::uniform_int_distribution<uint32_t> val_dist(0, 0xFFFFFFFFu);
    std::uniform_int_distribution<uint32_t> op_dist(OP_ADD, OP_AND);

    for (int i = 0; i < 5000; i++) {
        uint32_t a = val_dist(rng);
        uint32_t b = val_dist(rng);
        uint32_t op = op_dist(rng);
        AluExpect exp = ref_alu(a, b, op);
        char label[32];
        snprintf(label, sizeof(label), "rand[%d]", i);
        check(dut, tfp, a, b, op, exp.result, exp.less_than, label);
    }

    tfp->close();
    delete tfp;
    delete dut;

    printf("\n=== tb_alu results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
