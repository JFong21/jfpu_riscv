// rv32i_alu tb - combinational, so no clock anywhere in here
// op encoding has to match rtl/rv32i_alu.sv:
//   0000 ADD  0001 SUB  0010 SLL  0011 SLT  0100 SLTU
//   0101 XOR  0110 SRL  0111 SRA  1000 OR   1001 AND

#include <cstdio>
#include <cstdlib>
#include <random>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vrv32i_alu.h"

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

// written independently of the RTL's ternary chain, so the random loop below has a real oracle
static uint32_t ref_alu(uint32_t a, uint32_t b, uint32_t op) {
    int32_t as = (int32_t)a, bs = (int32_t)b;
    uint32_t shamt = b & 0x1F;

    switch (op) {
    case OP_ADD:  return a + b;
    case OP_SUB:  return a - b;
    case OP_SLL:  return a << shamt;
    case OP_SLT:  return as < bs ? 1 : 0;
    case OP_SLTU: return a  < b  ? 1 : 0;
    case OP_XOR:  return a ^ b;
    case OP_SRL:  return a >> shamt;
    case OP_SRA:  return (uint32_t)(as >> shamt);
    case OP_OR:   return a | b;
    case OP_AND:  return a & b;
    default:      return 0;
    }
}

static int pass_count = 0;
static int fail_count = 0;
static vluint64_t sim_time = 0;

// no flags to check anymore - rv32i_branch_unit does its own compares
static void check(Vrv32i_alu* dut, VerilatedVcdC* tfp,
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

    const char* vcd_path = (argc > 1) ? argv[1] : "waves/rv32i_alu.vcd";

    Vrv32i_alu* dut = new Vrv32i_alu;
    VerilatedVcdC* tfp = new VerilatedVcdC;
    dut->trace(tfp, 99);
    tfp->open(vcd_path);

    check(dut, tfp, 5, 3, OP_ADD, 8, "ADD basic");
    check(dut, tfp, 0, 0, OP_ADD, 0, "ADD 0+0");
    check(dut, tfp, 0xFFFFFFFF, 1, OP_ADD, 0, "ADD wraps to zero");
    check(dut, tfp, 0x7FFFFFFF, 1, OP_ADD, 0x80000000, "ADD signed overflow, no saturation");
    check(dut, tfp, 0xFFFFFFFF, 0xFFFFFFFF, OP_ADD, 0xFFFFFFFE, "ADD -1 + -1");

    check(dut, tfp, 5, 3, OP_SUB, 2, "SUB basic");
    check(dut, tfp, 5, 5, OP_SUB, 0, "SUB equal operands -> zero");
    check(dut, tfp, 3, 5, OP_SUB, 0xFFFFFFFE, "SUB underflow wraps");
    check(dut, tfp, 0, 1, OP_SUB, 0xFFFFFFFF, "SUB 0-1");
    check(dut, tfp, 0x80000000, 1, OP_SUB, 0x7FFFFFFF, "SUB INT_MIN - 1 wraps to INT_MAX");

    check(dut, tfp, 1, 4, OP_SLL, 16, "SLL basic");
    check(dut, tfp, 1, 0, OP_SLL, 1, "SLL shift by 0 is identity");
    check(dut, tfp, 1, 31, OP_SLL, 0x80000000, "SLL into MSB");
    check(dut, tfp, 1, 32, OP_SLL, 1, "SLL shift amount masked to b[4:0] (32 == 0)");
    check(dut, tfp, 1, 33, OP_SLL, 2, "SLL shift amount masked to b[4:0] (33 == 1)");
    check(dut, tfp, 0xFFFFFFFF, 31, OP_SLL, 0x80000000, "SLL all-ones shifted down to MSB");

    // signed compare
    check(dut, tfp, 3, 5, OP_SLT, 1, "SLT 3<5 signed");
    check(dut, tfp, 5, 3, OP_SLT, 0, "SLT 5<3 signed false");
    check(dut, tfp, 5, 5, OP_SLT, 0, "SLT equal operands false");
    check(dut, tfp, 0xFFFFFFFF, 1, OP_SLT, 1, "SLT -1<1 signed");
    check(dut, tfp, 0x80000000, 0x7FFFFFFF, OP_SLT, 1, "SLT INT_MIN<INT_MAX signed");
    check(dut, tfp, 0x7FFFFFFF, 0x80000000, OP_SLT, 0, "SLT INT_MAX<INT_MIN signed false");

    // and the unsigned one, same operands where they disagree
    check(dut, tfp, 0xFFFFFFFF, 1, OP_SLTU, 0, "SLTU 0xFFFFFFFF<1 unsigned false");
    check(dut, tfp, 3, 5, OP_SLTU, 1, "SLTU 3<5 unsigned");
    check(dut, tfp, 5, 5, OP_SLTU, 0, "SLTU equal operands false");
    check(dut, tfp, 0, 0xFFFFFFFF, OP_SLTU, 1, "SLTU 0<0xFFFFFFFF unsigned");

    check(dut, tfp, 0xF0F0F0F0, 0x0F0F0F0F, OP_XOR, 0xFFFFFFFF, "XOR complementary bits");
    check(dut, tfp, 0x12345678, 0x12345678, OP_XOR, 0, "XOR self -> zero");
    check(dut, tfp, 0xDEADBEEF, 0, OP_XOR, 0xDEADBEEF, "XOR with 0 is identity");

    check(dut, tfp, 0x80000000, 4, OP_SRL, 0x08000000, "SRL zero-fills MSB");
    check(dut, tfp, 0xFFFFFFFF, 0, OP_SRL, 0xFFFFFFFF, "SRL shift by 0 is identity");
    check(dut, tfp, 0xFFFFFFFF, 31, OP_SRL, 1, "SRL down to LSB");
    check(dut, tfp, 0x80000000, 32, OP_SRL, 0x80000000, "SRL shift amount masked (32 == 0)");

    // sra sign-extends where srl zero-fills
    check(dut, tfp, 0x80000000, 4, OP_SRA, 0xF8000000, "SRA sign-extends negative");
    check(dut, tfp, 0x00000010, 4, OP_SRA, 0x00000001, "SRA on positive matches SRL");
    check(dut, tfp, 0x80000000, 31, OP_SRA, 0xFFFFFFFF, "SRA all the way fills with sign bit");
    check(dut, tfp, 0x80000000, 0, OP_SRA, 0x80000000, "SRA shift by 0 is identity");
    check(dut, tfp, 0xFFFFFFFF, 33, OP_SRA, 0xFFFFFFFF, "SRA shift amount masked (33 == 1)");

    check(dut, tfp, 0xF0F0F0F0, 0x0F0F0F0F, OP_OR, 0xFFFFFFFF, "OR complementary bits");
    check(dut, tfp, 0x12345678, 0, OP_OR, 0x12345678, "OR with 0 is identity");
    check(dut, tfp, 0x12345678, 0xFFFFFFFF, OP_OR, 0xFFFFFFFF, "OR with all-ones saturates");

    check(dut, tfp, 0xFF00FF00, 0x0FF00FF0, OP_AND, 0x0F000F00, "AND basic");
    check(dut, tfp, 0xAAAAAAAA, 0x55555555, OP_AND, 0, "AND disjoint bits -> zero");
    check(dut, tfp, 0x12345678, 0xFFFFFFFF, OP_AND, 0x12345678, "AND with all-ones is identity");
    check(dut, tfp, 0x12345678, 0, OP_AND, 0, "AND with 0 -> zero");

    // anything outside 0000-1001 hits the ternary chain's default arm
    check(dut, tfp, 0x12345678, 1, 0b1010, 0, "undefined alu_op 1010 -> 0");
    check(dut, tfp, 0x12345678, 1, 0b1111, 0, "undefined alu_op 1111 -> 0");

    // random cross-check against ref_alu
    std::mt19937 rng(argc > 2 ? std::strtoul(argv[2], nullptr, 10) : 1);
    std::uniform_int_distribution<uint32_t> val_dist(0, 0xFFFFFFFFu);
    std::uniform_int_distribution<uint32_t> op_dist(OP_ADD, OP_AND);

    for (int i = 0; i < 5000; i++) {
        uint32_t a = val_dist(rng);
        uint32_t b = val_dist(rng);
        uint32_t op = op_dist(rng);
        char label[32];
        snprintf(label, sizeof(label), "rand[%d]", i);
        check(dut, tfp, a, b, op, ref_alu(a, b, op), label);
    }

    tfp->close();
    delete tfp;
    delete dut;

    printf("\n=== tb_rv32i_alu results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
