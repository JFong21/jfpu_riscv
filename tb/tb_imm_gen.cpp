// tb_imm_gen.cpp - Verilator testbench for rtl/imm_gen.sv
// Combinational module, no clock needed.

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vimm_gen.h"

enum : uint32_t { ITYPE = 0, STYPE = 1, BTYPE = 2, UTYPE = 3, JTYPE = 4 };

static uint32_t bits(uint32_t x, int hi, int lo) {
    return (x >> lo) & ((1u << (hi - lo + 1)) - 1);
}

static int32_t sign_extend(uint32_t v, int width) {
    uint32_t m = 1u << (width - 1);
    return (int32_t)((v ^ m) - m);
}

// Independent reference implementation - deliberately not derived from the
// RTL's bit-slicing, so it acts as a real oracle.
static uint32_t ref_imm(uint32_t instr, uint32_t format) {
    switch (format) {
    case ITYPE:
        return (uint32_t)((int32_t)instr >> 20);
    case STYPE: {
        uint32_t v = (bits(instr, 31, 25) << 5) | bits(instr, 11, 7);
        return (uint32_t)sign_extend(v, 12);
    }
    case BTYPE: {
        uint32_t v = (bits(instr, 31, 31) << 12) | (bits(instr, 7, 7) << 11) |
                     (bits(instr, 30, 25) << 5) | (bits(instr, 11, 8) << 1);
        return (uint32_t)sign_extend(v, 13);
    }
    case UTYPE:
        return instr & 0xFFFFF000u;
    case JTYPE: {
        uint32_t v = (bits(instr, 31, 31) << 20) | (bits(instr, 19, 12) << 12) |
                     (bits(instr, 20, 20) << 11) | (bits(instr, 30, 21) << 1);
        return (uint32_t)sign_extend(v, 21);
    }
    default:
        return 0;
    }
}

static int pass_count = 0;
static int fail_count = 0;
static vluint64_t sim_time = 0;

static void check(Vimm_gen* dut, VerilatedVcdC* tfp,
                   uint32_t instr, uint32_t format, uint32_t expected, const char* name) {
    dut->instr = instr;
    dut->imm_format = format;
    dut->eval();
    tfp->dump(sim_time++);

    if (dut->imm_out == expected) {
        pass_count++;
    } else {
        fail_count++;
        printf("FAIL [%s]: instr=0x%08x format=%u -> imm_out=0x%08x expected=0x%08x\n",
               name, instr, format, dut->imm_out, expected);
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

    check(dut, tfp, 0x00500093, ITYPE, 5, "addi x1,x0,5");
    check(dut, tfp, 0xFFF00093, ITYPE, 0xFFFFFFFF, "addi x1,x0,-1");
    check(dut, tfp, 0x123450B7, UTYPE, 0x12345000, "lui x1,0x12345");

    std::mt19937 rng(argc > 2 ? std::strtoul(argv[2], nullptr, 10) : 1);
    std::uniform_int_distribution<uint32_t> instr_dist(0, 0xFFFFFFFFu);
    std::uniform_int_distribution<uint32_t> fmt_dist(ITYPE, JTYPE);

    for (int i = 0; i < 5000; i++) {
        uint32_t instr = instr_dist(rng);
        uint32_t fmt = fmt_dist(rng);
        char label[32];
        snprintf(label, sizeof(label), "rand[%d]", i);
        check(dut, tfp, instr, fmt, ref_imm(instr, fmt), label);
    }

    tfp->close();
    delete tfp;
    delete dut;

    printf("\n=== tb_imm_gen results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
