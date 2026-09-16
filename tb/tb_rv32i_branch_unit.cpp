// operands in, taken out. the oracle does its compares in C on int32/uint32, nothing shared with the RTL
// directed pairs hit the spots where signed and unsigned disagree, then a random sweep over everything

#include <cstdio>
#include <cstdlib>
#include <random>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vrv32i_branch_unit.h"

static int pass_count = 0;
static int fail_count = 0;
static vluint64_t sim_time = 0;

static bool ref_taken(uint32_t a, uint32_t b, uint32_t f3, bool branch, bool jump) {
    if (jump) return true;
    if (!branch) return false;
    int32_t as = (int32_t)a, bs = (int32_t)b;
    switch (f3) {
    case 0b000: return a == b;
    case 0b001: return a != b;
    case 0b100: return as < bs;
    case 0b101: return as >= bs;
    case 0b110: return a < b;
    case 0b111: return a >= b;
    default:    return false;
    }
}

static void check(Vrv32i_branch_unit* dut, VerilatedVcdC* tfp, uint32_t a, uint32_t b,
                  uint32_t f3, bool branch, bool jump, const char* name) {
    dut->a      = a;
    dut->b      = b;
    dut->funct3 = f3;
    dut->Branch = branch;
    dut->Jump   = jump;
    dut->eval();
    tfp->dump(sim_time++);

    bool exp = ref_taken(a, b, f3, branch, jump);
    if (dut->redirect_taken == exp) {
        pass_count++;
    } else {
        fail_count++;
        printf("FAIL [%s]: a=0x%08x b=0x%08x f3=%u br=%d jp=%d -> taken=%u expected=%u\n",
               name, a, b, f3, branch, jump, dut->redirect_taken, exp ? 1 : 0);
    }
}

struct Pair { uint32_t a, b; const char* what; };

static const Pair kPairs[] = {
    {5,          5,          "equal"},
    {0,          0,          "both zero"},
    {3,          5,          "small a<b"},
    {5,          3,          "small a>b"},
    {0xFFFFFFFF, 1,          "-1 vs 1, signs disagree"},
    {1,          0xFFFFFFFF, "1 vs -1, signs disagree"},
    {0x80000000, 0x7FFFFFFF, "INT_MIN vs INT_MAX"},
    {0x7FFFFFFF, 0x80000000, "INT_MAX vs INT_MIN"},
    {0x80000000, 0x80000000, "INT_MIN equal"},
    {0xFFFFFFFF, 0xFFFFFFFE, "adjacent negatives"},
    {0x12345678, 0x12345679, "differ only in bit 0"},
    {0x12345678, 0x92345678, "differ only in bit 31"},
    {0,          0x80000000, "zero vs INT_MIN"},
};

static const uint32_t kF3[] = {0b000, 0b001, 0b100, 0b101, 0b110, 0b111};

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Verilated::traceEverOn(true);

    const char* vcd_path = (argc > 1) ? argv[1] : "waves/rv32i_branch_unit.vcd";

    Vrv32i_branch_unit* dut = new Vrv32i_branch_unit;
    VerilatedVcdC* tfp = new VerilatedVcdC;
    dut->trace(tfp, 99);
    tfp->open(vcd_path);

    char label[96];

    for (const Pair& p : kPairs) {
        for (uint32_t f3 : kF3) {
            snprintf(label, sizeof(label), "f3=%u %s", f3, p.what);
            check(dut, tfp, p.a, p.b, f3, true, false, label);

            snprintf(label, sizeof(label), "f3=%u %s, Branch=0", f3, p.what);
            check(dut, tfp, p.a, p.b, f3, false, false, label);

            snprintf(label, sizeof(label), "f3=%u %s, as a jump", f3, p.what);
            check(dut, tfp, p.a, p.b, f3, false, true, label);
        }
        // 010/011 aren't branch encodings and must never redirect on their own
        for (uint32_t f3 : {0b010u, 0b011u}) {
            snprintf(label, sizeof(label), "illegal f3=%u %s", f3, p.what);
            check(dut, tfp, p.a, p.b, f3, true, false, label);
        }
    }

    std::mt19937 rng(argc > 2 ? std::strtoul(argv[2], nullptr, 10) : 1);
    std::uniform_int_distribution<uint32_t> val(0, 0xFFFFFFFFu);
    for (int i = 0; i < 20000; i++) {
        uint32_t a = val(rng);
        // a quarter of the time force equality, random pairs almost never are
        uint32_t b = (i % 4 == 0) ? a : val(rng);
        uint32_t f3 = val(rng) & 7;
        bool br = val(rng) & 1;
        bool jp = (val(rng) & 7) == 0;
        snprintf(label, sizeof(label), "rand[%d]", i);
        check(dut, tfp, a, b, f3, br, jp, label);
    }

    tfp->close();
    delete tfp;
    delete dut;

    printf("\n=== tb_rv32i_branch_unit results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
