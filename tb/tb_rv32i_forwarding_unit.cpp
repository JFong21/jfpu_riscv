// forwarding unit tb


#include <cstdio>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vrv32i_forwarding_unit.h"

enum { FWD_NONE = 0, FWD_MEM = 1, FWD_WB = 2 };

static int pass_count = 0;
static int fail_count = 0;
static vluint64_t sim_time = 0;

// independent restatement of the priority rule, not a copy of the RTL
static uint32_t expect_fwd(uint32_t src, uint32_t mem_rd, bool mem_we,
                           uint32_t wb_rd, bool wb_we) {
    bool mem_hit = mem_we && mem_rd == src && mem_rd != 0;
    bool wb_hit  = wb_we  && wb_rd  == src && wb_rd  != 0;
    if (mem_hit) return FWD_MEM;
    if (wb_hit)  return FWD_WB;
    return FWD_NONE;
}

static void drive(Vrv32i_forwarding_unit* dut, uint32_t ex_rs1, uint32_t ex_rs2,
                  uint32_t mem_rd, bool mem_we, uint32_t wb_rd, bool wb_we) {
    dut->ex_rs1       = ex_rs1;
    dut->ex_rs2       = ex_rs2;
    dut->mem_rd       = mem_rd;
    dut->mem_RegWrite = mem_we;
    dut->wb_rd        = wb_rd;
    dut->wb_RegWrite  = wb_we;
    dut->eval();
}

static void check_pair(Vrv32i_forwarding_unit* dut, uint32_t exp_a, uint32_t exp_b,
                       const char* name) {
    if (dut->fwd_a == exp_a) pass_count++;
    else { fail_count++; printf("FAIL [%s]: fwd_a=%u expected=%u\n", name, dut->fwd_a, exp_a); }
    if (dut->fwd_b == exp_b) pass_count++;
    else { fail_count++; printf("FAIL [%s]: fwd_b=%u expected=%u\n", name, dut->fwd_b, exp_b); }
}

static void directed(Vrv32i_forwarding_unit* dut, VerilatedVcdC* tfp) {
    struct Case {
        const char* name;
        uint32_t ex_rs1, ex_rs2, mem_rd, wb_rd;
        bool mem_we, wb_we;
        uint32_t exp_a, exp_b;
    };
    static const Case kCases[] = {
        {"no producer in flight",        5, 6, 0,  0,  false, false, FWD_NONE, FWD_NONE},
        {"EX/MEM matches rs1",           5, 6, 5,  0,  true,  false, FWD_MEM,  FWD_NONE},
        {"EX/MEM matches rs2",           5, 6, 6,  0,  true,  false, FWD_NONE, FWD_MEM},
        {"EX/MEM matches both",          5, 5, 5,  0,  true,  false, FWD_MEM,  FWD_MEM},
        {"MEM/WB matches rs1",           5, 6, 9,  5,  true,  true,  FWD_WB,   FWD_NONE},
        {"MEM/WB matches rs2",           5, 6, 9,  6,  true,  true,  FWD_NONE, FWD_WB},
        {"double hazard, EX/MEM wins",   5, 5, 5,  5,  true,  true,  FWD_MEM,  FWD_MEM},
        {"double hazard on rs1 only",    5, 6, 5,  5,  true,  true,  FWD_MEM,  FWD_NONE},
        {"split: EX/MEM rs1, MEM/WB rs2",5, 6, 5,  6,  true,  true,  FWD_MEM,  FWD_WB},
        {"EX/MEM match but RegWrite=0",  5, 6, 5,  0,  false, false, FWD_NONE, FWD_NONE},
        {"MEM/WB match but RegWrite=0",  5, 6, 9,  5,  true,  false, FWD_NONE, FWD_NONE},
        // x0 cases: a discard into x0 must never be forwarded, and a read
        // of x0 must never pick anything up
        {"mem_rd=x0, rs=x0",             0, 0, 0,  0,  true,  true,  FWD_NONE, FWD_NONE},
        {"mem_rd=x0 writing, rs1=x0",    0, 6, 0,  0,  true,  false, FWD_NONE, FWD_NONE},
        {"wb_rd=x0 writing, rs2=x0",     5, 0, 9,  0,  true,  true,  FWD_NONE, FWD_NONE},
        {"rs1=x0 with real mem_rd",      0, 6, 7,  7,  true,  true,  FWD_NONE, FWD_NONE},
        {"both stages write x0",         0, 0, 0,  0,  true,  true,  FWD_NONE, FWD_NONE},
        {"x31 boundary",                31,31, 31, 31, true,  true,  FWD_MEM,  FWD_MEM},
    };

    for (const Case& c : kCases) {
        drive(dut, c.ex_rs1, c.ex_rs2, c.mem_rd, c.mem_we, c.wb_rd, c.wb_we);
        tfp->dump(sim_time++);
        check_pair(dut, c.exp_a, c.exp_b, c.name);
    }
}

static void exhaustive(Vrv32i_forwarding_unit* dut) {
    int reported = 0;
    for (uint32_t rs1 = 0; rs1 < 32; rs1++)
    for (uint32_t rs2 = 0; rs2 < 32; rs2++)
    for (uint32_t mrd = 0; mrd < 32; mrd++)
    for (uint32_t wrd = 0; wrd < 32; wrd++)
    for (int mwe = 0; mwe < 2; mwe++)
    for (int wwe = 0; wwe < 2; wwe++) {
        drive(dut, rs1, rs2, mrd, mwe, wrd, wwe);
        uint32_t ea = expect_fwd(rs1, mrd, mwe, wrd, wwe);
        uint32_t eb = expect_fwd(rs2, mrd, mwe, wrd, wwe);
        if (dut->fwd_a == ea && dut->fwd_b == eb) {
            pass_count += 2;
        } else {
            fail_count += 2;
            if (reported++ < 10) {
                printf("FAIL [sweep]: rs1=%u rs2=%u mem_rd=%u(%d) wb_rd=%u(%d) "
                       "fwd=%u/%u expected=%u/%u\n",
                       rs1, rs2, mrd, mwe, wrd, wwe, dut->fwd_a, dut->fwd_b, ea, eb);
            }
        }
    }
}

// directed cases first (those get traced), then an exhaustive sweep of all 2^20
// register-number combos against both RegWrite bits
// tracing off for the sweep, four million dumps would fill my disc

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Verilated::traceEverOn(true);

    const char* vcd_path = (argc > 1) ? argv[1] : "waves/rv32i_forwarding_unit.vcd";

    Vrv32i_forwarding_unit* dut = new Vrv32i_forwarding_unit;
    VerilatedVcdC* tfp = new VerilatedVcdC;
    dut->trace(tfp, 99);
    tfp->open(vcd_path);

    directed(dut, tfp);
    tfp->close();
    exhaustive(dut);

    delete tfp;
    delete dut;

    printf("\n=== tb_rv32i_forwarding_unit results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
