// runs the hand-assembled programs through the whole core and checks the regfile once the pipe drains
// cpu_top has no register-read port, so this reaches into regfile.reg_list directly
// same reach swaps the program into instr_mem, which is how one binary runs every test

#include <cstdio>
#include <cstdlib>
#include <cctype>
#include <cstring>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vcpu_top.h"
#include "Vcpu_top___024root.h"
#include "Vcpu_top_cpu_top.h"
#include "Vcpu_top_datapath.h"
#include "Vcpu_top_regfile.h"
#include "Vcpu_top_instr_mem__D400_Hz1.h"
#include "Vcpu_top_data_mem.h"
#include "Vcpu_top_base_mem__Hz1.h"
#include "Vcpu_top_base_mem.h"

static const uint32_t kImemWords = 1024;
static const uint32_t kDmemWords = 1024;

static int pass_count = 0;
static int fail_count = 0;
static vluint64_t sim_time = 0;

static void tick(Vcpu_top* dut, VerilatedVcdC* tfp) {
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

// reg_list is [1:31] in Verilog, but C++ storage is 0-based - xN is at index N-1.
static uint32_t reg(Vcpu_top* dut, int n) {
    return n == 0 ? 0 : dut->rootp->cpu_top->dp->u_regfile->reg_list[n - 1];
}

static void load_program(Vcpu_top* dut, const char* path) {
    auto& imem = dut->rootp->cpu_top->u_instr_mem->u_base_mem->mem;
    for (uint32_t i = 0; i < kImemWords; i++) imem[i] = 0;

    FILE* f = fopen(path, "r");
    if (!f) {
        printf("FAIL: cannot open %s\n", path);
        fail_count++;
        return;
    }
    char line[256];
    uint32_t i = 0;
    while (fgets(line, sizeof(line), f) && i < kImemWords) {
        char* p = line;
        while (*p == ' ' || *p == '\t') p++;
        if (!isxdigit(static_cast<unsigned char>(*p))) continue;
        imem[i++] = static_cast<uint32_t>(strtoul(p, nullptr, 16));
    }
    fclose(f);
}

struct RegExp { int r; uint32_t v; const char* note; };

static void run_program(Vcpu_top* dut, VerilatedVcdC* tfp, const char* path,
                        int cycles, const RegExp* exp, size_t n) {
    dut->rst_n = 0;
    tick(dut, tfp);
    load_program(dut, path);
    auto& dmem = dut->rootp->cpu_top->dm->u_base_mem->mem;
    for (uint32_t i = 0; i < kDmemWords; i++) dmem[i] = 0;
    dut->rst_n = 1;

    for (int c = 0; c < cycles; c++) tick(dut, tfp);

    const char* base = strrchr(path, '/');
    base = base ? base + 1 : path;
    for (size_t i = 0; i < n; i++) {
        char label[96];
        snprintf(label, sizeof(label), "%s: %s", base, exp[i].note);
        check(reg(dut, exp[i].r), exp[i].v, label);
    }
}

static const RegExp kProgram1[] = {
    { 1, 5,          "x1  (addi x1,x0,5)" },
    { 2, 5,          "x2  (addi x2,x0,5)" },
    { 3, 10,         "x3  (add x3,x1,x2)" },
    { 4, 10,         "x4  (lw x4,0(x0))" },
    { 5, 0,          "x5  (skipped by beq)" },
    { 6, 42,         "x6  (beq target)" },
    { 7, 3,          "x7  (addi x7,x0,3)" },
    { 8, 7,          "x8  (addi x8,x0,7)" },
    { 9, 222,        "x9  (skipped by bne, then bne target)" },
    {10, 1,          "x10 (addi x10,x0,1)" },
    {11, 2,          "x11 (addi x11,x0,2)" },
    {12, 5,          "x12 (skipped by blt, then blt target)" },
    {13, 6,          "x13 (skipped by bge, then bge target)" },
    {14, 0xffffffff, "x14 (addi x14,x0,-1)" },
    {15, 1,          "x15 (addi x15,x0,1)" },
    {16, 77,         "x16 (bltu NOT taken - falls through)" },
    {17, 88,         "x17 (skipped by bgeu, then bgeu target)" },
    {18, 0x74,       "x18 (jal link address)" },
    {19, 0,          "x19 (skipped by jal)" },
    {20, 55,         "x20 (jal target)" },
    {21, 0x89,       "x21 (addi x21,x0,0x89)" },
    {22, 0x84,       "x22 (jalr link address)" },
    {23, 0,          "x23 (skipped by jalr)" },
    {24, 66,         "x24 (jalr target, LSB of 0x89 cleared)" },
    {25, 0x12345000, "x25 (lui x25,0x12345)" },
    {26, 0x1090,     "x26 (auipc x26,1)" },
    {27, 0xab,       "x27 (addi x27,x0,0xab)" },
    {28, 0xffffffab, "x28 (lb sign-extends 0xab)" },
    {29, 0x000000ab, "x29 (lbu zero-extends 0xab)" },
    {30, 0x00008000, "x30 (lui x30,8)" },
    {31, 0xffff8000, "x31 (lh sign-extends 0x8000)" },
};

static const RegExp kFwdPriority[] = {
    { 1, 22,  "x1 last writer wins" },
    { 2, 22,  "x2 took the EX/MEM value, not the older MEM/WB one" },
    { 3, 7,   "x3 last writer wins" },
    { 4, 7,   "x4 with three writers in flight" },
    { 5, 8,   "x5 last writer wins" },
    { 6, 8,   "x6 forwarded from MEM/WB past a nop writing x0" },
    { 7, 4,   "x7 last writer wins" },
    { 8, 8,   "x8 with both operands forwarded" },
};

static const RegExp kLoadUse[] = {
    { 1, 64,  "x1 base address" },
    { 2, 85,  "x2 stored value" },
    { 3, 76,  "x3 second address" },
    { 4, 85,  "x4 loaded" },
    { 5, 170, "x5 load-use on an ALU operand" },
    { 6, 85,  "x6 loaded" },
    { 7, 76,  "x7 loaded" },
    { 8, 85,  "x8 reads back the store whose data came from a load" },
    { 9, 85,  "x9 reads back the store whose address came from a load" },
    {10, 85,  "x10 loaded" },
    {11, 1,   "x11 load-use on a branch operand, branch taken" },
};

static const RegExp kFold[] = {
    { 1, 0x12345000, "x1 lui" },
    { 2, 0x12345010, "x2 consumes the folded lui result" },
    { 3, 0x0c,       "x3 jal link" },
    { 4, 0,          "x4 flushed by the jal" },
    { 5, 0x10,       "x5 consumes the jal link" },
    { 6, 0x21,       "x6 jalr base" },
    { 7, 0x1c,       "x7 jalr link" },
    { 8, 0,          "x8 flushed by the jalr" },
    { 9, 0x1d,       "x9 consumes the jalr link" },
    {10, 0x1000,     "x10 lui" },
    {11, 0x2000,     "x11 back-to-back dependent on the folded lui" },
    {12, 0x2c,       "x12 auipc" },
    {13, 0x30,       "x13 consumes the auipc result" },
};

static const RegExp kBranchShadow[] = {
    { 1, 128, "x1 base address" },
    { 3, 0,   "x3 untouched, the shadowed load was flushed" },
    { 4, 0,   "x4 untouched, flushed" },
    { 5, 55,  "x5 beq target" },
    { 6, 132, "x6 second address" },
    { 7, 0,   "x7 untouched, flushed" },
    { 8, 0,   "x8 reads 0, the shadowed store never reached memory" },
    { 9, 1,   "x9 branch operand" },
    {10, 42,  "x10 not-taken branch falls through" },
    {11, 43,  "x11 not-taken branch falls through" },
};

static const RegExp kStallChain[] = {
    { 3, 3,   "x3 loaded" },
    { 4, 4,   "x4 stalled consumer" },
    { 5, 5,   "x5 depends on the stalled instruction" },
    { 6, 6,   "x6" },
    { 7, 3,   "x7 loaded" },
    { 8, 9,   "x8 stalled consumer with two live operands" },
    { 9, 12,  "x9" },
    {10, 3,   "x10" },
};

static const RegExp kThreeApart[] = {
    { 1, 41,  "x1" },
    { 2, 7,   "x2" },
    { 3, 7,   "x3 store data came through the write-first bypass" },
    { 4, 41,  "x4 producer was in WB while this was in ID" },
    { 5, 100, "x5" },
    { 6, 101, "x6 same three-apart case" },
    { 7, 200, "x7" },
    { 8, 201, "x8 four apart, plain committed read" },
};

static const RegExp kFalseStall[] = {
    { 1, 256,        "x1" },
    { 2, 0x000f8000, "x2 lui" },
    { 3, 1,          "x3" },
    { 4, 0x000f0014, "x4 auipc" },
    { 5, 2,          "x5" },
    {30, 0,          "x30 loaded" },
    {31, 0,          "x31 loaded" },
};

struct Program { const char* path; int cycles; const RegExp* exp; size_t n; };

#define PROG(p, c, t) { p, c, t, sizeof(t) / sizeof(t[0]) }

static const Program kPrograms[] = {
    PROG("tests/hand_asm/program1.hex",           80, kProgram1),
    PROG("tests/hand_asm/pipe_fwd_priority.hex",  30, kFwdPriority),
    PROG("tests/hand_asm/pipe_load_use.hex",      50, kLoadUse),
    PROG("tests/hand_asm/pipe_fold.hex",          40, kFold),
    PROG("tests/hand_asm/pipe_branch_shadow.hex", 45, kBranchShadow),
    PROG("tests/hand_asm/pipe_stall_chain.hex",   35, kStallChain),
    PROG("tests/hand_asm/pipe_three_apart.hex",   40, kThreeApart),
    PROG("tests/hand_asm/pipe_false_stall.hex",   25, kFalseStall),
};

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Verilated::traceEverOn(true);

    const char* vcd_path = (argc > 1) ? argv[1] : "waves/cpu_top.vcd";

    Vcpu_top* dut = new Vcpu_top;
    VerilatedVcdC* tfp = new VerilatedVcdC;
    dut->trace(tfp, 99);
    tfp->open(vcd_path);

    for (const Program& p : kPrograms) {
        run_program(dut, tfp, p.path, p.cycles, p.exp, p.n);
    }

    tfp->close();
    delete tfp;
    delete dut;

    printf("\n=== tb_cpu_top results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
