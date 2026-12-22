// drives imem/dmem from software memories, so the pipeline is watchable at the stage
// boundaries and not just at the rv32i_regfile - stage latency, and whether a flushed access
// ever reaches a port
// final architectural state for the same programs is tb_cpu_top's job

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vrv32i_datapath.h"
#include "Vrv32i_datapath___024root.h"
// Syms pulls in every module class, so no parameter-mangled header names in here
#include "Vrv32i_datapath__Syms.h"
#include "data_mem_model.hpp"

// the Makefile passes IMEM_SYNC as -D alongside the -G it gives the RTL, so the software imem
// answers the way that config's BRAM/LUTRAM would. dmem is always registered - the rv32i_datapath
// expects a load's data in WB whatever sits behind the bus, that's rv32i_dbus's job in rv32i_core
#ifndef IMEM_SYNC
#define IMEM_SYNC 0
#endif

static const uint32_t kImemWords = 256;
static const uint32_t kDmemWords = 1024;

static int pass_count = 0;
static int fail_count = 0;
static vluint64_t sim_time = 0;

static void check(uint32_t got, uint32_t expected, const char* name) {
    if (got == expected) {
        pass_count++;
    } else {
        fail_count++;
        printf("FAIL [%s]: got=0x%08x expected=0x%08x\n", name, got, expected);
    }
}

// strips the "// mnemonic" trailing comments the hand_asm files carry
static std::vector<uint32_t> load_hex(const char* path) {
    // past the program is nops, not zeros: an all-zero word is an illegal instruction
    // now, and the trap would send the pc back to 0 to run the program a second time
    std::vector<uint32_t> words(kImemWords, 0x00000013);
    FILE* f = fopen(path, "r");
    if (!f) {
        printf("FAIL: cannot open %s\n", path);
        fail_count++;
        return words;
    }
    char line[256];
    uint32_t i = 0;
    while (fgets(line, sizeof(line), f) && i < kImemWords) {
        char* p = line;
        while (*p == ' ' || *p == '\t') p++;
        if (!isxdigit(static_cast<unsigned char>(*p))) continue;
        words[i++] = static_cast<uint32_t>(strtoul(p, nullptr, 16));
    }
    fclose(f);
    return words;
}

struct Sim {
    Vrv32i_datapath* dut;
    VerilatedVcdC* tfp;
    std::vector<uint32_t> imem;
    RefModel dmem{kDmemWords};

    int cycle = 0;
    int re_cycles = 0, we_cycles = 0;        // how many cycles each strobe was up
    int re_cycle = 0, we_cycle = 0;          // and when it first went up
    uint32_t re_addr = 0, we_addr = 0;
    int commit[32] = {};                     // cycle each register first went non-zero

    uint32_t imem_at(uint32_t addr) const { return imem[(addr >> 2) & (kImemWords - 1)]; }

    // registered outputs only change on the clock edge, so settle leaves them alone
    void settle() {
        for (int i = 0; i < 3; i++) {
            if (!IMEM_SYNC) dut->imem_rdata = imem_at(dut->imem_addr);
            dut->eval();
        }
    }

    uint32_t reg(int n) const {
        return n == 0 ? 0 : dut->rootp->rv32i_datapath->u_regfile->reg_list[n - 1];
    }

    void tick() {
        cycle++;
        dut->clk = 0; settle(); tfp->dump(sim_time++);

        if (dut->dmem_re) {
            re_cycles++;
            if (!re_cycle) { re_cycle = cycle; re_addr = dut->dmem_addr; }
        }
        if (dut->dmem_we) {
            we_cycles++;
            if (!we_cycle) { we_cycle = cycle; we_addr = dut->dmem_addr; }
        }
        bool     we = dut->dmem_we;
        uint32_t a  = dut->dmem_addr % dmem.depth_bytes();
        uint32_t d  = dut->dmem_wdata;
        uint32_t f3 = dut->funct3;

        // what gets clocked on this edge - read before the write lands, same as rv32i_base_mem's read-first
        uint32_t imem_q = imem_at(dut->imem_addr);
        uint32_t dmem_q = dmem.read(a, f3);

        // edge first with the old outputs, then the new ones show up like a clock-to-q
        dut->clk = 1; dut->eval();
        if (IMEM_SYNC) dut->imem_rdata = imem_q;
        dut->dmem_rdata = dmem_q;
        settle(); tfp->dump(sim_time++);
        if (we) dmem.write(a, d, f3);

        for (int n = 1; n < 32; n++)
            if (!commit[n] && reg(n)) commit[n] = cycle;
    }

    void run(const char* path, int cycles) {
        imem = load_hex(path);
        start(cycles);
    }

    void start(int cycles) {
        dut->rst_n = 0;
        dut->clk = 0; dut->imem_rdata = 0; dut->dmem_rdata = 0;
        dut->eval(); tfp->dump(sim_time++);
        tick();
        dut->rst_n = 1;
        dmem = RefModel(kDmemWords);
        cycle = 0;
        re_cycles = we_cycles = re_cycle = we_cycle = 0;
        memset(commit, 0, sizeof(commit));
        for (int c = 0; c < cycles; c++) tick();
    }
};

// instr i is fetched in cycle i+1, so MEM is i+4 and the register commits at the end of i+5
static void test_stage_latency(Sim& s) {
    s.imem.assign(kImemWords, 0x00000013);
    s.imem[0]  = 0x02000093;  // addi x1, x0, 32
    s.imem[6]  = 0x0010a223;  // sw   x1, 4(x1)
    s.imem[12] = 0x0040a103;  // lw   x2, 4(x1)
    s.start(24);

    check(s.we_cycle,  10, "sw at word 6 drives dmem_we in cycle 10");
    check(s.we_addr,   36, "sw address comes from EX/MEM, not the IF instruction");
    check(s.re_cycle,  16, "lw at word 12 drives dmem_re in cycle 16");
    check(s.re_addr,   36, "lw address");
    check(s.commit[1],  5, "addi at word 0 commits x1 at the end of cycle 5");
    check(s.reg(1),    32, "x1 = 32");
    check(s.reg(2),    32, "x2 = mem[36] = 32");
}

// a flushed load or store has to die before MEM, so count the strobes at the port
// rather than inferring it from the rv32i_regfile
static void test_branch_shadow(Sim& s) {
    s.run("tests/hand_asm/pipe_branch_shadow.hex", 45);

    check(s.re_cycles, 1,  "only the surviving load ever drives dmem_re");
    check(s.we_cycles, 1,  "only the surviving store ever drives dmem_we");
    check(s.reg(5),    55, "x5 = beq target");
    check(s.reg(8),    0,  "x8 = 0, the shadowed store never reached memory");
    check(s.reg(11),   43, "x11, the not-taken branch fell through");
}

// lui/auipc keep imm bits where rs1 lives - without uses_rs1 they alias the load in EX
// and cost a cycle for nothing
static void test_no_false_stall(Sim& s) {
    s.run("tests/hand_asm/pipe_false_stall.hex", 25);

    check(s.commit[3],  8, "addi after a lui whose rs1 field aliases a load rd");
    check(s.commit[5], 11, "addi after an auipc with the same aliasing");
    check(s.reg(2), 0x000f8000, "x2 = lui 0xf8");
    check(s.reg(4), 0x000f0014, "x4 = auipc 0xf0");
}

struct RegExp { int r; uint32_t v; const char* note; };

static const RegExp kPadded[] = {
    { 1, 5,          "x1 = 5" },
    { 2, 7,          "x2 = 7" },
    { 3, 12,         "x3 = x1 + x2" },
    { 4, 2,          "x4 = x2 - x1" },
    { 5, 12,         "x5 = mem[0]" },
    { 6, 0x12345000, "x6 = lui 0x12345" },
    { 7, 0xa8,       "x7 = auipc 0" },
    { 8, 0xffffffff, "x8 = -1" },
    { 9, 0,          "x9 = sltu(-1, 5) = 0" },
    {10, 1,          "x10 = slt(-1, 5) = 1" },
    {11, 0,          "x11 untouched, beq skipped it" },
    {12, 42,         "x12 = beq target" },
    {13, 0x154,      "x13 = jal link" },
    {14, 0,          "x14 untouched, jal skipped it" },
    {15, 55,         "x15 = jal target" },
    {16, 0xff,       "x16 = lbu mem[16]" },
};

static void test_nop_padded(Sim& s) {
    s.run("tests/hand_asm/pipe_nop_padded.hex", 140);
    for (const RegExp& e : kPadded) {
        char label[96];
        snprintf(label, sizeof(label), "pipe_nop_padded: %s", e.note);
        check(s.reg(e.r), e.v, label);
    }
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Verilated::traceEverOn(true);

    const char* vcd_path = (argc > 1) ? argv[1] : "waves/rv32i_datapath.vcd";

    Sim s;
    s.dut = new Vrv32i_datapath;
    s.tfp = new VerilatedVcdC;
    s.dut->trace(s.tfp, 99);
    s.tfp->open(vcd_path);
    s.imem.assign(kImemWords, 0);

    test_stage_latency(s);
    test_nop_padded(s);
    test_branch_shadow(s);
    test_no_false_stall(s);

    s.tfp->close();
    delete s.tfp;
    delete s.dut;

    printf("\n=== tb_rv32i_datapath results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
