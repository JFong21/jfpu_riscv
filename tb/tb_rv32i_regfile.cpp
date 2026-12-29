// rv32i_regfile tb

#include <cstdio>
#include <cstdlib>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vrv32i_regfile.h"
#include "Vrv32i_regfile___024root.h"
#include "Vrv32i_regfile_rv32i_regfile.h"
#include "regfile_model.hpp"

// the RESET parameter the DUT was built with (make test runs both: -GRESET=0 comes with
// -CFLAGS -DTB_RF_RESET=0). RESET=0 has no reset: whatever the registers held stays there
#ifndef TB_RF_RESET
#define TB_RF_RESET 1
#endif

static int pass_count = 0;
static int fail_count = 0;
static vluint64_t sim_time = 0;

static void tick(Vrv32i_regfile* dut, VerilatedVcdC* tfp) {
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

// Drives one write cycle through a clock edge
static void apply_test_vector(Vrv32i_regfile* dut, VerilatedVcdC* tfp,
                               uint32_t rd_addr, uint32_t wdata, bool we,
                               uint32_t rs1_addr, uint32_t rs2_addr) {
    dut->we = we;
    dut->rd = rd_addr;
    dut->wd = wdata;
    tick(dut, tfp);            // one clock edge: write (if we) commits here

    dut->we  = 0;               // stop writing so the read reflects committed state only
    dut->rs1 = rs1_addr;
    dut->rs2 = rs2_addr;
    dut->eval();                 // re-evaluate the combinational read logic
    tfp->dump(sim_time++);
}

// drives a write and a read in the same cycle, before any clock edge
static void check_bypass(Vrv32i_regfile* dut, VerilatedVcdC* tfp,
                         uint32_t rd_addr, uint32_t wdata, uint32_t rs_addr) {
    dut->we  = 1;
    dut->rd  = rd_addr;
    dut->wd  = wdata;
    dut->rs1 = rs_addr;
    dut->rs2 = rs_addr;
    dut->eval();
    tfp->dump(sim_time++);
}

static void check_all(Vrv32i_regfile* dut, const RefModel& model, int iter) {
    for (uint32_t addr = 0; addr < 32; addr++) {
        dut->rs1 = addr;
        dut->rs2 = addr;
        dut->eval();
        char label[40];
        snprintf(label, sizeof(label), "rand[%d] sweep x%u rd1", iter, addr);
        check(dut->rd1, model.read(addr), label);
        snprintf(label, sizeof(label), "rand[%d] sweep x%u rd2", iter, addr);
        check(dut->rd2, model.read(addr), label);
    }
}

static void run_random(Vrv32i_regfile* dut, VerilatedVcdC* tfp, RefModel& model,
                        std::mt19937& rng, int iterations) {
    for (int i = 0; i < iterations; i++) {
        Txn t = gen_txn(rng);
        apply_test_vector(dut, tfp, t.rd, t.wdata, t.we, t.rs1, t.rs2);
        if (t.we) model.write(t.rd, t.wdata);
        check_all(dut, model, i);
    }
}

// fill x1..x31 with random words, the way a register file without a reset may power up
static void scramble(Vrv32i_regfile* dut, RefModel& before, std::mt19937& rng) {
    for (uint32_t r = 1; r < 32; r++) {
        uint32_t v = rng();
        dut->rootp->rv32i_regfile->reg_list[r - 1] = v;   // reg_list is [1:31]
        before.regs[r] = v;
    }
    dut->eval();
}

// a reset (two cycles, rst_n low): RESET=1 must clear every register; RESET=0 must leave
// them exactly as they were. Either way x0 reads 0. `model` follows what the DUT should hold
static void reset_and_check(Vrv32i_regfile* dut, VerilatedVcdC* tfp, RefModel& model,
                            const char* when) {
    dut->rst_n = 0;
    dut->we = 0; dut->rs1 = 0; dut->rs2 = 0; dut->rd = 0; dut->wd = 0;
    tick(dut, tfp);
    tick(dut, tfp);
    dut->rst_n = 1;
    tick(dut, tfp);
    if (TB_RF_RESET) model.reset();
    int before = fail_count;
    check_all(dut, model, -1);
    if (fail_count != before) printf("  (after the %s reset)\n", when);
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Verilated::traceEverOn(true);

    const char* vcd_path = (argc > 1) ? argv[1] : "waves/rv32i_regfile.vcd";

    Vrv32i_regfile* dut = new Vrv32i_regfile;
    VerilatedVcdC* tfp = new VerilatedVcdC;
    dut->trace(tfp, 99);
    tfp->open(vcd_path);

    std::mt19937 rng(argc > 2 ? std::strtoul(argv[2], nullptr, 10) : 1);

    // power-up: random contents, then reset (cleared with RESET=1, kept with RESET=0)
    RefModel model;
    scramble(dut, model, rng);
    reset_and_check(dut, tfp, model, "power-up");
    // the directed tests below expect what follows a clearing reset; with RESET=0 their
    // registers are written before they are read, so the random contents don't matter

    // Directed test vectors 

    // basic write then read back via rs1.
    apply_test_vector(dut, tfp, /*rd=*/5, /*wdata=*/0xDEADBEEF, /*we=*/true, /*rs1=*/5, /*rs2=*/0);
    check(dut->rd1, 0xDEADBEEF, "write x5=0xDEADBEEF then read via rs1");

    // x0 must stay zero
    apply_test_vector(dut, tfp, /*rd=*/0, /*wdata=*/0xFFFFFFFF, /*we=*/true, /*rs1=*/0, /*rs2=*/0);
    check(dut->rd1, 0, "x0 stays zero even with we=1, wd=0xFFFFFFFF");

    // write-enable gating
    apply_test_vector(dut, tfp, /*rd=*/7, /*wdata=*/0x11111111, /*we=*/true, /*rs1=*/7, /*rs2=*/0);
    check(dut->rd1, 0x11111111, "x7 written = 0x11111111");

    apply_test_vector(dut, tfp, /*rd=*/7, /*wdata=*/0x22222222, /*we=*/false, /*rs1=*/7, /*rs2=*/0);
    check(dut->rd1, 0x11111111, "we=0 write is ignored, x7 unchanged");

    // dual read ports in the same cycle - rs1 and rs2 pointing
    // at two different registers (x7 from above, and a freshly-written x10).
    apply_test_vector(dut, tfp, /*rd=*/10, /*wdata=*/0xAAAA0000, /*we=*/true, /*rs1=*/7, /*rs2=*/10);
    check(dut->rd1, 0x11111111, "rs1 still reads x7, unaffected by this write");
    check(dut->rd2, 0xAAAA0000, "rs2 reads x10, the register just written");


    // write-first bypass: a read in the same cycle as the write has to see
    // the new value, not the old contents
    check_bypass(dut, tfp, /*rd=*/7, /*wdata=*/0x5A5A5A5A, /*rs=*/7);
    check(dut->rd1, 0x5A5A5A5A, "same-cycle write x7 bypasses to rd1");
    check(dut->rd2, 0x5A5A5A5A, "same-cycle write x7 bypasses to rd2");
    tick(dut, tfp);
    dut->we = 0; dut->eval();
    check(dut->rd1, 0x5A5A5A5A, "x7 holds the bypassed value after the edge");

    // bypass must not fire for an unrelated source register
    check_bypass(dut, tfp, /*rd=*/9, /*wdata=*/0xC0DEC0DE, /*rs=*/7);
    check(dut->rd1, 0x5A5A5A5A, "write to x9 does not bypass into a read of x7");

    // x0 is never bypassed, even with we=1 and rd=0
    check_bypass(dut, tfp, /*rd=*/0, /*wdata=*/0xFFFFFFFF, /*rs=*/0);
    check(dut->rd1, 0, "same-cycle write to x0 still reads as zero");

    dut->we = 0; dut->rd = 7; dut->wd = 0xDEADDEAD;
    dut->rs1 = 7; dut->rs2 = 7; dut->eval(); tfp->dump(sim_time++);
    check(dut->rd1, 0x5A5A5A5A, "we=0 does not bypass");


    // Randomized self-checking testing, from random contents again: a reset in the middle of a
    // run (RESET=0: the registers keep what they held), more random traffic, and a second reset
    scramble(dut, model, rng);
    reset_and_check(dut, tfp, model, "mid-run");
    run_random(dut, tfp, model, rng, 1000);
    reset_and_check(dut, tfp, model, "second");
    run_random(dut, tfp, model, rng, 200);

    tfp->close();
    delete tfp;
    delete dut;

    printf("\n=== tb_rv32i_regfile results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
