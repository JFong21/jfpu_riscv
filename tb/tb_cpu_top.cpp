// tb_cpu_top.cpp - Verilator testbench for rtl/cpu_top.sv
//
// Runs program1.hex through the whole core and checks the register file
// at the end. cpu_top has no register-read port, so this peeks
// regfile.reg_list directly - same trick as base_mem.mem in
// tb_instr_mem.cpp.

#include <cstdio>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vcpu_top.h"
#include "Vcpu_top___024root.h"
#include "Vcpu_top_cpu_top.h"
#include "Vcpu_top_datapath.h"
#include "Vcpu_top_regfile.h"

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

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Verilated::traceEverOn(true);

    const char* vcd_path = (argc > 1) ? argv[1] : "waves/cpu_top.vcd";

    Vcpu_top* dut = new Vcpu_top;
    VerilatedVcdC* tfp = new VerilatedVcdC;
    dut->trace(tfp, 99);
    tfp->open(vcd_path);

    dut->rst_n = 0;
    tick(dut, tfp);
    dut->rst_n = 1;

    // 44 instructions, but 6 taken branches/jumps each skip one, so only
    // 38 actually retire. Run well past that for margin.
    for (int i = 0; i < 50; i++) tick(dut, tfp);

    // reg_list is [1:31] in Verilog, but C++ storage is 0-based - xN is at index N-1.
    auto& regs = dut->rootp->cpu_top->dp->u_regfile->reg_list;
    check(regs[0],  5,          "x1  (addi x1,x0,5)");
    check(regs[1],  5,          "x2  (addi x2,x0,5)");
    check(regs[2],  10,         "x3  (add x3,x1,x2)");
    check(regs[3],  10,         "x4  (lw x4,0(x0))");
    check(regs[4],  0,          "x5  (skipped by beq)");
    check(regs[5],  42,         "x6  (beq target)");
    check(regs[6],  3,          "x7  (addi x7,x0,3)");
    check(regs[7],  7,          "x8  (addi x8,x0,7)");
    check(regs[8],  222,        "x9  (skipped by bne, then bne target)");
    check(regs[9],  1,          "x10 (addi x10,x0,1)");
    check(regs[10], 2,          "x11 (addi x11,x0,2)");
    check(regs[11], 5,          "x12 (skipped by blt, then blt target)");
    check(regs[12], 6,          "x13 (skipped by bge, then bge target)");
    check(regs[13], 0xffffffff, "x14 (addi x14,x0,-1)");
    check(regs[14], 1,          "x15 (addi x15,x0,1)");
    check(regs[15], 77,         "x16 (bltu NOT taken - falls through)");
    check(regs[16], 88,         "x17 (skipped by bgeu, then bgeu target)");
    check(regs[17], 0x74,       "x18 (jal link address)");
    check(regs[18], 0,          "x19 (skipped by jal)");
    check(regs[19], 55,         "x20 (jal target)");
    check(regs[20], 0x89,       "x21 (addi x21,x0,0x89)");
    check(regs[21], 0x84,       "x22 (jalr link address)");
    check(regs[22], 0,          "x23 (skipped by jalr)");
    check(regs[23], 66,         "x24 (jalr target, LSB of 0x89 cleared)");
    check(regs[24], 0x12345000, "x25 (lui x25,0x12345)");
    check(regs[25], 0x1090,     "x26 (auipc x26,1)");
    check(regs[26], 0xab,       "x27 (addi x27,x0,0xab)");
    check(regs[27], 0xffffffab, "x28 (lb sign-extends 0xab)");
    check(regs[28], 0x000000ab, "x29 (lbu zero-extends 0xab)");
    check(regs[29], 0x00008000, "x30 (lui x30,8)");
    check(regs[30], 0xffff8000, "x31 (lh sign-extends 0x8000)");

    tfp->close();
    delete tfp;
    delete dut;

    printf("\n=== tb_cpu_top results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
