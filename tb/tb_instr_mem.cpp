// tb_instr_mem.cpp - Verilator testbench for rtl/instr_mem.sv

#include <cstdio>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vinstr_mem.h"
#include "Vinstr_mem_instr_mem.h"
#include "Vinstr_mem_base_mem__D100.h"

static const uint32_t kDepth = 256;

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

static uint32_t read_addr(Vinstr_mem* dut, VerilatedVcdC* tfp, uint32_t addr) {
    dut->addr = addr;
    dut->eval();
    tfp->dump(sim_time++);
    return dut->instr;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Verilated::traceEverOn(true);

    const char* vcd_path = (argc > 1) ? argv[1] : "waves/instr_mem.vcd";

    Vinstr_mem* dut = new Vinstr_mem;
    VerilatedVcdC* tfp = new VerilatedVcdC;
    dut->trace(tfp, 99);
    tfp->open(vcd_path);

    dut->clk = 0;
    dut->addr = 0;
    dut->eval();
    tfp->dump(sim_time++);

    // Seed distinct, recognizable content per word - the bitstream-load
    // analog described above.
    for (uint32_t w = 0; w < kDepth; w++) {
        dut->instr_mem->u_base_mem->mem[w] = 0xA0000000 | w;
    }

    // Word alignment: addr[1:0] must be ignored - all 4 byte addresses
    // within a word alias to the same instr.
    check(read_addr(dut, tfp, 40), 0xA0000000 | 10, "addr 40 (word 10)");
    check(read_addr(dut, tfp, 41), 0xA0000000 | 10, "addr 41 aliases word 10");
    check(read_addr(dut, tfp, 42), 0xA0000000 | 10, "addr 42 aliases word 10");
    check(read_addr(dut, tfp, 43), 0xA0000000 | 10, "addr 43 aliases word 10");

    // Distinct words at distinct addresses read back independently.
    check(read_addr(dut, tfp, 0),    0xA0000000 | 0,   "word 0");
    check(read_addr(dut, tfp, 4),    0xA0000000 | 1,   "word 1");
    check(read_addr(dut, tfp, 1020), 0xA0000000 | 255, "last word (255) within DEPTH=256");

    // Async/combinational: read reflects a changed addr with no clock edge.
    dut->addr = 100; // word 25
    dut->eval();
    tfp->dump(sim_time++);
    check(dut->instr, 0xA0000000 | 25, "read is combinational, no clock edge needed");

    // Full sweep - every word-aligned address in range.
    for (uint32_t w = 0; w < kDepth; w++) {
        char label[40];
        snprintf(label, sizeof(label), "sweep word %u", w);
        check(read_addr(dut, tfp, w * 4), 0xA0000000 | w, label);
    }

    tfp->close();
    delete tfp;
    delete dut;

    printf("\n=== tb_instr_mem results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
