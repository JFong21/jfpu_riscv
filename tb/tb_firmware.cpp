// every .hex on the command line goes into both memories and runs until it parks a result in tohost
// the tests are self-checking, so no expectations table here - a failure comes back as the subtest number

#include <cstdio>
#include <cstdlib>
#include <cctype>
#include <cstring>
#include <cstdlib>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vrv32i_core.h"
#include "Vrv32i_core___024root.h"
// Syms pulls in every module class, so no parameter-mangled header names in here
#include "Vrv32i_core__Syms.h"

static const uint32_t kImemWords  = 1024;
static const uint32_t kDmemWords  = 1024;
static const uint32_t kTohostWord = 0xff8 / 4;
static const uint32_t kSlowWord   = 0xff4 / 4;   // tests/env/test.h SLOW_FLAG
static const int      kTimeout    = 100000;
// +slow: tell the tests that exact cycle counts don't hold on this core (CYCLE_CHECK skips
// them). The out-of-order core needs it: a CSR write refetches what follows it
static bool slow = false;

// the whole suite is ~25k cycles, which is a 40 MB vcd - only worth
// writing when someone is actually looking at it
static bool tracing = false;

static int pass_count = 0;
static int fail_count = 0;
static vluint64_t sim_time = 0;

// Wishbone B4 pipelined slave on rv32i_core's port: 16 plain rw registers at MMIO_BASE (test.h),
// acking every request on the next cycle like rv32i_core requires. offsets past the 16 read 0
// it also polices the master side, any violation fails the test that caused it
// register 14/15 double as the external interrupt: a write of bit 0 to 14 raises irq_ext_i and
// any write to 15 drops it, both on the edge that takes the write, like a device's flop.
// dv/tb/env.py's WbSlave does the same, so the asm tests run on either
static const uint32_t kIoBase    = 0x10000000;
static const uint32_t kIoMask    = 0xF0000000;
static const uint32_t kSlaveRegs = 16;

struct Slave {
    uint32_t reg[kSlaveRegs];
    bool irq;
    bool acking;        // a request went in last cycle, so the ack is out now
    int requests;
    int violations;
    char first[128];

    void reset() {
        for (uint32_t i = 0; i < kSlaveRegs; i++) reg[i] = 0;
        acking = false;
        irq = false;
        requests = violations = 0;
        first[0] = 0;
    }

    void violate(const char* what, uint32_t adr) {
        if (!violations++) snprintf(first, sizeof(first), "%s (adr=0x%08x)", what, adr);
    }
};

static Slave slave;

static void tick(Vrv32i_core* dut, VerilatedVcdC* tfp) {
    dut->clk = 0; dut->eval(); if (tracing) tfp->dump(sim_time); sim_time++;

    bool     stb = dut->wb_stb_o;
    bool     we  = dut->wb_we_o;
    uint32_t adr = dut->wb_adr_o;
    uint32_t sel = dut->wb_sel_o;
    uint32_t dat = dut->wb_dat_o;

    if (stb && !dut->wb_cyc_o)                slave.violate("stb without cyc", adr);
    if (slave.acking && !dut->wb_cyc_o)       slave.violate("cyc dropped before the ack", adr);
    if (stb && (adr & 3))                     slave.violate("adr not word-aligned", adr);
    if (stb && (adr & kIoMask) != kIoBase)    slave.violate("request outside IO space", adr);
    if (stb && sel == 0)                      slave.violate("request with sel=0", adr);

    uint32_t idx = (adr - kIoBase) >> 2;
    uint32_t rd  = (stb && !we && idx < kSlaveRegs) ? slave.reg[idx] : 0;

    dut->clk = 1; dut->eval();

    if (stb) {
        slave.requests++;
        if (we && idx < kSlaveRegs) {
            uint32_t mask = 0;
            for (int i = 0; i < 4; i++) if (sel & (1u << i)) mask |= 0xFFu << (8 * i);
            slave.reg[idx] = (slave.reg[idx] & ~mask) | (dat & mask);
        }
        if (we && idx == 15)                         slave.irq = false;
        else if (we && idx == 14 && (sel & 1) && (dat & 1)) slave.irq = true;
    }
    dut->irq_ext_i = slave.irq;
    // registered response, shows up after the edge like any flop output
    slave.acking  = stb;
    dut->wb_ack_i = stb;
    dut->wb_dat_i = rd;
    dut->eval();
    if (tracing) tfp->dump(sim_time); sim_time++;
}

// the image is the whole 4 KiB link map. rv32i_instr_mem only reads the text at the bottom,
// rv32i_data_mem is holding rodata, data and the stack
static bool load_image(Vrv32i_core* dut, const char* path, uint32_t* text_words) {
    auto& imem = dut->rootp->rv32i_core->u_instr_mem->u_base_mem->mem;
    auto& dmem = dut->rootp->rv32i_core->dm->u_base_mem->mem;
    for (uint32_t i = 0; i < kImemWords; i++) imem[i] = 0;
    for (uint32_t i = 0; i < kDmemWords; i++) dmem[i] = 0;

    FILE* f = fopen(path, "r");
    if (!f) {
        printf("FAIL [%s]: cannot open\n", path);
        return false;
    }
    char line[256];
    uint32_t i = 0;
    while (fgets(line, sizeof(line), f) && i < kDmemWords) {
        char* p = line;
        while (*p == ' ' || *p == '\t') p++;
        if (!isxdigit(static_cast<unsigned char>(*p))) continue;
        uint32_t w = static_cast<uint32_t>(strtoul(p, nullptr, 16));
        if (i < kImemWords) imem[i] = w;
        dmem[i] = w;
        i++;
    }
    fclose(f);
    if (slow) dmem[kSlowWord] = 1;
    *text_words = i;
    return true;
}

static const char* basename_of(const char* path) {
    const char* slash = strrchr(path, '/');
    return slash ? slash + 1 : path;
}

// TB_RF_RAND (make fwsim-rf0: the core built with RF_RESET = 0): before each program's reset,
// x1..x31 get random words, so a program or crt0 that reads a register it never wrote sees
// junk, the way it would on a register file with no reset. The suite runs back to back, so
// this is also a reset in the middle of a running program
#ifdef TB_RF_RAND
static uint32_t rf_seed = 1;
static void scramble_regs(Vrv32i_core* dut) {
    auto& rf = dut->rootp->rv32i_core->g_single__DOT__dp->u_regfile->reg_list;
    for (int i = 0; i < 31; i++) {
        rf_seed = rf_seed * 1664525u + 1013904223u;
        rf[i] = rf_seed ^ (rf_seed >> 13);
    }
}
#endif

static void run_test(Vrv32i_core* dut, VerilatedVcdC* tfp, const char* path) {
    const char* name = basename_of(path);

#ifdef TB_RF_RAND
    scramble_regs(dut);
#endif
    dut->rst_n = 0;
    dut->wb_ack_i = 0; dut->wb_dat_i = 0; dut->wb_stall_i = 0; dut->irq_ext_i = 0;
    tick(dut, tfp);
    uint32_t words = 0;
    if (!load_image(dut, path, &words)) { fail_count++; return; }
    slave.reset();
    dut->irq_ext_i = 0;
    dut->rst_n = 1;

    auto& dmem = dut->rootp->rv32i_core->dm->u_base_mem->mem;
    int cycles = 0;
    uint32_t tohost = 0;
    while (cycles < kTimeout && tohost == 0) {
        tick(dut, tfp);
        cycles++;
        tohost = dmem[kTohostWord];
    }

    if (slave.violations) {
        fail_count++;
        printf("  FAIL  %-24s %d wishbone violation(s), first: %s\n", name, slave.violations, slave.first);
    } else if (tohost == 1) {
        pass_count++;
        if (slave.requests)
            printf("  PASS  %-24s %5d cycles, %d MMIO requests\n", name, cycles, slave.requests);
        else
            printf("  PASS  %-24s %5d cycles\n", name, cycles);
    } else if (tohost == 0) {
        fail_count++;
        printf("  FAIL  %-24s no result after %d cycles\n", name, kTimeout);
    } else if (tohost & 1) {
        fail_count++;
        printf("  FAIL  %-24s subtest %u\n", name, tohost >> 1);
    } else {
        fail_count++;
        printf("  FAIL  %-24s bad tohost value 0x%08x\n", name, tohost);
    }
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    slow = Verilated::commandArgsPlusMatch("slow")[0] != 0;
#ifdef TB_RF_RAND
    {
        const char* m = Verilated::commandArgsPlusMatch("rfseed=");
        if (m[0]) rf_seed = static_cast<uint32_t>(strtoul(m + 8, nullptr, 10));
    }
#endif
    Verilated::traceEverOn(true);

    const char* vcd_path = (argc > 1) ? argv[1] : "waves/firmware.vcd";

    tracing = getenv("FWTRACE") != nullptr;

    Vrv32i_core* dut = new Vrv32i_core;
    VerilatedVcdC* tfp = new VerilatedVcdC;
    if (tracing) {
        dut->trace(tfp, 99);
        tfp->open(vcd_path);
    }

    if (argc < 3) {
        printf("usage: %s <vcd> <test.hex>...\n", argv[0]);
        return 1;
    }
    for (int i = 2; i < argc; i++) if (argv[i][0] != '+') run_test(dut, tfp, argv[i]);

    if (tracing) tfp->close();
    delete tfp;
    delete dut;

    printf("\n=== tb_firmware results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
