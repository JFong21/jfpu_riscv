// every .hex on the command line goes into both memories and runs until it parks a result in tohost
// the tests are self-checking, so no expectations table here - a failure comes back as the subtest number

#include <cstdio>
#include <cstdlib>
#include <cctype>
#include <cstring>
#include <cstdlib>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vcpu_top.h"
#include "Vcpu_top___024root.h"
#include "Vcpu_top_cpu_top.h"
#include "Vcpu_top_instr_mem__D400_Hz1.h"
#include "Vcpu_top_data_mem.h"
#include "Vcpu_top_base_mem__Hz1.h"
#include "Vcpu_top_base_mem.h"

static const uint32_t kImemWords  = 1024;
static const uint32_t kDmemWords  = 1024;
static const uint32_t kTohostWord = 0xff8 / 4;
static const int      kTimeout    = 100000;

// the whole suite is ~25k cycles, which is a 40 MB vcd - only worth
// writing when someone is actually looking at it
static bool tracing = false;

static int pass_count = 0;
static int fail_count = 0;
static vluint64_t sim_time = 0;

static void tick(Vcpu_top* dut, VerilatedVcdC* tfp) {
    dut->clk = 0; dut->eval(); if (tracing) tfp->dump(sim_time); sim_time++;
    dut->clk = 1; dut->eval(); if (tracing) tfp->dump(sim_time); sim_time++;
}

// the image is the whole 4 KiB link map. instr_mem only reads the text at the bottom,
// data_mem is holding rodata, data and the stack
static bool load_image(Vcpu_top* dut, const char* path, uint32_t* text_words) {
    auto& imem = dut->rootp->cpu_top->u_instr_mem->u_base_mem->mem;
    auto& dmem = dut->rootp->cpu_top->dm->u_base_mem->mem;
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
    *text_words = i;
    return true;
}

static const char* basename_of(const char* path) {
    const char* slash = strrchr(path, '/');
    return slash ? slash + 1 : path;
}

static void run_test(Vcpu_top* dut, VerilatedVcdC* tfp, const char* path) {
    const char* name = basename_of(path);

    dut->rst_n = 0;
    tick(dut, tfp);
    uint32_t words = 0;
    if (!load_image(dut, path, &words)) { fail_count++; return; }
    dut->rst_n = 1;

    auto& dmem = dut->rootp->cpu_top->dm->u_base_mem->mem;
    int cycles = 0;
    uint32_t tohost = 0;
    while (cycles < kTimeout && tohost == 0) {
        tick(dut, tfp);
        cycles++;
        tohost = dmem[kTohostWord];
    }

    if (tohost == 1) {
        pass_count++;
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
    Verilated::traceEverOn(true);

    const char* vcd_path = (argc > 1) ? argv[1] : "waves/firmware.vcd";

    tracing = getenv("FWTRACE") != nullptr;

    Vcpu_top* dut = new Vcpu_top;
    VerilatedVcdC* tfp = new VerilatedVcdC;
    if (tracing) {
        dut->trace(tfp, 99);
        tfp->open(vcd_path);
    }

    if (argc < 3) {
        printf("usage: %s <vcd> <test.hex>...\n", argv[0]);
        return 1;
    }
    for (int i = 2; i < argc; i++) run_test(dut, tfp, argv[i]);

    if (tracing) tfp->close();
    delete tfp;
    delete dut;

    printf("\n=== tb_firmware results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
