// rv32i_core with DEBUG=1 running a program, with its JTAG pins on an OpenOCD remote_bitbang
// port, so OpenOCD + GDB can debug it (tests/debug/run_gdb_test.sh, docs/debug.md).
//   debug_sim <prog.hex> [+jtag=PORT] [+cycles=N]
// The hex goes into both memories (like tb_firmware). Wishbone: the same 16 plain registers at
// 0x1000_0000 as tb_firmware, acked the next cycle. Runs until +cycles (default: forever), or
// until OpenOCD sends Q (its shutdown). Prints "tohost <value>" when the program writes tohost.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cctype>
#include <string>
#include <verilated.h>
#include "Vrv32i_core.h"
#include "Vrv32i_core___024root.h"
#include "Vrv32i_core__Syms.h"
#include "jtag_bitbang.hpp"

static const uint32_t kWords = 1024;
static const uint32_t kIoBase = 0x10000000;

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    const char* hex = nullptr;
    int port = 0;
    unsigned long long max_cycles = 0;
    for (int i = 1; i < argc; i++) {
        if (!strncmp(argv[i], "+jtag=", 6)) port = atoi(argv[i] + 6);
        else if (!strncmp(argv[i], "+cycles=", 8)) max_cycles = strtoull(argv[i] + 8, nullptr, 0);
        else if (argv[i][0] != '+') hex = argv[i];
    }
    if (!hex) { printf("usage: %s prog.hex [+jtag=PORT] [+cycles=N]\n", argv[0]); return 1; }

    Vrv32i_core* dut = new Vrv32i_core;
    dut->rst_n = 0; dut->dbg_rst_n = 0;
    dut->eval();                // runs the memories' $readmemh first, so the load below sticks
    auto& imem = dut->rootp->rv32i_core->u_instr_mem->u_base_mem->mem;
    auto& dmem = dut->rootp->rv32i_core->dm->u_base_mem->mem;
    FILE* f = fopen(hex, "r");
    if (!f) { printf("cannot open %s\n", hex); return 1; }
    char line[256];
    uint32_t n = 0;
    while (fgets(line, sizeof line, f) && n < kWords) {
        char* p = line;
        while (*p == ' ') p++;
        if (!isxdigit((unsigned char)*p)) continue;
        imem[n] = dmem[n] = (uint32_t)strtoul(p, nullptr, 16);
        n++;
    }
    fclose(f);

    JtagBitbang jtag;
    jtag.hold = 6;
    if (port) jtag.listen_on(port);

    uint32_t regs[16] = {0};
    bool acking = false;
    uint32_t tohost_seen = 0;
    dut->rst_n = 0; dut->dbg_rst_n = 0;
    dut->wb_ack_i = 0; dut->wb_stall_i = 0; dut->irq_ext_i = 0;
    dut->jtag_tck = 0; dut->jtag_tms = 0; dut->jtag_tdi = 0;
    unsigned long long cyc = 0;
    while (!Verilated::gotFinish() && !jtag.quit && (!max_cycles || cyc < max_cycles)) {
        dut->clk = 0; dut->eval();
        bool stb = dut->wb_stb_o, we = dut->wb_we_o;
        uint32_t adr = dut->wb_adr_o, sel = dut->wb_sel_o, dat = dut->wb_dat_o;
        uint32_t idx = (adr - kIoBase) >> 2;
        uint32_t rd = (stb && !we && idx < 16) ? regs[idx] : 0;
        dut->clk = 1; dut->eval();
        if (stb && we && idx < 16) {
            uint32_t m = 0;
            for (int i = 0; i < 4; i++) if (sel & (1u << i)) m |= 0xFFu << (8 * i);
            regs[idx] = (regs[idx] & ~m) | (dat & m);
        }
        (void)acking;
        acking = stb;
        dut->wb_ack_i = stb;
        dut->wb_dat_i = rd;
        cyc++;
        if (cyc == 4) dut->dbg_rst_n = 1;
        // the debugger's ndmreset resets the core (but not the debug module)
        dut->rst_n = (cyc >= 4) && !dut->ndmreset_o;
        jtag.tick(dut->jtag_tdo);
        dut->jtag_tck = jtag.tck; dut->jtag_tms = jtag.tms; dut->jtag_tdi = jtag.tdi;
        dut->eval();
        uint32_t th = dmem[0xff8 / 4];
        if (th != tohost_seen) { tohost_seen = th; printf("tohost 0x%08x at cycle %llu\n", th, cyc); fflush(stdout); }
    }
    printf("stopped after %llu cycles\n", cyc);
    delete dut;
    return 0;
}
