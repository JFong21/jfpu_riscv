// system testbench: rv32i_core built the way an operating system needs it (caches, MMU, A
// extension; see the sys-sim target in the Makefile), with a 128 MB memory model on the cache
// port and a few devices on Wishbone. It runs one ELF image linked for the cached region at
// 0x8000_0000 (riscv-tests, tests/sys/*): a two-instruction boot stub in the instruction memory
// jumps there.
//
// Result, either of:
//   - riscv-tests' tohost: the first store of a non-zero word to the ELF's tohost symbol (seen
//     on the core's data bus, so it doesn't matter that the data cache holds it). 1 is a pass,
//     an odd value a failure of subtest value >> 1
//   - a store to EXIT (below): 1 pass, anything else a failure code
//
// Wishbone devices (IO_BASE 0x1000_0000), acked the cycle after the request:
//   0x1000_0000-3C  16 scratch registers, as tb_firmware: a write of 1 to +0x38 raises the
//                   external interrupt, any write to +0x3C drops it
//   0x1000_0040     CONSOLE: a byte written is printed
//   0x1000_0044     EXIT: ends the run (1 = pass)
//
// Options (plusargs): +timeout=<cycles> (default 20M), +lat=<n> memory read latency (default 8),
// +rand (random memory ready and latency 2-40, seeded by +seed=<n>), +vcd=<file>, +quiet.

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <deque>
#include <string>
#include <vector>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vrv32i_core.h"
#include "Vrv32i_core___024root.h"
#include "Vrv32i_core__Syms.h"

static const uint32_t kIoBase   = 0x10000000;
static const uint32_t kIoMask   = 0xF0000000;
static const uint32_t kRamBase  = 0x80000000;
static const uint32_t kRamBytes = 128u << 20;
static const uint32_t kConsole  = 0x10000040;
static const uint32_t kExit     = 0x10000044;

static std::vector<uint8_t> ram(kRamBytes, 0);
static VerilatedVcdC* tfp = nullptr;
static vluint64_t sim_time = 0;
static uint64_t cycles = 0;

// ---------------------------------------------------------------- ELF
struct Elf {
    uint32_t entry = 0;
    uint32_t tohost = 0;
    bool ok = false;
};

static Elf load_elf(const char* path) {
    Elf e;
    FILE* f = fopen(path, "rb");
    if (!f) { printf("cannot open %s\n", path); return e; }
    std::vector<uint8_t> b;
    uint8_t buf[65536];
    size_t n;
    while ((n = fread(buf, 1, sizeof(buf), f)) > 0) b.insert(b.end(), buf, buf + n);
    fclose(f);
    auto u16 = [&](size_t o) { return uint32_t(b[o]) | uint32_t(b[o + 1]) << 8; };
    auto u32 = [&](size_t o) { return u16(o) | u16(o + 2) << 16; };
    if (b.size() < 52 || memcmp(b.data(), "\x7f" "ELF\x01\x01", 6) != 0) {
        printf("%s: not a 32-bit little-endian ELF\n", path);
        return e;
    }
    e.entry = u32(24);
    uint32_t phoff = u32(28), shoff = u32(32);
    uint32_t phnum = u16(44), shnum = u16(48);
    for (uint32_t i = 0; i < phnum; i++) {
        size_t p = phoff + 32 * i;
        if (u32(p) != 1) continue;                      // PT_LOAD
        uint32_t off = u32(p + 4), paddr = u32(p + 12), filesz = u32(p + 16), memsz = u32(p + 20);
        if (memsz == 0) continue;
        if (paddr < kRamBase || paddr - kRamBase + memsz > kRamBytes) {
            printf("%s: segment at 0x%08x is outside the memory model\n", path, paddr);
            return e;
        }
        memcpy(&ram[paddr - kRamBase], &b[off], filesz);
    }
    // tohost, from the symbol table
    for (uint32_t i = 0; i < shnum; i++) {
        size_t s = shoff + 40 * i;
        if (u32(s + 4) != 2) continue;                  // SHT_SYMTAB
        uint32_t off = u32(s + 16), size = u32(s + 20), link = u32(s + 24);
        size_t str = u32(shoff + 40 * link + 16);
        for (uint32_t k = 0; k < size / 16; k++) {
            size_t y = off + 16 * k;
            const char* name = reinterpret_cast<const char*>(&b[str + u32(y)]);
            if (strcmp(name, "tohost") == 0) e.tohost = u32(y + 4);
        }
    }
    e.ok = true;
    return e;
}

// ---------------------------------------------------------------- memory model
// the cache port: a command is taken when m_ready; writes land at once, a read snapshots its line
// at once and comes back lat cycles later, in order (like tb's cache_mem and the DDR2 bridge)
struct Rd { uint64_t due; uint32_t line; };
static std::deque<Rd> rdq;
static bool rnd = false;
static int lat = 8;

static uint32_t rng_state = 1;
static uint32_t rng() { rng_state = rng_state * 1103515245u + 12345u; return rng_state >> 8; }

// ---------------------------------------------------------------- Wishbone
static uint32_t regs[16];
static bool irq = false;
static bool exit_hit = false;
static uint32_t exit_code = 0;
static bool quiet = false;

static void tick(Vrv32i_core* dut) {
    dut->clk = 0;
    dut->eval();
    if (tfp) tfp->dump(sim_time);
    sim_time++;

    // sample the requests before the edge
    bool     stb = dut->wb_stb_o;
    bool     we  = dut->wb_we_o;
    uint32_t adr = dut->wb_adr_o;
    uint32_t sel = dut->wb_sel_o;
    uint32_t dat = dut->wb_dat_o;
    uint32_t idx = (adr - kIoBase) >> 2;
    uint32_t rd  = (stb && !we && idx < 16) ? regs[idx] : 0;

    bool mv = dut->m_valid && dut->m_ready;
    bool mw = dut->m_we;
    uint32_t ml = dut->m_addr;
    uint32_t mwbe = dut->m_wbe;
    uint32_t mwd[4];
    for (int i = 0; i < 4; i++) mwd[i] = dut->m_wdata[i];

    dut->clk = 1;
    dut->eval();
    cycles++;

    if (stb) {
        if (we && idx < 16) {
            uint32_t mask = 0;
            for (int i = 0; i < 4; i++) if (sel & (1u << i)) mask |= 0xFFu << (8 * i);
            regs[idx] = (regs[idx] & ~mask) | (dat & mask);
        }
        if (we && idx == 15) irq = false;
        else if (we && idx == 14 && (sel & 1) && (dat & 1)) irq = true;
        if (we && adr == kConsole) { if (!quiet) { putchar(dat & 0xFF); fflush(stdout); } }
        if (we && adr == kExit) { exit_hit = true; exit_code = dat; }
    }
    if (mv) {
        uint32_t base = (ml << 4) & (kRamBytes - 1);
        if (mw) {
            for (int b = 0; b < 16; b++)
                if (mwbe & (1u << b)) ram[base + b] = uint8_t(mwd[b / 4] >> (8 * (b % 4)));
        } else {
            rdq.push_back({cycles + uint64_t(rnd ? 2 + rng() % 39 : lat), base});
        }
    }

    dut->irq_ext_i = irq;
    dut->wb_ack_i  = stb;
    dut->wb_dat_i  = rd;
    // read data back, one line a cycle, in order
    dut->m_rvalid = 0;
    if (!rdq.empty() && rdq.front().due <= cycles) {
        uint32_t base = rdq.front().line;
        rdq.pop_front();
        for (int i = 0; i < 4; i++) {
            uint32_t w = 0;
            for (int b = 0; b < 4; b++) w |= uint32_t(ram[base + 4 * i + b]) << (8 * b);
            dut->m_rdata[i] = w;
        }
        dut->m_rvalid = 1;
    }
    dut->m_ready = rnd ? (rng() % 4 != 0) : 1;
    dut->eval();
    if (tfp) tfp->dump(sim_time);
    sim_time++;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    const char* elf_path = nullptr;
    uint64_t timeout = 20000000;
    const char* vcd = nullptr;
    for (int i = 1; i < argc; i++) {
        if (!strncmp(argv[i], "+timeout=", 9)) timeout = strtoull(argv[i] + 9, nullptr, 0);
        else if (!strncmp(argv[i], "+lat=", 5)) lat = atoi(argv[i] + 5);
        else if (!strcmp(argv[i], "+rand")) rnd = true;
        else if (!strncmp(argv[i], "+seed=", 6)) rng_state = strtoul(argv[i] + 6, nullptr, 0);
        else if (!strncmp(argv[i], "+vcd=", 5)) vcd = argv[i] + 5;
        else if (!strcmp(argv[i], "+quiet")) quiet = true;
        else if (argv[i][0] != '+') elf_path = argv[i];
    }
    if (!elf_path) { printf("usage: %s [+options] <test.elf>\n", argv[0]); return 2; }
    const char* name = strrchr(elf_path, '/') ? strrchr(elf_path, '/') + 1 : elf_path;

    Elf e = load_elf(elf_path);
    if (!e.ok) { printf("  FAIL  %-28s cannot load\n", name); return 1; }

    Vrv32i_core* dut = new Vrv32i_core;
    if (vcd) {
        Verilated::traceEverOn(true);
        tfp = new VerilatedVcdC;
        dut->trace(tfp, 99);
        tfp->open(vcd);
    }

    dut->rst_n = 0;
    dut->wb_ack_i = 0; dut->wb_dat_i = 0; dut->wb_stall_i = 0; dut->irq_ext_i = 0;
    dut->m_ready = 1; dut->m_rvalid = 0;
    dut->dbg_rst_n = 0; dut->jtag_tck = 0; dut->jtag_tms = 0; dut->jtag_tdi = 0;
    tick(dut);
    tick(dut);

    // boot stub, after the memories' own initial load: lui t0, %hi(entry); jalr x0, %lo(entry)(t0)
    auto& imem = dut->rootp->rv32i_core->u_instr_mem->u_base_mem->mem;
    uint32_t hi = (e.entry + 0x800) & 0xFFFFF000u, lo = e.entry - hi;
    imem[0] = hi | (5 << 7) | 0x37;
    imem[1] = (lo << 20) | (5 << 15) | 0x67;
    dut->rst_n = 1;
    dut->dbg_rst_n = 1;

    uint32_t tohost = 0;
    auto* core = dut->rootp->rv32i_core;
    while (cycles < timeout && !exit_hit) {
        // a store in MEM to tohost (presented again on every frozen cycle: same value)
        if (e.tohost && core->dmem_we && (core->dmem_addr & ~3u) == e.tohost && !core->mem_stall) {
            uint32_t v = core->dmem_wdata;
            if (v != 0) { tohost = v; break; }
        }
        // the datapath's flop forms of the multi-cycle path's decisions (Xm, xb_q) must agree
        // with the direct ones every cycle
        if (core->dp->xmem != core->dp->xmem_ref || core->dp->xm_busy != core->dp->xm_busy_ref) {
            printf("  FAIL  %-28s cycle %llu: xmem %d/%d xm_busy %d/%d (flop/direct)\n", name,
                   (unsigned long long)cycles, core->dp->xmem, core->dp->xmem_ref,
                   core->dp->xm_busy, core->dp->xm_busy_ref);
            if (tfp) { tfp->close(); delete tfp; }
            delete dut;
            return 1;
        }
        tick(dut);
    }

    int rc;
    if (exit_hit) {
        rc = exit_code == 1 ? 0 : 1;
        printf("  %s  %-28s %llu cycles%s\n", rc ? "FAIL" : "PASS", name,
               (unsigned long long)cycles, rc ? (" exit code " + std::to_string(exit_code)).c_str() : "");
    } else if (tohost == 1) {
        rc = 0;
        printf("  PASS  %-28s %llu cycles\n", name, (unsigned long long)cycles);
    } else if (tohost) {
        rc = 1;
        printf("  FAIL  %-28s subtest %u (tohost 0x%08x)\n", name, tohost >> 1, tohost);
    } else {
        rc = 1;
        printf("  FAIL  %-28s no result after %llu cycles\n", name, (unsigned long long)cycles);
    }
    if (tfp) { tfp->close(); delete tfp; }
    delete dut;
    return rc;
}
