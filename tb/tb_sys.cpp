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
//   0x1000_0048     DBGREQ: the testbench's debugger halts the hart over JTAG, writes satp = the
//                   word stored with an abstract command, and resumes it (a core built with
//                   DEBUG=1, make sys-dbg-test; tests/sys/debug), then sets scratch register 13
//                   (+0x34) to 1. Without a debugger it fails
//
// Options (plusargs): +timeout=<cycles> (default 20M), +lat=<n> memory read latency (default 8),
// +rand (random memory ready and latency 2-40, seeded by +seed=<n>), +vcd=<file>, +quiet,
// +signature=<file> (the words from begin_signature to end_signature at the end, as Spike's).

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
static const uint32_t kDbgReq   = 0x10000048;

static std::vector<uint8_t> ram(kRamBytes, 0);
static VerilatedVcdC* tfp = nullptr;
static vluint64_t sim_time = 0;
static uint64_t cycles = 0;

// ---------------------------------------------------------------- ELF
struct Elf {
    uint32_t entry = 0;
    uint32_t tohost = 0;
    uint32_t sig_begin = 0, sig_end = 0;    // begin_signature, end_signature (+signature)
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
            if (strcmp(name, "begin_signature") == 0) e.sig_begin = u32(y + 4);
            if (strcmp(name, "end_signature") == 0) e.sig_end = u32(y + 4);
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
static bool dbg_req = false;
static uint32_t dbg_satp = 0;
static bool flop_fail = false;      // the datapath's flop forms disagreed with the direct ones
static bool lk_gnt = false;         // the bus lock's grant (HARTS > 1)

static void tick(Vrv32i_core* dut) {
    // the datapath's flop forms of the multi-cycle path's decisions (xm_q, xb_q) must agree
    // with the direct ones every cycle
    auto* dp = dut->rootp->rv32i_core->g_single__DOT__dp;
    if (!flop_fail && (dp->xmem != dp->xmem_ref || dp->xm_busy != dp->xm_busy_ref)) {
        printf("  cycle %llu: xmem %d/%d xm_busy %d/%d (flop/direct)\n", (unsigned long long)cycles,
               dp->xmem, dp->xmem_ref, dp->xm_busy, dp->xm_busy_ref);
        flop_fail = true;
    }
    // and so must the forwarding selects (register-number compares made a cycle ahead), while EX
    // holds a valid instruction
    if (!flop_fail && dp->ex_v && (dp->fwd_a != dp->fwd_a_ref || dp->fwd_b != dp->fwd_b_ref ||
                                   dp->lcn_q != dp->lcn_ref ||
                                   dp->alu_op_a != dp->alu_a_ref || dp->alu_op_b != dp->alu_b_ref)) {
        printf("  cycle %llu: fwd_a %d/%d fwd_b %d/%d lcn %d/%d (flop/direct)\n", (unsigned long long)cycles,
               dp->fwd_a, dp->fwd_a_ref, dp->fwd_b, dp->fwd_b_ref, dp->lcn_q, dp->lcn_ref);
        flop_fail = true;
    }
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
        if (we && adr == kDbgReq) { dbg_req = true; dbg_satp = dat; }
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
    // the bus lock (a core built with HARTS > 1, make sys-coh-test): this testbench is the only
    // other party, so it plays rv32i_coh's part with no other hart: the grant follows the
    // request a cycle later (with +rand, after 0-7 more cycles), and drops a cycle after it
    if (dut->lk_req_o) { if (!lk_gnt && (!rnd || rng() % 8 == 0)) lk_gnt = true; }
    else lk_gnt = false;
    dut->lk_gnt_i  = lk_gnt;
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

// ---------------------------------------------------------------- debugger
// A JTAG master for the DEBUG=1 core's TAP (rv32i_dtm), enough for a halt, an abstract
// register write and a resume (RISC-V debug spec 0.13.2). The TAP samples TCK with clk, so each
// half period is held for kHold clocks.
static const int kHold = 6;
static int jtag_bit(Vrv32i_core* dut, int tms, int tdi) {
    dut->jtag_tck = 0; dut->jtag_tms = tms; dut->jtag_tdi = tdi;
    for (int i = 0; i < kHold; i++) tick(dut);
    int tdo = dut->jtag_tdo;
    dut->jtag_tck = 1;
    for (int i = 0; i < kHold; i++) tick(dut);
    return tdo;
}
// from Run-Test/Idle, shift n bits through IR (ir) or DR, back to Run-Test/Idle
static uint64_t jtag_scan(Vrv32i_core* dut, bool ir, uint64_t v, int n) {
    jtag_bit(dut, 1, 0);                    // Select-DR
    if (ir) jtag_bit(dut, 1, 0);            // Select-IR
    jtag_bit(dut, 0, 0);                    // Capture
    jtag_bit(dut, 0, 0);                    // Shift
    uint64_t out = 0;
    for (int i = 0; i < n; i++)             // the last bit leaves for Exit1
        out |= uint64_t(jtag_bit(dut, i == n - 1, (v >> i) & 1)) << i;
    jtag_bit(dut, 1, 0);                    // Update
    jtag_bit(dut, 0, 0);                    // Run-Test/Idle
    for (int i = 0; i < 4; i++) jtag_bit(dut, 0, 0);   // the access finishes
    return out;
}
// one dmi access (op 1 read, 2 write); returns the data of a read, from a following nop scan
static uint32_t dmi(Vrv32i_core* dut, int op, uint32_t addr, uint32_t data = 0) {
    jtag_scan(dut, false, (uint64_t(addr) << 34) | (uint64_t(data) << 2) | uint64_t(op), 41);
    uint64_t r = jtag_scan(dut, false, 0, 41);
    if ((r & 3) != 0) printf("  dmi status %d at 0x%02x\n", int(r & 3), addr);
    return uint32_t(r >> 2);
}
static bool dbg_poll(Vrv32i_core* dut, uint32_t addr, uint32_t mask, uint32_t want) {
    for (int i = 0; i < 200; i++)
        if ((dmi(dut, 1, addr) & mask) == want) return true;
    return false;
}
// halt, satp = value (abstract command: access register 0x180, 32-bit, write), resume
static bool debugger_write_satp(Vrv32i_core* dut, uint32_t value) {
    for (int i = 0; i < 6; i++) jtag_bit(dut, 1, 0);   // Test-Logic-Reset
    jtag_bit(dut, 0, 0);                                // Run-Test/Idle
    jtag_scan(dut, true, 0x11, 5);                      // IR = dmi
    dmi(dut, 2, 0x10, 1);                               // dmcontrol.dmactive
    dmi(dut, 2, 0x10, (1u << 31) | 1);                  // haltreq
    if (!dbg_poll(dut, 0x11, 1u << 9, 1u << 9)) { printf("  debugger: no halt\n"); return false; }
    dmi(dut, 2, 0x10, 1);
    dmi(dut, 2, 0x04, value);                           // data0
    dmi(dut, 2, 0x17, (2u << 20) | (1u << 17) | (1u << 16) | 0x180);
    if (!dbg_poll(dut, 0x16, 1u << 12, 0)) { printf("  debugger: command busy\n"); return false; }
    uint32_t cs = dmi(dut, 1, 0x16);
    if ((cs >> 8) & 7) { printf("  debugger: cmderr %u\n", (cs >> 8) & 7); return false; }
    dmi(dut, 2, 0x10, (1u << 30) | 1);                  // resumereq
    if (!dbg_poll(dut, 0x11, 1u << 17, 1u << 17)) { printf("  debugger: no resume\n"); return false; }
    dmi(dut, 2, 0x10, 1);
    return true;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    const char* elf_path = nullptr;
    uint64_t timeout = 20000000;
    const char* vcd = nullptr;
    const char* sig_path = nullptr;
    for (int i = 1; i < argc; i++) {
        if (!strncmp(argv[i], "+timeout=", 9)) timeout = strtoull(argv[i] + 9, nullptr, 0);
        else if (!strncmp(argv[i], "+lat=", 5)) lat = atoi(argv[i] + 5);
        else if (!strcmp(argv[i], "+rand")) rnd = true;
        else if (!strncmp(argv[i], "+seed=", 6)) rng_state = strtoul(argv[i] + 6, nullptr, 0);
        else if (!strncmp(argv[i], "+vcd=", 5)) vcd = argv[i] + 5;
        else if (!strcmp(argv[i], "+quiet")) quiet = true;
        else if (!strncmp(argv[i], "+signature=", 11)) sig_path = argv[i] + 11;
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
        if (flop_fail) {
            printf("  FAIL  %-28s flop/direct mismatch\n", name);
            if (tfp) { tfp->close(); delete tfp; }
            delete dut;
            return 1;
        }
        if (dbg_req) {
            dbg_req = false;
            if (!debugger_write_satp(dut, dbg_satp)) {
                printf("  FAIL  %-28s debugger request failed\n", name);
                if (tfp) { tfp->close(); delete tfp; }
                delete dut;
                return 1;
            }
            regs[13] = 1;
            continue;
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
        // gp: the subtest number, in tests/sys and riscv-tests alike
        printf("  FAIL  %-28s no result after %llu cycles (gp %u)\n", name, (unsigned long long)cycles,
               core->g_single__DOT__dp->u_regfile->reg_list[3 - 1]);   // reg_list is [1:31]
    }
    // the memory between begin_signature and end_signature, one word a line, as Spike's
    // +signature writes it (the program cleans the data cache first: fence.i)
    if (sig_path && e.sig_end > e.sig_begin) {
        FILE* f = fopen(sig_path, "w");
        for (uint32_t a = e.sig_begin; a < e.sig_end; a += 4) {
            uint32_t o = a - kRamBase;
            fprintf(f, "%08x\n", uint32_t(ram[o]) | uint32_t(ram[o + 1]) << 8 |
                                 uint32_t(ram[o + 2]) << 16 | uint32_t(ram[o + 3]) << 24);
        }
        fclose(f);
    }
    if (tfp) { tfp->close(); delete tfp; }
    delete dut;
    return rc;
}
