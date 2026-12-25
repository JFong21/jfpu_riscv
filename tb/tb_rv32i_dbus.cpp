// rv32i_dbus tb. per cycle it drives one MEM-stage request plus whatever the RAM and the Wishbone
// slave are handing back, then checks:
//   now      - RAM vs MMIO steering, stb/cyc/we/adr/sel/dat, and the stall it raises
//   WB       - rdata for the access in WB, from RAM or from the ack, held for as long as the
//              pipeline stays frozen
// the slave here raises stall_i and delays its acks at random, and the request is held while
// stall is high, the way the datapath holds EX/MEM
// DMEM_SYNC is baked in at Verilate time, pass the same as argv[2] ("0"/"1")
// lanes and extends are worked out on a byte array in here, not mirrored from rv32i_pkg

#include <cstdio>
#include <cstdlib>
#include <random>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vrv32i_dbus.h"

static const uint32_t kIoBase = 0x10000000;
static const uint32_t kIoMask = 0xF0000000;

static int pass_count = 0;
static int fail_count = 0;
static int reported = 0;
static vluint64_t sim_time = 0;

static void check(uint32_t got, uint32_t expected, const char* what, int cycle) {
    if (got == expected) {
        pass_count++;
    } else {
        fail_count++;
        if (reported++ < 20)
            printf("FAIL [cycle %d %s]: got=0x%08x expected=0x%08x\n", cycle, what, got, expected);
    }
}

struct Req {
    uint32_t addr, wdata, funct3;
    bool re, we;
};

static bool is_io(uint32_t a) { return (a & kIoMask) == kIoBase; }

// width in bytes for a funct3, 0 for codes that touch nothing
static int store_width(uint32_t f3) { return f3 == 0 ? 1 : f3 == 1 ? 2 : f3 == 2 ? 4 : 0; }
static int load_width(uint32_t f3) {
    switch (f3) { case 0: case 4: return 1; case 1: case 5: return 2; case 2: return 4; default: return 0; }
}

// first byte lane a width lands on: sb uses the offset, sh rounds down to even, sw starts at 0
static int base_lane(int width, uint32_t off) { return width == 1 ? off : width == 2 ? (off & 2) : 0; }

static uint32_t sel_for(int width, uint32_t off) {
    uint32_t sel = 0;
    for (int i = 0; i < width; i++) sel |= 1u << (base_lane(width, off) + i);
    return sel;
}

static uint32_t dat_for(uint32_t f3, uint32_t off, uint32_t data) {
    int w = store_width(f3);
    uint8_t lanes[4] = {0, 0, 0, 0};
    for (int i = 0; i < w; i++) lanes[base_lane(w, off) + i] = (data >> (8 * i)) & 0xFF;
    return lanes[0] | (lanes[1] << 8) | (lanes[2] << 16) | (static_cast<uint32_t>(lanes[3]) << 24);
}

static uint32_t extend_for(uint32_t f3, uint32_t off, uint32_t word) {
    int w = load_width(f3);
    if (!w) return 0;
    uint32_t v = 0;
    for (int i = 0; i < w; i++) v |= ((word >> (8 * (base_lane(w, off) + i))) & 0xFF) << (8 * i);
    bool is_signed = f3 < 4 && w < 4;
    if (is_signed && (v >> (8 * w - 1)) & 1) v |= ~0u << (8 * w);
    return v;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Verilated::traceEverOn(true);

    const char* vcd_path = (argc > 1) ? argv[1] : "waves/rv32i_dbus.vcd";
    const bool sync = (argc > 2) && (std::strtol(argv[2], nullptr, 10) != 0);

    Vrv32i_dbus* dut = new Vrv32i_dbus;
    VerilatedVcdC* tfp = new VerilatedVcdC;
    dut->trace(tfp, 99);
    tfp->open(vcd_path);

    std::mt19937 rng(argc > 3 ? std::strtoul(argv[3], nullptr, 10) : 1);
    std::uniform_int_distribution<uint32_t> any;

    // addresses that sit right on the decode boundary get picked on purpose
    static const uint32_t kEdges[] = {
        0x00000000, 0x00000ffc, 0x0ffffffc, 0x0fffffff, 0x10000000, 0x10000003,
        0x1ffffffc, 0x1fffffff, 0x20000000, 0x90000000, 0x11111111, 0x01000000,
    };

    auto gen = [&](int i) {
        Req r;
        uint32_t pick = any(rng) % 8;
        if (i < 40)          r.addr = kEdges[i % 12] + (any(rng) & 3);
        else if (pick < 4)   r.addr = kIoBase + (any(rng) & 0xff);
        else if (pick < 7)   r.addr = any(rng) & 0xfff;
        else                 r.addr = any(rng);
        r.wdata  = any(rng);
        // mostly real widths, now and then one of the codes that touch nothing
        static const uint32_t kF3[] = {0, 1, 2, 4, 5};
        r.funct3 = (any(rng) % 10 == 0) ? (any(rng) & 7) : kF3[any(rng) % 5];
        uint32_t kind = any(rng) % 3;             // idle, read, write
        r.re = kind == 1;
        r.we = kind == 2;
        return r;
    };

    dut->clk = 0; dut->rst_n = 0;
    dut->re = 0; dut->we = 0; dut->addr = 0; dut->wdata = 0; dut->funct3 = 0;
    dut->dec_addr = 0; dut->alt = 0; dut->alt_dec = 0;
    dut->ram_rdata = 0; dut->wb_ack_i = 0; dut->wb_dat_i = 0; dut->wb_stall_i = 0;
    dut->eval(); tfp->dump(sim_time++);
    dut->clk = 1; dut->eval(); tfp->dump(sim_time++);
    dut->rst_n = 1;

    // the access in WB: what it was, and once known, the value rdata must give for it
    Req wb = {0, 0, 0, false, false};
    bool wb_valid = false, wb_known = false;
    uint32_t wb_val = 0;
    uint32_t prev_ram = 0;          // async RAM: what it read in the cycle before
    bool io_out = false;            // the slave has taken a request it hasn't acked
    bool stalled = false;           // last cycle froze the pipeline: MEM holds its request
    Req r = gen(0);
    int stalls = 0, waits = 0, holds = 0;

    bool alt_now = false; uint32_t junk = 0;
    for (int c = 0; c < 20000; c++) {
        if (!stalled) r = gen(c);
        uint32_t ram_now = any(rng);
        // the slave: acks only what it has taken, now or a few cycles later; stall_i at random,
        // also when there's no request (it must not matter then)
        bool ack = io_out && (any(rng) % 3 != 0);
        bool stall_i = (any(rng) % 4) == 0;
        uint32_t slave_word = any(rng);

        dut->addr = r.addr; dut->wdata = r.wdata; dut->funct3 = r.funct3;
        // the slave decode comes from dec_addr, or alt_dec with alt (a debugger or walker
        // access, which rv32i_core also muxes onto addr and decodes itself): half the time
        // present it as theirs, with a stale MEM-stage address on dec_addr that must not matter
        // (held while stalled)
        if (!stalled) { alt_now = any(rng) & 1; junk = any(rng); }
        dut->alt = alt_now;
        dut->dec_addr = alt_now ? junk : r.addr;
        dut->alt_dec = alt_now ? (is_io(r.addr) ? 2 : 0) : (junk & 7);
        dut->re = r.re; dut->we = r.we;
        dut->ram_rdata = ram_now;
        dut->wb_ack_i = ack;
        dut->wb_dat_i = slave_word;
        dut->wb_stall_i = stall_i;
        dut->clk = 0; dut->eval(); tfp->dump(sim_time++);

        bool io = is_io(r.addr);
        bool req = io && (r.re || r.we);
        uint32_t off = r.addr & 3;
        bool wb_wait = io_out && !ack;
        bool stb = req && !wb_wait;
        bool stall = wb_wait || (stb && stall_i);

        check(dut->ram_re, r.re && !io, "ram_re", c);
        check(dut->ram_we, r.we && !io, "ram_we", c);
        check(dut->wb_stb_o, stb, "stb", c);
        check(dut->wb_cyc_o, req || io_out, "cyc", c);
        check(dut->stall, stall, "stall", c);
        if (stb) {
            check(dut->wb_we_o, r.we, "we", c);
            check(dut->wb_adr_o, r.addr & ~3u, "adr", c);
            if (r.we) {
                check(dut->wb_sel_o, sel_for(store_width(r.funct3), off), "sel (store)", c);
                check(dut->wb_dat_o, dat_for(r.funct3, off, r.wdata), "dat (store)", c);
            } else {
                check(dut->wb_sel_o, sel_for(load_width(r.funct3), off), "sel (load)", c);
            }
        }

        // WB: an MMIO read's value comes with its ack, a RAM read's in its first WB cycle;
        // after that it must not change until WB moves on
        if (wb_valid && wb.re && !wb_known) {
            bool wb_io = is_io(wb.addr);
            if (wb_io && !wb_wait) {
                wb_val = extend_for(wb.funct3, wb.addr & 3, slave_word);
                wb_known = true;
            } else if (!wb_io) {
                // first WB cycle: the BRAM's output now, or the LUTRAM read registered last cycle
                wb_val = sync ? ram_now : prev_ram;
                wb_known = true;
            }
        }
        if (wb_valid && wb.re && wb_known) {
            check(dut->rdata, wb_val, is_io(wb.addr) ? "rdata (mmio)" : "rdata (ram)", c);
            if (stall && !wb_wait) holds++;
        }
        stalls += stall;
        waits += wb_wait;

        dut->clk = 1; dut->eval(); tfp->dump(sim_time++);

        if (stb && !stall_i) io_out = true;
        else if (ack)        io_out = false;
        if (!stall) {
            wb = r;
            wb_valid = true;
            wb_known = false;
        }
        stalled = stall;
        prev_ram = ram_now;
    }
    if (stalls < 1000 || waits < 500 || holds < 200) {
        fail_count++;
        printf("FAIL: too few frozen cycles to mean much (stall %d, ack wait %d, held %d)\n",
               stalls, waits, holds);
    }

    // a request taken and not acked: reset has to drop cyc
    dut->addr = kIoBase; dut->dec_addr = kIoBase; dut->alt = 0; dut->re = 1; dut->we = 0; dut->wb_stall_i = 0; dut->wb_ack_i = 0;
    dut->clk = 0; dut->eval();
    dut->clk = 1; dut->eval();
    dut->re = 0;
    dut->clk = 0; dut->eval();
    check(dut->wb_cyc_o, 1, "cyc held while the ack is late", -1);
    check(dut->stall, 1, "a late ack stalls", -1);
    dut->rst_n = 0; dut->eval(); tfp->dump(sim_time++);
    check(dut->wb_cyc_o, 0, "reset clears the pending cyc", -1);
    check(dut->stall, 0, "reset clears the stall", -1);

    tfp->close();
    delete tfp;
    delete dut;

    printf("\n=== tb_rv32i_dbus results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
