// rv32i_mdu tb - the M extension unit on its own, driven the way rv32i_datapath drives it
//
// Each operation: req goes high with op/a/b (an M instruction reaches EX), sometimes with
// `hold` (a bus wait) for a few cycles first, which must delay the start. After the start a
// and b change every cycle, as the forwarding mux does while MEM and WB drain, so a result that
// didn't latch its operands shows up wrong. busy must stay high for exactly 4 cycles after the
// start for a multiply and 35 for a divide, then drop with the result; the result must stay put
// while the instruction waits on a later bus wait; advance then clears the unit for the next
// one, which sometimes starts in the very next cycle (back-to-back M instructions).
//
// The oracle is plain C on int64, written from the spec's table (divide by zero, INT_MIN / -1),
// not from the RTL. Corner operands are crossed with every op, then random ones.

#include <cstdio>
#include <cstdint>
#include <random>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vrv32i_mdu.h"

static int pass_count = 0, fail_count = 0;
static vluint64_t sim_time = 0;
static Vrv32i_mdu* dut;
static VerilatedVcdC* tfp;
static bool tracing = true;

static const char* kOp[8] = {"mul", "mulh", "mulhsu", "mulhu", "div", "divu", "rem", "remu"};

static uint32_t ref_mdu(uint32_t op, uint32_t a, uint32_t b) {
    int64_t as = (int32_t)a, bs = (int32_t)b;
    uint64_t au = a, bu = b;
    switch (op) {
    case 0: return (uint32_t)(au * bu);
    case 1: return (uint32_t)((uint64_t)(as * bs) >> 32);
    case 2: return (uint32_t)((uint64_t)(as * (int64_t)bu) >> 32);
    case 3: return (uint32_t)((au * bu) >> 32);
    case 4:
        if (b == 0) return 0xFFFFFFFFu;
        if (a == 0x80000000u && b == 0xFFFFFFFFu) return 0x80000000u;
        return (uint32_t)(int32_t)(as / bs);
    case 5: return b == 0 ? 0xFFFFFFFFu : a / b;
    case 6:
        if (b == 0) return a;
        if (a == 0x80000000u && b == 0xFFFFFFFFu) return 0;
        return (uint32_t)(int32_t)(as % bs);
    default: return b == 0 ? a : a % b;
    }
}

static void tick() {
    dut->clk = 0; dut->eval(); if (tracing) tfp->dump(sim_time); sim_time++;
    dut->clk = 1; dut->eval(); if (tracing) tfp->dump(sim_time); sim_time++;
}

static void check(bool ok, const char* what, uint32_t op, uint32_t a, uint32_t b, uint32_t got,
                  uint32_t exp) {
    if (ok) { pass_count++; return; }
    if (fail_count++ < 15)
        printf("FAIL %s: %s 0x%08x, 0x%08x: got 0x%08x (%u) expected 0x%08x (%u)\n",
               what, kOp[op], a, b, got, got, exp, exp);
}

static std::mt19937 rng(12345);

// one M instruction through EX; next_req: another one follows right behind it
static void run(uint32_t op, uint32_t a, uint32_t b) {
    int pre_hold  = (rng() % 4 == 0) ? 1 + rng() % 3 : 0;
    int post_hold = (rng() % 4 == 0) ? 1 + rng() % 3 : 0;
    uint32_t exp  = ref_mdu(op, a, b);
    int lat       = op >= 4 ? 35 : 4;

    // EX holds it, frozen by a bus wait first if pre_hold
    dut->req = 1; dut->op = op; dut->a = a; dut->b = b; dut->advance = 0;
    int busy_cycles = 0;
    for (int c = 0; ; c++) {
        dut->hold = c < pre_hold;
        if (c > pre_hold) { dut->a = rng(); dut->b = rng(); }  // the forwarding mux moves on
        dut->eval();
        if (!dut->busy) break;
        busy_cycles++;
        tick();
        if (busy_cycles > 100) break;
    }
    check(busy_cycles == pre_hold + lat, "latency", op, a, b, busy_cycles, pre_hold + lat);
    check(dut->result == exp, "result", op, a, b, dut->result, exp);

    // done, but a bus wait holds it in EX: busy stays low and the result stays put
    for (int c = 0; c < post_hold; c++) {
        dut->hold = 1; dut->a = rng(); dut->b = rng(); dut->eval();
        check(!dut->busy, "busy after done", op, a, b, dut->busy, 0);
        tick();
        dut->eval();
        check(dut->result == exp, "result held", op, a, b, dut->result, exp);
    }

    // it leaves EX: ID/EX loads the next instruction on this edge
    dut->hold = 0; dut->advance = 1; dut->eval();
    tick();
    dut->advance = 0;
    // sometimes a non-M instruction in between, which must not start anything
    if (rng() % 2) {
        dut->req = 0; dut->eval();
        check(!dut->busy, "idle busy", op, a, b, dut->busy, 0);
        dut->advance = 1; tick(); dut->advance = 0;
    }
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Verilated::traceEverOn(true);
    const char* vcd_path = (argc > 1) ? argv[1] : "waves/rv32i_mdu.vcd";

    dut = new Vrv32i_mdu;
    tfp = new VerilatedVcdC;
    dut->trace(tfp, 99);
    tfp->open(vcd_path);

    dut->rst_n = 0; dut->req = 0; dut->hold = 0; dut->advance = 0;
    tick(); tick();
    dut->rst_n = 1;
    tick();
    dut->eval();
    check(!dut->busy, "reset busy", 0, 0, 0, dut->busy, 0);

    static const uint32_t corners[] = {
        0, 1, 2, 3, 7, 0xFFFFFFFFu, 0xFFFFFFFEu, 0x80000000u, 0x80000001u, 0x7FFFFFFFu,
        0x7FFFFFFEu, 0x0000FFFFu, 0x00010000u, 0xFFFF0000u, 0xFFFF8000u, 0x00008000u,
        0x00007FFFu, 0x12345678u, 0xDEADBEEFu, 10, 0xFFFFFFF6u,
    };
    for (uint32_t op = 0; op < 8; op++)
        for (uint32_t a : corners)
            for (uint32_t b : corners)
                run(op, a, b);
    tfp->close();
    tracing = false;

    // random, with small and power-of-two operands mixed in so the divider sees short answers
    for (int i = 0; i < 40000; i++) {
        auto pick = [&]() -> uint32_t {
            switch (rng() % 5) {
            case 0:  return rng() & 0xFF;
            case 1:  return (uint32_t)-(int32_t)(rng() & 0xFF);
            case 2:  return 1u << (rng() % 32);
            default: return rng();
            }
        };
        run(rng() % 8, pick(), pick());
    }

    delete tfp;
    delete dut;
    printf("\n=== tb_rv32i_mdu results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
