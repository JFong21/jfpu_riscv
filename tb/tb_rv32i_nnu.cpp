// rv32i_nnu tb - the Xjfnn unit on its own, driven the way rv32i_datapath drives it
//
// A random instruction stream, one instruction per "EX visit":
//   nn.mac  req for one cycle, committed (retired) or not (a trap/interrupt/replay killed it
//           in EX: it must leave no trace). Sometimes several cycles of hold first (a bus wait
//           or load-use), during which a and b are junk: only the committing cycle's operands
//           count. Never busy.
//   nn.acc, nn.rq  req until busy drops (hold sometimes delays the start); a and b are right
//           only in the first cycle that isn't held and go junk after it, even while the unit
//           still waits for older macs to land, as the forwarding mux moves on while MEM and
//           WB drain (an earlier version took them at the start, after the drain); the result
//           must match the reference and the latency must be the drain plus 1 (acc) or 4 (rq);
//           then committed (accumulator rewritten) or killed (accumulator untouched, as when an
//           interrupt takes it once the result is in).
//   gaps    req low for a few cycles (other instructions), which lets the mac pipeline drain.
// The reference keeps its own four accumulators and the arithmetic is plain C from the spec in
// docs/nn_extension.md (int8 dot product; requant as ml/intmodel.py writes it), not the RTL.

#include <cstdio>
#include <cstdint>
#include <random>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vrv32i_nnu.h"

static int pass_count = 0, fail_count = 0;
static vluint64_t sim_time = 0;
static Vrv32i_nnu* dut;
static VerilatedVcdC* tfp;
static bool tracing = true;

static int32_t ref_acc[4];
static int mac_age[4];   // cycles since each of the last two macs committed, for the drain

static int32_t dot4(uint32_t a, uint32_t b) {
    int32_t s = 0;
    for (int i = 0; i < 4; i++) s += (int8_t)(a >> (8 * i)) * (int8_t)(b >> (8 * i));
    return s;
}

static int32_t requant(int32_t acc, uint32_t cfg) {
    int64_t m = cfg & 0xFFFF, s = (cfg >> 16) & 0x1F, relu = (cfg >> 24) & 1;
    int64_t p = (int64_t)acc * m;
    if (s) p = (p + ((int64_t)1 << (s - 1))) >> s;
    int64_t lo = relu ? 0 : -128;
    if (p > 127) p = 127;
    if (p < lo) p = lo;
    return (int32_t)p;
}

static void tick() {
    dut->clk = 0; dut->eval(); if (tracing) tfp->dump(sim_time); sim_time++;
    dut->clk = 1; dut->eval(); if (tracing) tfp->dump(sim_time); sim_time++;
}

static void check(bool ok, const char* what, uint32_t got, uint32_t exp) {
    if (ok) { pass_count++; return; }
    if (fail_count++ < 15)
        printf("FAIL %s: got 0x%08x (%d) expected 0x%08x (%d)\n", what, got, (int)got, exp, (int)exp);
}

static std::mt19937 rng(2468);

static uint32_t pick() {
    switch (rng() % 6) {
    case 0:  return 0x80808080u;
    case 1:  return 0x7F7F7F7Fu;
    case 2:  return rng() & 0x01010101u ? 0x7F807F80u : 0x807F807Fu;
    default: return rng();
    }
}

static uint32_t pick_cfg() {
    uint32_t m = (rng() % 4 == 0) ? (rng() % 4 == 0 ? 0xFFFF : rng() % 4) : rng() & 0xFFFF;
    uint32_t s = rng() % 32, relu = rng() & 1;
    return m | (s << 16) | (relu << 24) | (rng() & 0xFEE00000u);   // junk in the unused bits
}

// cycles in flight: the mac pipeline is empty once the last committed mac is 3 cycles old
static int inflight = 0;     // drain cycles still to go
static void step() {
    tick();
    if (inflight) inflight--;
}

static void gap(int n) {
    dut->req = 0; dut->commit = 0; dut->advance = 1; dut->hold = 0;
    for (int i = 0; i < n; i++) { dut->a = rng(); dut->b = rng(); dut->eval(); step(); }
    dut->advance = 0;
}

static void mac() {
    uint32_t idx = rng() % 4, a = pick(), b = pick();
    bool commit = rng() % 8 != 0;
    int hold = (rng() % 4 == 0) ? 1 + rng() % 3 : 0;
    dut->req = 1; dut->op = 0; dut->idx = idx; dut->advance = 0; dut->commit = 0;
    for (int c = 0; c < hold; c++) {
        dut->hold = 1; dut->a = rng(); dut->b = rng(); dut->eval();
        check(!dut->busy, "mac busy", dut->busy, 0);
        step();
    }
    dut->hold = 0; dut->a = a; dut->b = b; dut->commit = commit; dut->advance = 1; dut->eval();
    check(!dut->busy, "mac busy", dut->busy, 0);
    step();
    dut->commit = 0; dut->advance = 0;
    if (commit) { ref_acc[idx] += dot4(a, b); inflight = 2; }
}

static void rd_op(bool rq) {
    uint32_t idx = rng() % 4, a = rq ? pick_cfg() : pick(), b = pick();
    bool commit = rng() % 6 != 0;
    int pre = (rng() % 4 == 0) ? 1 + rng() % 3 : 0;
    int32_t exp = rq ? requant(ref_acc[idx], a) : ref_acc[idx];
    int drain = inflight;
    int lat = (pre > drain ? pre : drain) + (rq ? 4 : 1);
    dut->req = 1; dut->op = rq ? 2 : 1; dut->idx = idx; dut->advance = 0; dut->commit = 0;
    dut->a = a; dut->b = b;
    int busy = 0;
    for (int c = 0; ; c++) {
        dut->hold = c < pre;
        if (c > pre) { dut->a = rng(); dut->b = rng(); }    // the forwarding mux moves on
        dut->eval();
        if (!dut->busy) break;
        busy++;
        step();
        if (busy > 50) break;
    }
    check(busy == lat, rq ? "rq latency" : "acc latency", busy, lat);
    check(dut->result == (uint32_t)exp, rq ? "rq result" : "acc result", dut->result, exp);
    // sometimes a bus wait holds it in EX after the result is in: it stays put
    if (rng() % 4 == 0) {
        dut->hold = 1; dut->a = rng(); dut->b = rng(); dut->eval(); step();
        dut->eval();
        check(!dut->busy && dut->result == (uint32_t)exp, "result held", dut->result, exp);
    }
    dut->hold = 0; dut->commit = commit; dut->advance = 1; dut->eval();
    step();
    dut->commit = 0; dut->advance = 0;
    if (commit) ref_acc[idx] = (int32_t)(rq ? b : a);
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Verilated::traceEverOn(true);
    const char* vcd_path = (argc > 1) ? argv[1] : "waves/rv32i_nnu.vcd";

    dut = new Vrv32i_nnu;
    tfp = new VerilatedVcdC;
    dut->trace(tfp, 99);
    tfp->open(vcd_path);

    dut->rst_n = 0; dut->req = 0; dut->hold = 0; dut->advance = 0; dut->commit = 0;
    tick(); tick();
    dut->rst_n = 1;
    tick();
    dut->eval();
    check(!dut->busy, "reset busy", dut->busy, 0);

    for (int i = 0; i < 200000; i++) {
        if (i == 2000) { tfp->close(); tracing = false; }
        switch (rng() % 10) {
        case 0: case 1: case 2: case 3: case 4: mac(); break;
        case 5: case 6: rd_op(false); break;
        case 7: case 8: rd_op(true); break;
        default: gap(1 + rng() % 3); break;
        }
    }
    // and every accumulator at the end
    for (uint32_t idx = 0; idx < 4; idx++) {
        gap(3);
        dut->req = 1; dut->op = 1; dut->idx = idx; dut->a = 0; dut->eval();
        int n = 0;
        while (dut->busy && n++ < 10) { step(); dut->eval(); }
        check(dut->result == (uint32_t)ref_acc[idx], "final acc", dut->result, ref_acc[idx]);
        dut->commit = 1; dut->advance = 1; step(); dut->commit = 0; dut->advance = 0;
        ref_acc[idx] = 0;
    }

    if (tracing) tfp->close();
    delete tfp;
    delete dut;
    printf("\n=== tb_rv32i_nnu results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
