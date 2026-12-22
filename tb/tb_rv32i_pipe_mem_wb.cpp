// same deal as tb_pipe_ex_mem - no flush: advance with en, hold without it, clear on reset

#include <cstdio>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vrv32i_pipe_mem_wb.h"
#include "pipe_reg_model.hpp"

// 41 bits since mem_data left the struct, which verilator hands over as a plain uint64
// rather than a word array, so Payload's store/matches get a small adapter
typedef Payload<41> Pay;

static uint64_t as_q(const Pay& p) {
    return static_cast<uint64_t>(p.w[0]) | (static_cast<uint64_t>(p.w[1]) << 32);
}

static int pass_count = 0;
static int fail_count = 0;
static vluint64_t sim_time = 0;

static void tick(Vrv32i_pipe_mem_wb* dut, VerilatedVcdC* tfp) {
    dut->clk = 0; dut->eval(); tfp->dump(sim_time++);
    dut->clk = 1; dut->eval(); tfp->dump(sim_time++);
}

static void check(bool ok, const char* name) {
    if (ok) pass_count++;
    else { fail_count++; printf("FAIL [%s]\n", name); }
}

static bool q_is_zero(Vrv32i_pipe_mem_wb* dut) {
    return dut->q == 0;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Verilated::traceEverOn(true);

    const char* vcd_path = (argc > 1) ? argv[1] : "waves/rv32i_pipe_mem_wb.vcd";

    Vrv32i_pipe_mem_wb* dut = new Vrv32i_pipe_mem_wb;
    VerilatedVcdC* tfp = new VerilatedVcdC;
    dut->trace(tfp, 99);
    tfp->open(vcd_path);

    std::mt19937 rng(argc > 2 ? std::strtoul(argv[2], nullptr, 10) : 1);

    Pay p;
    p.randomize(rng);
    dut->d = as_q(p);
    // rst_n starts high for one eval, otherwise the async reset never sees an edge
    dut->clk = 0; dut->rst_n = 1; dut->eval();
    dut->rst_n = 0; dut->eval(); tfp->dump(sim_time++);
    check(q_is_zero(dut), "reset clears the payload");

    dut->rst_n = 1;
    dut->en = 1;
    uint64_t last = 0;
    for (int i = 0; i < 16; i++) {
        Pay r;
        r.randomize(rng);
        dut->d = as_q(r);
        tick(dut, tfp);
        check(dut->q == as_q(r), "payload advances one stage per edge");
        last = as_q(r);
    }
    dut->en = 0;
    for (int i = 0; i < 8; i++) {
        Pay r;
        r.randomize(rng);
        dut->d = as_q(r);
        tick(dut, tfp);
        check(dut->q == last, "payload holds while en is low");
    }
    dut->en = 1;
    {
        Pay r;
        r.randomize(rng);
        dut->d = as_q(r);
        tick(dut, tfp);
        check(dut->q == as_q(r), "payload advances again once en is back");
    }

    dut->rst_n = 0;
    dut->eval(); tfp->dump(sim_time++);
    check(q_is_zero(dut), "reset asserts without a clock edge");

    tfp->close();
    delete tfp;
    delete dut;

    printf("\n=== tb_rv32i_pipe_mem_wb results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
