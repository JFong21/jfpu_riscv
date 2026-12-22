// this boundary never flushes, so all there is to check is that it advances on every edge
// with en, holds without it (rv32i_dbus freezing the pipeline), and clears on reset

#include <cstdio>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vrv32i_pipe_ex_mem.h"
#include "pipe_reg_model.hpp"

typedef Payload<78> Pay;

static int pass_count = 0;
static int fail_count = 0;
static vluint64_t sim_time = 0;

static void tick(Vrv32i_pipe_ex_mem* dut, VerilatedVcdC* tfp) {
    dut->clk = 0; dut->eval(); tfp->dump(sim_time++);
    dut->clk = 1; dut->eval(); tfp->dump(sim_time++);
}

static void check(bool ok, const char* name) {
    if (ok) pass_count++;
    else { fail_count++; printf("FAIL [%s]\n", name); }
}

static bool q_is_zero(Vrv32i_pipe_ex_mem* dut) {
    for (int i = 0; i < Pay::kWords; i++) if (dut->q[i]) return false;
    return true;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Verilated::traceEverOn(true);

    const char* vcd_path = (argc > 1) ? argv[1] : "waves/rv32i_pipe_ex_mem.vcd";

    Vrv32i_pipe_ex_mem* dut = new Vrv32i_pipe_ex_mem;
    VerilatedVcdC* tfp = new VerilatedVcdC;
    dut->trace(tfp, 99);
    tfp->open(vcd_path);

    std::mt19937 rng(argc > 2 ? std::strtoul(argv[2], nullptr, 10) : 1);

    Pay p;
    p.randomize(rng);
    p.store(dut->d);
    // rst_n starts high for one eval, otherwise the async reset never sees an edge
    dut->clk = 0; dut->rst_n = 1; dut->eval();
    dut->rst_n = 0; dut->eval(); tfp->dump(sim_time++);
    check(q_is_zero(dut), "reset clears the payload");

    dut->rst_n = 1;
    dut->en = 1;
    Pay last;
    for (int i = 0; i < 16; i++) {
        Pay r;
        r.randomize(rng);
        r.store(dut->d);
        tick(dut, tfp);
        check(r.matches(dut->q), "payload advances one stage per edge");
        last = r;
    }
    // en low: q holds whatever d does, for as long as it lasts
    dut->en = 0;
    for (int i = 0; i < 8; i++) {
        Pay r;
        r.randomize(rng);
        r.store(dut->d);
        tick(dut, tfp);
        check(last.matches(dut->q), "payload holds while en is low");
    }
    dut->en = 1;
    {
        Pay r;
        r.randomize(rng);
        r.store(dut->d);
        tick(dut, tfp);
        check(r.matches(dut->q), "payload advances again once en is back");
    }

    dut->rst_n = 0;
    dut->eval(); tfp->dump(sim_time++);
    check(q_is_zero(dut), "reset asserts without a clock edge");

    tfp->close();
    delete tfp;
    delete dut;

    printf("\n=== tb_rv32i_pipe_ex_mem results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
