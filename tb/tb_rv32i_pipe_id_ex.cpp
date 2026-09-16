// ID/EX register tb

#include <cstdio>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vrv32i_pipe_id_ex.h"
#include "pipe_reg_model.hpp"

typedef Payload<193> IdEx;

static int pass_count = 0;
static int fail_count = 0;
static vluint64_t sim_time = 0;

static void tick(Vrv32i_pipe_id_ex* dut, VerilatedVcdC* tfp) {
    dut->clk = 0; dut->eval(); tfp->dump(sim_time++);
    dut->clk = 1; dut->eval(); tfp->dump(sim_time++);
}

static void check(bool ok, const char* name) {
    if (ok) pass_count++;
    else { fail_count++; printf("FAIL [%s]\n", name); }
}

static bool q_is_zero(Vrv32i_pipe_id_ex* dut) {
    for (int i = 0; i < IdEx::kWords; i++) if (dut->q[i]) return false;
    return true;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Verilated::traceEverOn(true);

    const char* vcd_path = (argc > 1) ? argv[1] : "waves/rv32i_pipe_id_ex.vcd";

    Vrv32i_pipe_id_ex* dut = new Vrv32i_pipe_id_ex;
    VerilatedVcdC* tfp = new VerilatedVcdC;
    dut->trace(tfp, 99);
    tfp->open(vcd_path);

    std::mt19937 rng(argc > 2 ? std::strtoul(argv[2], nullptr, 10) : 1);

    IdEx p;
    p.randomize(rng);
    p.store(dut->d);
    dut->en = 1; dut->flush = 0;
    // rst_n starts high for one eval, otherwise the async reset never sees an edge
    dut->clk = 0; dut->rst_n = 1; dut->eval();
    dut->rst_n = 0; dut->eval(); tfp->dump(sim_time++);
    check(q_is_zero(dut), "reset clears the payload");

    dut->rst_n = 1;
    tick(dut, tfp);
    check(p.matches(dut->q), "en=1 captures d");

    IdEx next;
    next.randomize(rng);
    next.store(dut->d);
    dut->en = 0;
    tick(dut, tfp);
    check(p.matches(dut->q), "en=0 holds the previous payload");

    dut->en = 1; dut->flush = 1;
    tick(dut, tfp);
    check(q_is_zero(dut), "flush bubbles the stage even with en=1");

    dut->flush = 0;
    tick(dut, tfp);
    check(next.matches(dut->q), "normal capture resumes after a bubble");

    // ten random payloads back to back
    for (int i = 0; i < 10; i++) {
        IdEx r;
        r.randomize(rng);
        r.store(dut->d);
        tick(dut, tfp);
        check(r.matches(dut->q), "random payload passes through unchanged");
    }

    dut->rst_n = 0;
    dut->eval(); tfp->dump(sim_time++);
    check(q_is_zero(dut), "reset asserts without a clock edge");

    tfp->close();
    delete tfp;
    delete dut;

    printf("\n=== tb_rv32i_pipe_id_ex results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
