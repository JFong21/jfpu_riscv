// IF/ID register tb
//
// the flush clears valid and nothing else. pc, pc_plus_4 and instr ride through it,
// because rv32i_datapath reads none of them when valid is low - that keeps
// redirect_taken off 96 flops. Reset is still a full nop payload, so a fresh core
// starts on something that reads as addi x0,x0,0 in the waves.

#include <cstdio>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vrv32i_pipe_if_id.h"
#include "pipe_reg_model.hpp"

typedef Payload<97> IfId;   // pc, pc_plus_4, instr, valid

static const int kValidLsb = 0;
static const int kInstrLsb = 1;

static int pass_count = 0;
static int fail_count = 0;
static vluint64_t sim_time = 0;

static void tick(Vrv32i_pipe_if_id* dut, VerilatedVcdC* tfp) {
    dut->clk = 0; dut->eval(); tfp->dump(sim_time++);
    dut->clk = 1; dut->eval(); tfp->dump(sim_time++);
}

static void check(bool ok, const char* name) {
    if (ok) pass_count++;
    else { fail_count++; printf("FAIL [%s]\n", name); }
}

// the reset payload: an explicit nop with valid low
static IfId bubble() {
    IfId b;
    b.place(kInstrLsb, 32, 0x00000013);
    return b;
}

// what a flush should leave behind: p with valid low, everything else untouched
static IfId killed(const IfId& p) {
    IfId k = p;
    k.place(kValidLsb, 1, 0);
    return k;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Verilated::traceEverOn(true);

    const char* vcd_path = (argc > 1) ? argv[1] : "waves/rv32i_pipe_if_id.vcd";

    Vrv32i_pipe_if_id* dut = new Vrv32i_pipe_if_id;
    VerilatedVcdC* tfp = new VerilatedVcdC;
    dut->trace(tfp, 99);
    tfp->open(vcd_path);

    std::mt19937 rng(argc > 2 ? std::strtoul(argv[2], nullptr, 10) : 1);
    const IfId nop = bubble();

    IfId p;
    p.randomize(rng);
    p.store(dut->d);
    dut->en = 1; dut->flush = 0;
    // rst_n starts high for one eval, otherwise the async reset never sees an edge
    dut->clk = 0; dut->rst_n = 1; dut->eval();
    dut->rst_n = 0; dut->eval(); tfp->dump(sim_time++);
    check(nop.matches(dut->q), "reset holds a nop, not an all-zero word");

    dut->rst_n = 1;
    tick(dut, tfp);
    check(p.matches(dut->q), "en=1 captures d");

    IfId next;
    next.randomize(rng);
    next.store(dut->d);
    dut->en = 0;
    tick(dut, tfp);
    check(p.matches(dut->q), "en=0 holds the previous payload");

    // en=1 and flush together: d still lands, but it lands dead
    dut->en = 1; dut->flush = 1;
    tick(dut, tfp);
    check(killed(next).matches(dut->q), "flush clears valid, d rides through");

    // en=0 and flush together: nothing new lands, valid stays down
    IfId third;
    third.randomize(rng);
    third.store(dut->d);
    dut->en = 0;
    tick(dut, tfp);
    check(killed(next).matches(dut->q), "flush outranks en=0 without disturbing the payload");

    dut->en = 1; dut->flush = 0;
    tick(dut, tfp);
    check(third.matches(dut->q), "normal capture resumes after a flush");

    // async assert: no clock edge involved
    dut->rst_n = 0;
    dut->eval(); tfp->dump(sim_time++);
    check(nop.matches(dut->q), "reset asserts without a clock edge");

    tfp->close();
    delete tfp;
    delete dut;

    printf("\n=== tb_rv32i_pipe_if_id results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
