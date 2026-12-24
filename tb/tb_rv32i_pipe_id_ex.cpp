// ID/EX register tb
//
// the flush contract here is not "the payload goes to zero" - it's "the control bits
// go inactive and the payload is don't-care". rv32i_pipe_id_ex leaves the payload
// alone deliberately, to keep redirect_taken off 185 flops at the end of the longest
// path in the core, so these checks pin both halves of that: control inactive, and
// the payload behaving exactly as if flush weren't asserted.

#include <cstdio>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vrv32i_pipe_id_ex.h"
#include "pipe_reg_model.hpp"

typedef Payload<234> IdEx;   // 193 + the trap fields (Csr, Mret, Trap, TrapCause, instr) + uses_rs1/2 on top

// bit 0 is the last declared member of id_ex_t, counting up
static const int kValidLsb    = 0;
static const int kWBSelLsb    = 1;   // 2 bits
static const int kJumpLsb     = 4;
static const int kBranchLsb   = 5;
static const int kMemWriteLsb = 6;
static const int kMemReadLsb  = 7;
static const int kRegWriteLsb = 8;
static const int kRs2ValLsb   = 65;  // 32 bits
static const int kRs1ValLsb   = 97;  // 32 bits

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

// what a flush should leave behind: p, with every control bit that makes an
// instruction do something driven inactive
static IdEx bubbled(const IdEx& p) {
    IdEx b = p;
    b.place(kValidLsb,    1, 0);
    b.place(kWBSelLsb,    2, 0);
    b.place(kJumpLsb,     1, 0);
    b.place(kBranchLsb,   1, 0);
    b.place(kMemWriteLsb, 1, 0);
    b.place(kMemReadLsb,  1, 0);
    b.place(kRegWriteLsb, 1, 0);
    return b;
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

    // en=1 and flush together: d still lands, its control bits arrive inactive
    dut->en = 1; dut->flush = 1;
    tick(dut, tfp);
    check(bubbled(next).matches(dut->q), "flush kills the control bits, d rides through");

    // en=0 and flush together: nothing new lands, and what's there goes inactive
    IdEx third;
    third.randomize(rng);
    third.store(dut->d);
    dut->en = 0;
    tick(dut, tfp);
    check(bubbled(next).matches(dut->q), "flush outranks en=0 without disturbing the payload");

    dut->en = 1; dut->flush = 0;
    tick(dut, tfp);
    check(third.matches(dut->q), "normal capture resumes after a bubble");

    // operand refresh: held, upd1/upd2 write upd_val into rs1_val/rs2_val and nothing else
    IdEx fourth;
    fourth.randomize(rng);
    fourth.store(dut->d);
    dut->en = 0; dut->upd1 = 1; dut->upd_val = 0x1234abcd;
    tick(dut, tfp);
    IdEx want = third;
    want.place(kRs1ValLsb, 32, 0x1234abcd);
    check(want.matches(dut->q), "held: upd1 refreshes rs1_val only");
    dut->upd1 = 0; dut->upd2 = 1; dut->upd_val = 0x0badf00d;
    tick(dut, tfp);
    want.place(kRs2ValLsb, 32, 0x0badf00d);
    check(want.matches(dut->q), "held: upd2 refreshes rs2_val only");
    dut->upd1 = 1; dut->upd2 = 1; dut->upd_val = 0x5a5a5a5a;
    dut->en = 1;
    tick(dut, tfp);
    check(fourth.matches(dut->q), "en=1 takes d, the refresh is ignored");
    dut->upd1 = 0; dut->upd2 = 0;
    third = fourth;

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
