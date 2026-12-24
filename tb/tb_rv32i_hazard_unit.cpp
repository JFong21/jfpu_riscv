// input space is small enough to go fully exhaustive
// load_use is the EX-side check: the instruction in EX (ex_valid) reads a register a load ahead
// of it hasn't delivered. hit_mem/hit_wb are flops rv32i_datapath computes a cycle ahead (the
// load in MEM; with LATE_LOAD also in WB). load_use holds IF/ID/EX like ex_busy (an M
// instruction waiting in EX) and mem_stall (a bus wait). Any hold outranks the redirect: a
// held instruction's branch compare isn't final, and the redirect comes from that instruction
//
// argv[2] says what LATE_LOAD the module was built with ("0"/"1", default "0"). With 0, hit_wb
// must be ignored.

#include <cstdio>
#include <cstdlib>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vrv32i_hazard_unit.h"

static int pass_count = 0;
static int fail_count = 0;
static vluint64_t sim_time = 0;
static bool late_load = false;

struct Inputs {
    bool ex_valid, hit_mem, hit_wb, redirect, mem_stall, ex_busy, refetch;
};

struct Outputs {
    bool pc_en, if_id_en, if_id_flush, id_ex_flush, load_use, id_ex_en;
};

static Outputs model(const Inputs& in) {
    bool load_use = in.ex_valid && (in.hit_mem || (late_load && in.hit_wb));
    if (in.mem_stall || in.ex_busy || load_use) return { false, false, false, false, load_use, false };
    // refetch (instruction cache miss, a flop) flushes IF/ID like a redirect but not ID/EX
    return { true, true, in.redirect || in.refetch, in.redirect, false, true };
}

static void drive(Vrv32i_hazard_unit* dut, const Inputs& in) {
    dut->ex_valid       = in.ex_valid;
    dut->hit_mem        = in.hit_mem;
    dut->hit_wb         = in.hit_wb;
    dut->redirect_taken = in.redirect;
    dut->mem_stall      = in.mem_stall;
    dut->ex_busy        = in.ex_busy;
    dut->refetch        = in.refetch;
    dut->eval();
}

static void check(Vrv32i_hazard_unit* dut, const Outputs& e, const char* name) {
    bool ok = dut->pc_en == e.pc_en && dut->if_id_en == e.if_id_en &&
              dut->if_id_flush == e.if_id_flush && dut->id_ex_flush == e.id_ex_flush &&
              dut->load_use == e.load_use && dut->id_ex_en == e.id_ex_en;
    if (ok) {
        pass_count += 6;
    } else {
        fail_count += 6;
        printf("FAIL [%s]: pc_en=%u if_id_en=%u if_id_flush=%u id_ex_flush=%u load_use=%u id_ex_en=%u "
               "expected %u/%u/%u/%u/%u/%u\n", name,
               dut->pc_en, dut->if_id_en, dut->if_id_flush, dut->id_ex_flush, dut->load_use, dut->id_ex_en,
               e.pc_en, e.if_id_en, e.if_id_flush, e.id_ex_flush, e.load_use, e.id_ex_en);
    }
}

struct Case { const char* name; Inputs in; Outputs exp; };

// {ex_valid, hit_mem, hit_wb, redirect, mem_stall, ex_busy, refetch}
static const Case kCases[] = {
    {"idle",                     {1, 0, 0, 0, 0, 0, 0}, {1, 1, 0, 0, 0, 1}},
    {"load in MEM",              {1, 1, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 1, 0}},
    {"bubble in EX never waits", {0, 1, 1, 0, 0, 0, 0}, {1, 1, 0, 0, 0, 1}},
    {"redirect alone",           {1, 0, 0, 1, 0, 0, 0}, {1, 1, 1, 1, 0, 1}},
    {"load_use beats redirect",  {1, 1, 0, 1, 0, 0, 0}, {0, 0, 0, 0, 1, 0}},
    {"bus wait freezes",         {1, 0, 0, 0, 1, 0, 0}, {0, 0, 0, 0, 0, 0}},
    {"bus wait and load_use",    {1, 1, 0, 0, 1, 0, 0}, {0, 0, 0, 0, 1, 0}},
    {"bus wait beats redirect",  {1, 0, 0, 1, 1, 0, 0}, {0, 0, 0, 0, 0, 0}},
    {"mdu busy holds",           {1, 0, 0, 0, 0, 1, 0}, {0, 0, 0, 0, 0, 0}},
    {"mdu busy and load_use",    {1, 1, 0, 0, 0, 1, 0}, {0, 0, 0, 0, 1, 0}},
    {"refetch flushes IF/ID",    {1, 0, 0, 0, 0, 0, 1}, {1, 1, 1, 0, 0, 1}},
    {"hold beats refetch",       {1, 1, 0, 0, 0, 0, 1}, {0, 0, 0, 0, 1, 0}},
};

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Verilated::traceEverOn(true);

    const char* vcd_path = (argc > 1) ? argv[1] : "waves/rv32i_hazard_unit.vcd";
    late_load = (argc > 2) && (std::strtol(argv[2], nullptr, 10) != 0);

    Vrv32i_hazard_unit* dut = new Vrv32i_hazard_unit;
    VerilatedVcdC* tfp = new VerilatedVcdC;
    dut->trace(tfp, 99);
    tfp->open(vcd_path);

    for (const Case& c : kCases) {
        drive(dut, c.in);
        tfp->dump(sim_time++);
        check(dut, c.exp, c.name);
    }

    // every input combination, hit_wb included (LATE_LOAD decides whether it counts)
    for (int v = 0; v < 128; v++) {
        Inputs in = {bool(v & 1), bool(v & 2), bool(v & 4), bool(v & 8), bool(v & 16), bool(v & 32),
                     bool(v & 64)};
        drive(dut, in);
        tfp->dump(sim_time++);
        check(dut, model(in), "sweep");
    }
    tfp->close();

    delete tfp;
    delete dut;

    printf("\n=== tb_rv32i_hazard_unit results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
