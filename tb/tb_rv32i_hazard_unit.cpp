// input space is small enough to go fully exhaustive
// the one worth staring at is load_use and redirect_taken together - the redirect has to
// win on pc_en, or the pipe sits on a PC nothing will ever fetch. mem_stall (a bus wait)
// beats both: nothing moves and nothing is flushed. ex_busy (an M instruction waiting in EX)
// holds IF/ID/EX the same way
//
// argv[2] says what LATE_LOAD the module was built with ("0"/"1", default "0"). With 1, a
// load in MEM stalls its consumer in ID too, and the MEM-side inputs get their own sweep.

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
    uint32_t id_rs1, id_rs2, ex_rd;
    bool uses_rs1, uses_rs2, mem_read, redirect;
    uint32_t mem_rd = 0;
    bool mem_mem_read = false;
    bool mem_stall = false;
    bool ex_busy = false;
};

struct Outputs {
    bool pc_en, if_id_en, if_id_flush, id_ex_flush, load_use;
    bool id_ex_en = true;
};

// load_use comes out raw - the redirect must not mask it, only pc_en/if_id_en get that
static Outputs model(const Inputs& in) {
    bool hit_rs1  = in.uses_rs1 && in.ex_rd == in.id_rs1;
    bool hit_rs2  = in.uses_rs2 && in.ex_rd == in.id_rs2;
    bool ex_hit   = in.mem_read && in.ex_rd != 0 && (hit_rs1 || hit_rs2);
    bool mhit_rs1 = in.uses_rs1 && in.mem_rd == in.id_rs1;
    bool mhit_rs2 = in.uses_rs2 && in.mem_rd == in.id_rs2;
    bool mem_hit  = late_load && in.mem_mem_read && in.mem_rd != 0 && (mhit_rs1 || mhit_rs2);
    bool load_use = ex_hit || mem_hit;
    bool hold     = load_use && !in.redirect;
    if (in.mem_stall || in.ex_busy) return { false, false, false, false, load_use, false };
    return { !hold, !hold, in.redirect, in.redirect || load_use, load_use, true };
}

static void drive(Vrv32i_hazard_unit* dut, const Inputs& in) {
    dut->id_rs1         = in.id_rs1;
    dut->id_rs2         = in.id_rs2;
    dut->id_uses_rs1    = in.uses_rs1;
    dut->id_uses_rs2    = in.uses_rs2;
    dut->ex_MemRead     = in.mem_read;
    dut->ex_rd          = in.ex_rd;
    dut->redirect_taken = in.redirect;
    dut->mem_MemRead    = in.mem_mem_read;
    dut->mem_rd         = in.mem_rd;
    dut->mem_stall      = in.mem_stall;
    dut->ex_busy        = in.ex_busy;
    dut->eval();
}

static void check(Vrv32i_hazard_unit* dut, const Outputs& e, const char* name, int* reported) {
    bool ok = dut->pc_en == e.pc_en && dut->if_id_en == e.if_id_en &&
              dut->if_id_flush == e.if_id_flush && dut->id_ex_flush == e.id_ex_flush &&
              dut->load_use == e.load_use && dut->id_ex_en == e.id_ex_en;
    if (ok) {
        pass_count += 6;
    } else {
        fail_count += 6;
        if (!reported || (*reported)++ < 10) {
            printf("FAIL [%s]: pc_en=%u if_id_en=%u if_id_flush=%u id_ex_flush=%u load_use=%u "
                   "expected %u/%u/%u/%u/%u\n", name,
                   dut->pc_en, dut->if_id_en, dut->if_id_flush, dut->id_ex_flush, dut->load_use,
                   e.pc_en, e.if_id_en, e.if_id_flush, e.id_ex_flush, e.load_use);
        }
    }
}

struct Case { const char* name; Inputs in; Outputs exp; };

static const Case kCases[] = {
    {"idle",                    {5, 6, 0,  true, true,  false, false}, {1,1,0,0,0}},
    {"load into rs1",           {5, 6, 5,  true, true,  true,  false}, {0,0,0,1,1}},
    {"load into rs2",           {5, 6, 6,  true, true,  true,  false}, {0,0,0,1,1}},
    {"load into neither",       {5, 6, 9,  true, true,  true,  false}, {1,1,0,0,0}},
    {"load into x0",            {0, 0, 0,  true, true,  true,  false}, {1,1,0,0,0}},
    {"match but not a load",    {5, 6, 5,  true, true,  false, false}, {1,1,0,0,0}},
    {"match but rs1 unused",    {5, 6, 5,  false,true,  true,  false}, {1,1,0,0,0}},
    {"match but rs2 unused",    {5, 6, 6,  true, false, true,  false}, {1,1,0,0,0}},
    {"neither source used",     {5, 6, 5,  false,false, true,  false}, {1,1,0,0,0}},
    {"redirect alone",          {5, 6, 9,  true, true,  false, true }, {1,1,1,1,0}},
    {"redirect beats load_use", {5, 6, 5,  true, true,  true,  true }, {1,1,1,1,1}},
    {"bus wait freezes",        {5, 6, 9,  true, true,  false, false, 0, false, true}, {0,0,0,0,0,false}},
    {"bus wait beats load_use", {5, 6, 5,  true, true,  true,  false, 0, false, true}, {0,0,0,0,1,false}},
    {"bus wait beats redirect", {5, 6, 5,  true, true,  true,  true,  0, false, true}, {0,0,0,0,1,false}},
    {"mdu busy holds",          {5, 6, 9,  true, true,  false, false, 0, false, false, true}, {0,0,0,0,0,false}},
    {"mdu busy beats load_use", {5, 6, 5,  true, true,  true,  false, 0, false, false, true}, {0,0,0,0,1,false}},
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
        check(dut, c.exp, c.name, nullptr);
    }
    tfp->close();

    int reported = 0;
    for (uint32_t rs1 = 0; rs1 < 32; rs1++)
    for (uint32_t rs2 = 0; rs2 < 32; rs2++)
    for (uint32_t rd  = 0; rd  < 32; rd++)
    for (int u1 = 0; u1 < 2; u1++)
    for (int u2 = 0; u2 < 2; u2++)
    for (int mr = 0; mr < 2; mr++)
    for (int rt = 0; rt < 2; rt++)
    for (int st = 0; st < 4; st++) {
        Inputs in = {rs1, rs2, rd, (bool)u1, (bool)u2, (bool)mr, (bool)rt};
        in.mem_stall = st & 1;
        in.ex_busy = st >> 1;
        drive(dut, in);
        check(dut, model(in), "sweep", &reported);
    }

    // the MEM-side compare, with the EX side both quiet and hitting. LATE_LOAD=0 must ignore it
    for (uint32_t rs1 = 0; rs1 < 32; rs1++)
    for (uint32_t rs2 = 0; rs2 < 32; rs2++)
    for (uint32_t mrd = 0; mrd < 32; mrd++)
    for (int u1 = 0; u1 < 2; u1++)
    for (int u2 = 0; u2 < 2; u2++)
    for (int mmr = 0; mmr < 2; mmr++)
    for (int ex = 0; ex < 2; ex++)
    for (int rt = 0; rt < 2; rt++)
    for (int st = 0; st < 4; st++) {
        Inputs in = {rs1, rs2, ex ? rs1 : 0u, (bool)u1, (bool)u2, (bool)ex, (bool)rt};
        in.mem_stall = st & 1;
        in.ex_busy = st >> 1;
        in.mem_rd = mrd;
        in.mem_mem_read = mmr;
        drive(dut, in);
        check(dut, model(in), "mem sweep", &reported);
    }

    delete tfp;
    delete dut;

    printf("\n=== tb_rv32i_hazard_unit results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
