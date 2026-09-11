// conditions checked against a longhand table, not the funct3[2]/funct3[0] trick the RTL pulls
// the sweep at the end also covers the two funct3 values a real branch never produces

#include <cstdio>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vbranch_unit.h"

static int pass_count = 0;
static int fail_count = 0;
static vluint64_t sim_time = 0;

static void drive(Vbranch_unit* dut, bool zero, bool lt, uint32_t f3,
                  bool branch, bool jump) {
    dut->zero      = zero;
    dut->less_than = lt;
    dut->funct3    = f3;
    dut->Branch    = branch;
    dut->Jump      = jump;
    dut->eval();
}

static void check(Vbranch_unit* dut, bool expected, const char* name) {
    if (dut->redirect_taken == expected) {
        pass_count++;
    } else {
        fail_count++;
        printf("FAIL [%s]: redirect_taken=%u expected=%u\n",
               name, dut->redirect_taken, expected ? 1 : 0);
    }
}

struct Cond {
    const char* name;
    uint32_t funct3;
    bool taken_when[4];   // indexed by zero*2 + less_than
};

static const Cond kConds[] = {
    //                     z0lt0  z0lt1  z1lt0  z1lt1
    {"beq",  0b000, {false, false, true,  true }},
    {"bne",  0b001, {true,  true,  false, false}},
    {"blt",  0b100, {false, true,  false, true }},
    {"bge",  0b101, {true,  false, true,  false}},
    {"bltu", 0b110, {false, true,  false, true }},
    {"bgeu", 0b111, {true,  false, true,  false}},
};

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Verilated::traceEverOn(true);

    const char* vcd_path = (argc > 1) ? argv[1] : "waves/branch_unit.vcd";

    Vbranch_unit* dut = new Vbranch_unit;
    VerilatedVcdC* tfp = new VerilatedVcdC;
    dut->trace(tfp, 99);
    tfp->open(vcd_path);

    char label[80];

    for (const Cond& c : kConds) {
        for (int z = 0; z < 2; z++) {
            for (int lt = 0; lt < 2; lt++) {
                bool exp = c.taken_when[z * 2 + lt];

                drive(dut, z, lt, c.funct3, true, false);
                tfp->dump(sim_time++);
                snprintf(label, sizeof(label), "%s zero=%d less_than=%d", c.name, z, lt);
                check(dut, exp, label);

                // Branch=0 masks the condition entirely
                drive(dut, z, lt, c.funct3, false, false);
                tfp->dump(sim_time++);
                snprintf(label, sizeof(label), "%s with Branch=0, zero=%d less_than=%d", c.name, z, lt);
                check(dut, false, label);

                // Jump wins regardless of the flags
                drive(dut, z, lt, c.funct3, false, true);
                tfp->dump(sim_time++);
                snprintf(label, sizeof(label), "%s slot as a jump, zero=%d less_than=%d", c.name, z, lt);
                check(dut, true, label);
            }
        }
    }

    for (int z = 0; z < 2; z++)
    for (int lt = 0; lt < 2; lt++)
    for (uint32_t f3 = 0; f3 < 8; f3++)
    for (int br = 0; br < 2; br++)
    for (int jp = 0; jp < 2; jp++) {
        bool raw = (f3 & 0b100) ? lt : z;
        bool exp = jp || (br && (raw != ((f3 & 1) != 0)));
        drive(dut, z, lt, f3, br, jp);
        tfp->dump(sim_time++);
        snprintf(label, sizeof(label), "sweep f3=%u z=%d lt=%d br=%d jp=%d", f3, z, lt, br, jp);
        check(dut, exp, label);
    }

    tfp->close();
    delete tfp;
    delete dut;

    printf("\n=== tb_branch_unit results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
