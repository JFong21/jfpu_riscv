// wraps rv32i_base_mem, so same read-latency deal - SYNCHRONOUS goes in as argv[2] ("0"/"1"),
// tb_base_mem.cpp says why. kDepthWords has to match rv32i_data_mem's DEPTH, 1024
//
// heads up: MemRead is dead in rv32i_data_mem.sv, read_data falls out of the funct3 decode either way.
// tested as written, with a vector below that makes the quirk visible instead of quietly matching it

#include <cstdio>
#include <cstdlib>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vrv32i_data_mem.h"
#include "data_mem_model.hpp"

static const uint32_t kDepthWords = 1024;

static int pass_count = 0;
static int fail_count = 0;
static vluint64_t sim_time = 0;

static void tick(Vrv32i_data_mem* dut, VerilatedVcdC* tfp) {
    dut->clk = 0; dut->eval(); tfp->dump(sim_time++);
    dut->clk = 1; dut->eval(); tfp->dump(sim_time++);
}

static void check(uint32_t got, uint32_t expected, const char* name) {
    if (got == expected) {
        pass_count++;
    } else {
        fail_count++;
        printf("FAIL [%s]: got=0x%08x expected=0x%08x\n", name, got, expected);
    }
}

// one eval for async, one extra clock edge for sync. same shape as rv32i_base_mem's read_addr
static uint32_t read_word(Vrv32i_data_mem* dut, VerilatedVcdC* tfp, bool sync,
                           uint32_t addr, uint32_t funct3) {
    dut->MemWrite = 0;
    dut->MemRead  = 1;
    dut->addr     = addr;
    dut->funct3   = funct3;
    if (sync) {
        tick(dut, tfp);
    } else {
        dut->eval();
        tfp->dump(sim_time++);
    }
    return dut->read_data;
}

// no expectations in here, the caller reads back with read_word()
static void apply_write(Vrv32i_data_mem* dut, VerilatedVcdC* tfp,
                         uint32_t addr, uint32_t data, uint32_t funct3) {
    dut->MemWrite   = 1;
    dut->MemRead    = 0;
    dut->addr       = addr;
    dut->write_data = data;
    dut->funct3     = funct3;
    tick(dut, tfp);
    dut->MemWrite = 0;
}

// LW sweep over every word-aligned address
static void check_all(Vrv32i_data_mem* dut, VerilatedVcdC* tfp, bool sync,
                       const RefModel& model, int iter) {
    for (uint32_t w = 0; w < kDepthWords; w++) {
        uint32_t addr = w * 4;
        char label[48];
        snprintf(label, sizeof(label), "rand[%d] sweep word %u", iter, w);
        check(read_word(dut, tfp, sync, addr, f3::LW), model.read(addr, f3::LW), label);
    }
}

static void run_random(Vrv32i_data_mem* dut, VerilatedVcdC* tfp, bool sync,
                        RefModel& model, std::mt19937& rng, int iterations, int sweep_every) {
    for (int i = 0; i < iterations; i++) {
        Txn t = gen_txn(rng, model.depth_bytes());

        if (t.is_write) {
            apply_write(dut, tfp, t.addr, t.write_data, t.funct3);
            model.write(t.addr, t.write_data, t.funct3);
        }

        char label[48];
        snprintf(label, sizeof(label), "rand[%d] addr %u f3=%u", i, t.addr, t.funct3);
        // SB/SH/SW share codes with LB/LH/LW of the same width, so t.funct3 reads back right either way
        check(read_word(dut, tfp, sync, t.addr, t.funct3), model.read(t.addr, t.funct3), label);

        if (i % sweep_every == 0) check_all(dut, tfp, sync, model, i);
    }
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Verilated::traceEverOn(true);

    const char* vcd_path = (argc > 1) ? argv[1] : "waves/rv32i_data_mem.vcd";
    const bool sync = (argc > 2) && (std::strtol(argv[2], nullptr, 10) != 0);

    Vrv32i_data_mem* dut = new Vrv32i_data_mem;
    VerilatedVcdC* tfp = new VerilatedVcdC;
    dut->trace(tfp, 99);
    tfp->open(vcd_path);

    dut->MemRead = 0; dut->MemWrite = 0; dut->addr = 0; dut->write_data = 0; dut->funct3 = 0;
    tick(dut, tfp);

    // Directed vectors

    apply_write(dut, tfp, /*addr=*/40, /*data=*/0xCAFEBABE, f3::SW);
    check(read_word(dut, tfp, sync, 40, f3::LW), 0xCAFEBABE, "SW then LW at addr 40");

    // all four byte offsets of one word - the other lanes have to survive each one
    apply_write(dut, tfp, /*addr=*/44, 0x000000AA, f3::SB);
    apply_write(dut, tfp, /*addr=*/45, 0x000000BB, f3::SB);
    apply_write(dut, tfp, /*addr=*/46, 0x000000CC, f3::SB);
    apply_write(dut, tfp, /*addr=*/47, 0x000000DD, f3::SB);
    check(read_word(dut, tfp, sync, 44, f3::LW), 0xDDCCBBAA, "4 independent byte writes assemble into one word");

    // halfwords, offset 0 and offset 2
    apply_write(dut, tfp, /*addr=*/48, 0x00001234, f3::SH);
    apply_write(dut, tfp, /*addr=*/50, 0x00005678, f3::SH);
    check(read_word(dut, tfp, sync, 48, f3::LW), 0x56781234, "SH at offset 0 and offset 2 assemble into one word");

    // high bit set
    apply_write(dut, tfp, /*addr=*/52, 0x000000FF, f3::SB);
    check(read_word(dut, tfp, sync, 52, f3::LB), 0xFFFFFFFF, "LB sign-extends 0xFF to 0xFFFFFFFF");
    check(read_word(dut, tfp, sync, 52, f3::LBU), 0x000000FF, "LBU zero-extends 0xFF to 0x000000FF");

    // same again for a halfword
    apply_write(dut, tfp, /*addr=*/56, 0x00008000, f3::SH);
    check(read_word(dut, tfp, sync, 56, f3::LH), 0xFFFF8000, "LH sign-extends 0x8000 to 0xFFFF8000");
    check(read_word(dut, tfp, sync, 56, f3::LHU), 0x00008000, "LHU zero-extends 0x8000 to 0x00008000");

    // funct3=110 is nothing - read gives 0, write does nothing
    check(read_word(dut, tfp, sync, 40, 0b110), 0, "unrecognized funct3 on read -> read_data = 0");
    apply_write(dut, tfp, /*addr=*/40, 0xFFFFFFFF, 0b111);
    check(read_word(dut, tfp, sync, 40, f3::LW), 0xCAFEBABE, "unrecognized funct3 on write -> memory unchanged");

    // the MemRead quirk from up top, straight
    dut->MemRead = 0;
    dut->MemWrite = 0;
    dut->addr = 40;
    dut->funct3 = f3::LW;
    dut->eval();
    tfp->dump(sim_time++);
    check(dut->read_data, 0xCAFEBABE, "MemRead=0 does not suppress read_data (MemRead is unused in the RTL)");

    // random self-check. no reset, so seed the model with what the directed vectors left
    RefModel model(kDepthWords);
    model.write(40, 0xCAFEBABE, f3::SW);
    model.write(44, 0xAA, f3::SB);
    model.write(45, 0xBB, f3::SB);
    model.write(46, 0xCC, f3::SB);
    model.write(47, 0xDD, f3::SB);
    model.write(48, 0x1234, f3::SH);
    model.write(50, 0x5678, f3::SH);
    model.write(52, 0xFF, f3::SB);
    model.write(56, 0x8000, f3::SH);

    std::mt19937 rng(argc > 3 ? std::strtoul(argv[3], nullptr, 10) : 1);
    run_random(dut, tfp, sync, model, rng, 300, /*sweep_every=*/30);

    tfp->close();
    delete tfp;
    delete dut;

    printf("\n=== tb_rv32i_data_mem results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
