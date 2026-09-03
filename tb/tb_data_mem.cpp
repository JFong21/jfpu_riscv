// tb_data_mem.cpp - Verilator testbench for rtl/data_mem.sv
//
// data_mem wraps base_mem, so same read-latency deal - pass SYNCHRONOUS
// as argv[2] ("0"/"1"), see tb_base_mem.cpp for why. kDepthWords must
// match data_mem's DEPTH (1024 by default).
//
// Heads up: MemRead is never actually used in data_mem.sv - read_data
// comes from the funct3 decode regardless. Tested as written, with one
// vector below that makes the quirk visible instead of just matching it.

#include <cstdio>
#include <cstdlib>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vdata_mem.h"
#include "data_mem_model.hpp"

static const uint32_t kDepthWords = 1024;

static int pass_count = 0;
static int fail_count = 0;
static vluint64_t sim_time = 0;

static void tick(Vdata_mem* dut, VerilatedVcdC* tfp) {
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

// Sets addr/funct3 for a load and samples read_data - one eval for
// async, one extra clock edge for sync (mirrors base_mem's read_addr).
static uint32_t read_word(Vdata_mem* dut, VerilatedVcdC* tfp, bool sync,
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

// Drives one store cycle through a clock edge. No built-in expectations
// - caller reads back via read_word() and checks itself.
static void apply_write(Vdata_mem* dut, VerilatedVcdC* tfp,
                         uint32_t addr, uint32_t data, uint32_t funct3) {
    dut->MemWrite   = 1;
    dut->MemRead    = 0;
    dut->addr       = addr;
    dut->write_data = data;
    dut->funct3     = funct3;
    tick(dut, tfp);
    dut->MemWrite = 0;
}

// Full-word sweep across every word-aligned address, via LW.
static void check_all(Vdata_mem* dut, VerilatedVcdC* tfp, bool sync,
                       const RefModel& model, int iter) {
    for (uint32_t w = 0; w < kDepthWords; w++) {
        uint32_t addr = w * 4;
        char label[48];
        snprintf(label, sizeof(label), "rand[%d] sweep word %u", iter, w);
        check(read_word(dut, tfp, sync, addr, f3::LW), model.read(addr, f3::LW), label);
    }
}

static void run_random(Vdata_mem* dut, VerilatedVcdC* tfp, bool sync,
                        RefModel& model, std::mt19937& rng, int iterations, int sweep_every) {
    for (int i = 0; i < iterations; i++) {
        Txn t = gen_txn(rng, model.depth_bytes());

        if (t.is_write) {
            apply_write(dut, tfp, t.addr, t.write_data, t.funct3);
            model.write(t.addr, t.write_data, t.funct3);
        }

        char label[48];
        snprintf(label, sizeof(label), "rand[%d] addr %u f3=%u", i, t.addr, t.funct3);
        // SB/SH/SW share numeric codes with LB/LH/LW of the same width, so
        // t.funct3 reads back at the right width no matter which op it was.
        check(read_word(dut, tfp, sync, t.addr, t.funct3), model.read(t.addr, t.funct3), label);

        if (i % sweep_every == 0) check_all(dut, tfp, sync, model, i);
    }
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Verilated::traceEverOn(true);

    const char* vcd_path = (argc > 1) ? argv[1] : "waves/data_mem.vcd";
    const bool sync = (argc > 2) && (std::strtol(argv[2], nullptr, 10) != 0);

    Vdata_mem* dut = new Vdata_mem;
    VerilatedVcdC* tfp = new VerilatedVcdC;
    dut->trace(tfp, 99);
    tfp->open(vcd_path);

    dut->MemRead = 0; dut->MemWrite = 0; dut->addr = 0; dut->write_data = 0; dut->funct3 = 0;
    tick(dut, tfp);

    // Directed vectors

    apply_write(dut, tfp, /*addr=*/40, /*data=*/0xCAFEBABE, f3::SW);
    check(read_word(dut, tfp, sync, 40, f3::LW), 0xCAFEBABE, "SW then LW at addr 40");

    // Byte writes at all 4 offsets of one word - confirms the RMW merge
    // only touches the intended byte, others in the word are preserved.
    apply_write(dut, tfp, /*addr=*/44, 0x000000AA, f3::SB);
    apply_write(dut, tfp, /*addr=*/45, 0x000000BB, f3::SB);
    apply_write(dut, tfp, /*addr=*/46, 0x000000CC, f3::SB);
    apply_write(dut, tfp, /*addr=*/47, 0x000000DD, f3::SB);
    check(read_word(dut, tfp, sync, 44, f3::LW), 0xDDCCBBAA, "4 independent byte writes assemble into one word");

    // Halfword writes at offset 0 and offset 2 of one word.
    apply_write(dut, tfp, /*addr=*/48, 0x00001234, f3::SH);
    apply_write(dut, tfp, /*addr=*/50, 0x00005678, f3::SH);
    check(read_word(dut, tfp, sync, 48, f3::LW), 0x56781234, "SH at offset 0 and offset 2 assemble into one word");

    // Sign extension: byte with high bit set.
    apply_write(dut, tfp, /*addr=*/52, 0x000000FF, f3::SB);
    check(read_word(dut, tfp, sync, 52, f3::LB), 0xFFFFFFFF, "LB sign-extends 0xFF to 0xFFFFFFFF");
    check(read_word(dut, tfp, sync, 52, f3::LBU), 0x000000FF, "LBU zero-extends 0xFF to 0x000000FF");

    // Sign extension: halfword with high bit set.
    apply_write(dut, tfp, /*addr=*/56, 0x00008000, f3::SH);
    check(read_word(dut, tfp, sync, 56, f3::LH), 0xFFFF8000, "LH sign-extends 0x8000 to 0xFFFF8000");
    check(read_word(dut, tfp, sync, 56, f3::LHU), 0x00008000, "LHU zero-extends 0x8000 to 0x00008000");

    // funct3=110 is unrecognized - read must default to 0, write must no-op.
    check(read_word(dut, tfp, sync, 40, 0b110), 0, "unrecognized funct3 on read -> read_data = 0");
    apply_write(dut, tfp, /*addr=*/40, 0xFFFFFFFF, 0b111);
    check(read_word(dut, tfp, sync, 40, f3::LW), 0xCAFEBABE, "unrecognized funct3 on write -> memory unchanged");

    // Confirms the MemRead quirk from the header note directly.
    dut->MemRead = 0;
    dut->MemWrite = 0;
    dut->addr = 40;
    dut->funct3 = f3::LW;
    dut->eval();
    tfp->dump(sim_time++);
    check(dut->read_data, 0xCAFEBABE, "MemRead=0 does not suppress read_data (MemRead is unused in the RTL)");

    // Random self-check. No reset here, so seed the model to match what
    // the directed vectors above already left behind.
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

    printf("\n=== tb_data_mem results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
