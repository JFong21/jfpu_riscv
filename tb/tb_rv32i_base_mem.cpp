// SYNCHRONOUS gets baked in at Verilate time (Makefile PARAMS), so pass the same mode
// again as argv[2] ("0"/"1", default "0") or the checker waits the wrong number of edges

#include <cstdio>
#include <cstdlib>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vrv32i_base_mem.h"
#include "base_mem_model.hpp"

static const uint32_t kDepth = 1024;

static int pass_count = 0;
static int fail_count = 0;
static vluint64_t sim_time = 0;

static void tick(Vrv32i_base_mem* dut, VerilatedVcdC* tfp) {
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

// async needs one eval, sync needs a clock edge on top
static uint32_t read_addr(Vrv32i_base_mem* dut, VerilatedVcdC* tfp, bool sync, uint32_t addr) {
    dut->byte_we = 0;
    dut->word_addr = addr;
    if (sync) {
        tick(dut, tfp);
    } else {
        dut->eval();
        tfp->dump(sim_time++);
    }
    return dut->read_data;
}

// no expectations built in, the caller reads back with read_addr() and checks itself
static void apply_test_vector(Vrv32i_base_mem* dut, VerilatedVcdC* tfp,
                               uint32_t addr, uint32_t data, uint32_t byte_we) {
    dut->byte_we = byte_we;
    dut->word_addr = addr;
    dut->write_data = data;
    tick(dut, tfp);
    dut->byte_we = 0;
}

// full sweep. go sparing with it in sync mode, every address costs a clock edge
static void check_all(Vrv32i_base_mem* dut, VerilatedVcdC* tfp, bool sync,
                       const RefModel& model, int iter) {
    for (uint32_t addr = 0; addr < model.depth(); addr++) {
        char label[48];
        snprintf(label, sizeof(label), "rand[%d] sweep addr %u", iter, addr);
        check(read_addr(dut, tfp, sync, addr), model.read(addr), label);
    }
}

static void run_random(Vrv32i_base_mem* dut, VerilatedVcdC* tfp, bool sync,
                        RefModel& model, std::mt19937& rng, int iterations, int sweep_every) {
    for (int i = 0; i < iterations; i++) {
        Txn t = gen_txn(rng, model.depth());
        apply_test_vector(dut, tfp, t.word_addr, t.write_data, t.byte_we);
        if (t.byte_we) model.write(t.word_addr, t.write_data, t.byte_we);

        char label[48];
        snprintf(label, sizeof(label), "rand[%d] touched addr %u", i, t.word_addr);
        check(read_addr(dut, tfp, sync, t.word_addr), model.read(t.word_addr), label);

        if (i % sweep_every == 0) check_all(dut, tfp, sync, model, i);
    }
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Verilated::traceEverOn(true);

    const char* vcd_path = (argc > 1) ? argv[1] : "waves/rv32i_base_mem.vcd";
    const bool sync = (argc > 2) && (std::strtol(argv[2], nullptr, 10) != 0);

    Vrv32i_base_mem* dut = new Vrv32i_base_mem;
    VerilatedVcdC* tfp = new VerilatedVcdC;
    dut->trace(tfp, 99);
    tfp->open(vcd_path);

    dut->byte_we = 0; dut->word_addr = 0; dut->write_data = 0;
    tick(dut, tfp);

    // Directed vectors

    apply_test_vector(dut, tfp, /*addr=*/5, /*data=*/0xDEADBEEF, /*byte_we=*/0b1111);
    check(read_addr(dut, tfp, sync, 5), 0xDEADBEEF, "full-word write then read back");

    apply_test_vector(dut, tfp, /*addr=*/6, /*data=*/0x11111111, /*byte_we=*/0b1111);
    check(read_addr(dut, tfp, sync, 5), 0xDEADBEEF, "addr 5 unaffected by write to addr 6");
    check(read_addr(dut, tfp, sync, 6), 0x11111111, "addr 6 holds its own write");

    apply_test_vector(dut, tfp, /*addr=*/5, /*data=*/0x22222222, /*byte_we=*/0b1111);
    check(read_addr(dut, tfp, sync, 5), 0x22222222, "second full write to addr 5 overwrites the first");

    apply_test_vector(dut, tfp, /*addr=*/5, /*data=*/0xFFFFFFFF, /*byte_we=*/0b0000);
    check(read_addr(dut, tfp, sync, 5), 0x22222222, "byte_we=0000 write is ignored, addr 5 unchanged");

    check(read_addr(dut, tfp, sync, 900), 0, "never-written addr reads zero");

    // one lane per cycle, back to back - what broke the old RMW rv32i_data_mem under SYNCHRONOUS=1
    apply_test_vector(dut, tfp, /*addr=*/20, 0x000000AA, 0b0001);
    apply_test_vector(dut, tfp, /*addr=*/20, 0x0000BB00, 0b0010);
    apply_test_vector(dut, tfp, /*addr=*/20, 0x00CC0000, 0b0100);
    apply_test_vector(dut, tfp, /*addr=*/20, 0xDD000000, 0b1000);
    check(read_addr(dut, tfp, sync, 20), 0xDDCCBBAA, "back-to-back single-lane writes all land, sync or async");

    apply_test_vector(dut, tfp, /*addr=*/21, 0x0000CAFE, 0b0011);
    apply_test_vector(dut, tfp, /*addr=*/21, 0xBEEF0000, 0b1100);
    check(read_addr(dut, tfp, sync, 21), 0xBEEFCAFE, "back-to-back halfword-lane writes land correctly");

    if (sync) {
        // no read-during-write bypass, a same-cycle read gets the OLD value
        apply_test_vector(dut, tfp, /*addr=*/6, /*data=*/0x11111111, /*byte_we=*/0b1111); // baseline
        dut->byte_we = 0b1111; dut->word_addr = 6; dut->write_data = 0x99999999;
        tick(dut, tfp);
        check(dut->read_data, 0x11111111, "sync mode: same-cycle write+read returns old value");
        dut->byte_we = 0;
        check(read_addr(dut, tfp, sync, 6), 0x99999999, "sync mode: write visible one cycle later");
    }

    // random self-check. no reset on rv32i_base_mem, so seed the model with whatever
    // the directed vectors left lying around
    RefModel model(kDepth);
    model.write(5, 0x22222222, 0b1111);
    model.write(6, sync ? 0x99999999u : 0x11111111u, 0b1111);
    model.write(20, 0xDDCCBBAA, 0b1111);
    model.write(21, 0xBEEFCAFE, 0b1111);
    std::mt19937 rng(argc > 3 ? std::strtoul(argv[3], nullptr, 10) : 1);
    run_random(dut, tfp, sync, model, rng, 200, /*sweep_every=*/20);

    tfp->close();
    delete tfp;
    delete dut;

    printf("\n=== tb_rv32i_base_mem results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}
