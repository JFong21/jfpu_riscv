#pragma once

#include <cstdint>
#include <random>

struct RefModel {
    uint32_t regs[32] = {};

    void write(uint32_t addr, uint32_t data) {
        if (addr != 0) regs[addr] = data;
    }

    uint32_t read(uint32_t addr) const {
        return addr == 0 ? 0 : regs[addr];
    }

    void reset() {
        for (auto& r : regs) r = 0;
    }
};

struct Txn {
    uint32_t rd, wdata, rs1, rs2;
    bool we;
};

inline Txn gen_txn(std::mt19937& rng) {
    std::uniform_int_distribution<uint32_t> addr(0, 31);
    std::uniform_int_distribution<uint32_t> data(0, 0xFFFFFFFFu);
    std::uniform_int_distribution<int> bit(0, 1);
    return { addr(rng), data(rng), addr(rng), addr(rng), bit(rng) == 1 };
}
