// base_mem_model.hpp - software reference model for rtl/base_mem.sv
//
// Stored byte-wise so partial writes (byte_we != 4'b1111) are correct by
// construction, no merge logic to get wrong. Doesn't model SYNCHRONOUS -
// the testbench handles that latency difference itself (tick count).

#pragma once

#include <cstdint>
#include <random>
#include <vector>

class RefModel {
public:
    explicit RefModel(uint32_t depth) : bytes_(depth * 4, 0) {}

    void write(uint32_t addr, uint32_t data, uint32_t byte_we) {
        for (int i = 0; i < 4; i++) {
            if (byte_we & (1u << i))
                bytes_[addr * 4 + i] = (data >> (8 * i)) & 0xFF;
        }
    }

    uint32_t read(uint32_t addr) const {
        uint32_t base = addr * 4;
        return bytes_[base] | (bytes_[base + 1] << 8) |
               (bytes_[base + 2] << 16) | (bytes_[base + 3] << 24);
    }

    uint32_t depth() const { return static_cast<uint32_t>(bytes_.size() / 4); }

private:
    std::vector<uint8_t> bytes_;
};

struct Txn {
    uint32_t word_addr;
    uint32_t write_data;
    uint32_t byte_we; // 4-bit mask, 0 = no lanes enabled (read-only cycle)
};

inline Txn gen_txn(std::mt19937& rng, uint32_t depth) {
    std::uniform_int_distribution<uint32_t> addr_dist(0, depth - 1);
    std::uniform_int_distribution<uint32_t> data_dist;
    std::uniform_int_distribution<uint32_t> mask_dist(0, 15); // any lane combo, including none
    return Txn{addr_dist(rng), data_dist(rng), mask_dist(rng)};
}
