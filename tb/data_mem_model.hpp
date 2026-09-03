// data_mem_model.hpp - software reference model for rtl/data_mem.sv
//
// Byte-addressable (unlike base_mem_model's word array), and reimplements
// the strobing/sign-extension independently rather than mirroring
// data_mem.sv's approach - keeps it a real oracle, not a mirror.

#pragma once

#include <cstdint>
#include <random>
#include <vector>

namespace f3 {
    constexpr uint32_t LB = 0b000, LH = 0b001, LW = 0b010, LBU = 0b100, LHU = 0b101;
    constexpr uint32_t SB = 0b000, SH = 0b001, SW = 0b010;
}

class RefModel {
public:
    explicit RefModel(uint32_t depth_words) : mem_(depth_words * 4, 0) {}

    void write(uint32_t addr, uint32_t data, uint32_t funct3) {
        switch (funct3) {
            case f3::SB:
                mem_[addr] = data & 0xFF;
                break;
            case f3::SH: {
                uint32_t base = addr & ~0x1u;
                mem_[base]     = data & 0xFF;
                mem_[base + 1] = (data >> 8) & 0xFF;
                break;
            }
            case f3::SW: {
                uint32_t base = addr & ~0x3u;
                for (int i = 0; i < 4; i++) mem_[base + i] = (data >> (8 * i)) & 0xFF;
                break;
            }
            default: break; // matches data_mem.sv's no-op default: strobed_write_data unchanged
        }
    }

    uint32_t read(uint32_t addr, uint32_t funct3) const {
        switch (funct3) {
            case f3::LB:  return sext(mem_[addr], 8);
            case f3::LBU: return mem_[addr];
            case f3::LH:  return sext(half(addr & ~0x1u), 16);
            case f3::LHU: return half(addr & ~0x1u);
            case f3::LW:  return word(addr & ~0x3u);
            default:      return 0; // matches data_mem.sv's default: read_data = 0
        }
    }

    uint32_t depth_bytes() const { return static_cast<uint32_t>(mem_.size()); }

private:
    uint32_t half(uint32_t base) const {
        return mem_[base] | (mem_[base + 1] << 8);
    }
    uint32_t word(uint32_t base) const {
        return mem_[base] | (mem_[base + 1] << 8) | (mem_[base + 2] << 16) | (mem_[base + 3] << 24);
    }
    static uint32_t sext(uint32_t v, int bits) {
        uint32_t m = 1u << (bits - 1);
        return (v ^ m) - m;
    }

    std::vector<uint8_t> mem_;
};

struct Txn {
    bool is_write;
    uint32_t addr;
    uint32_t write_data;
    uint32_t funct3;
};

inline Txn gen_txn(std::mt19937& rng, uint32_t depth_bytes) {
    static const uint32_t write_f3[] = {f3::SB, f3::SH, f3::SW};
    static const uint32_t read_f3[]  = {f3::LB, f3::LH, f3::LW, f3::LBU, f3::LHU};

    std::uniform_int_distribution<uint32_t> addr_dist(0, depth_bytes - 1);
    std::uniform_int_distribution<uint32_t> data_dist;
    std::bernoulli_distribution write_dist(0.6);

    Txn t;
    t.is_write = write_dist(rng);
    t.addr = addr_dist(rng);
    t.write_data = data_dist(rng);
    t.funct3 = t.is_write
        ? write_f3[std::uniform_int_distribution<int>(0, 2)(rng)]
        : read_f3[std::uniform_int_distribution<int>(0, 4)(rng)];
    return t;
}
