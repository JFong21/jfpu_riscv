// shared helpers for the pipe register tbs. verilator flattens a packed struct port into
// a wide word array, and the registers don't care what the fields mean, so the tests just
// shove opaque payloads through
// only tb_pipe_if_id looks inside, to check the injected nop lands in instr

#pragma once

#include <cstdint>
#include <random>

template <int BITS>
struct Payload {
    static const int kWords = (BITS + 31) / 32;
    uint32_t w[kWords] = {};

    static uint32_t top_mask() {
        int rem = BITS % 32;
        return rem ? ((1u << rem) - 1) : 0xFFFFFFFFu;
    }

    void randomize(std::mt19937& rng) {
        std::uniform_int_distribution<uint32_t> dist;
        for (int i = 0; i < kWords; i++) w[i] = dist(rng);
        w[kWords - 1] &= top_mask();
    }

    // bit 0 is the last declared member
    void place(int lsb, int width, uint32_t value) {
        for (int b = 0; b < width; b++) {
            int bit = lsb + b;
            uint32_t v = (value >> b) & 1u;
            w[bit / 32] = (w[bit / 32] & ~(1u << (bit % 32))) | (v << (bit % 32));
        }
    }

    bool is_zero() const {
        for (int i = 0; i < kWords; i++) if (w[i]) return false;
        return true;
    }

    template <typename W> void store(W& dst) const {
        for (int i = 0; i < kWords; i++) dst[i] = w[i];
    }

    template <typename W> bool matches(const W& src) const {
        for (int i = 0; i < kWords; i++) if (src[i] != w[i]) return false;
        return true;
    }
};
