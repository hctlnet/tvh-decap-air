// DAB from the air: the fast information channel of a transmission frame,
// from its soft bits to the FIBs (EN 300 401 clauses 5.2 and 11.2).
//
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "air_tables.hpp"

#include <cstdint>
#include <vector>

namespace tvhair {
namespace air {

constexpr int kFibBytes = 32;
constexpr int kFibsPerBlock = 3;
constexpr int kFicBlockBytes = kFibBytes * kFibsPerBlock;   // 96, the FIC of one ETI frame in mode I

class FicDecoder {
public:
    struct Stats {
        uint64_t fibs = 0;
        uint64_t fib_errors = 0;     // CRC wrong
        uint64_t bits = 0;           // code bits received (not punctured)
        uint64_t bit_errors = 0;     // of them the decoder corrected (estimate of the BER)
    };

    FicDecoder();
    // block 0..3 of a frame's FIC soft bits (kFicBlockBits each) into its 3
    // FIBs; crc_ok[i] for FIB i
    void decodeBlock(const int8_t* soft, uint8_t fibs[kFicBlockBytes], bool crc_ok[kFibsPerBlock]);

    const Stats& stats() const { return stats_; }

private:
    std::vector<int8_t> mother_;
    std::vector<uint8_t> bits_, recoded_;
    Stats stats_;
};

}  // namespace air
}  // namespace tvhair
