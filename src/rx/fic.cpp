// DAB from the air: the fast information channel.
//
// SPDX-License-Identifier: GPL-3.0-or-later
#include "fic.hpp"

#include "coding.hpp"
#include "../util/crc_utils.hpp"

#include <cstring>

namespace tvhair {
namespace air {

namespace {
// clause 11.2, mode I: of the 3096 mother bits of a FIC block the first
// 21 x 128 under PI_16, the next 3 x 128 under PI_15, the tail under PI_X
const std::vector<std::pair<int, int>> kFicGroups = {{21 * 4, 16}, {3 * 4, 15}};
}  // namespace

FicDecoder::FicDecoder()
    : mother_(4 * (kFicBlockInfoBits + 6)), bits_(kFicBlockInfoBits), recoded_(4 * (kFicBlockInfoBits + 6)) {}

void FicDecoder::decodeBlock(const int8_t* soft, uint8_t fibs[kFicBlockBytes], bool crc_ok[kFibsPerBlock]) {
    depuncture(soft, kFicGroups, mother_.data());
    viterbiDecode(mother_.data(), kFicBlockInfoBits, bits_.data());

    countCorrected(mother_.data(), bits_.data(), kFicBlockInfoBits, recoded_.data(), stats_.bits, stats_.bit_errors);

    energyDispersal(bits_.data(), bits_.size());
    std::memset(fibs, 0, kFicBlockBytes);
    for (int i = 0; i < kFicBlockInfoBits; i++)
        if (bits_[static_cast<size_t>(i)]) fibs[i / 8] |= static_cast<uint8_t>(0x80 >> (i % 8));
    for (int f = 0; f < kFibsPerBlock; f++) {
        const uint8_t* fib = fibs + f * kFibBytes;
        crc_ok[f] = crc16_ccitt_xor(fib, 30) == static_cast<uint16_t>(fib[30] << 8 | fib[31]);
        stats_.fibs++;
        if (!crc_ok[f]) stats_.fib_errors++;
    }
}

}  // namespace air
}  // namespace tvhair
