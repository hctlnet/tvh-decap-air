// DAB from the air: the convolutional code and its puncturing.
//
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "air_tables.hpp"

#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace tvhair {
namespace air {

// Soft bits: positive = 0, negative = 1, 0 = not known (punctured);
// -127..127.
//
// Depuncturing: the received bits of a code word into the mother code of
// rate 1/4. `groups` are (number of groups of 32 mother bits, PI) in their
// order; the 24 mother bits of the tail follow under PI_X (1100 1100 ...).
// mother gets 4 * (info bits + 6) values. Returns the received bits used.
size_t depuncture(const int8_t* rx, const std::vector<std::pair<int, int>>& groups, int8_t* mother);

// Soft-decision Viterbi decoder of the mother code (constraint length 7,
// generators 133 171 145 133 octal; clause 11.1.1), the register 0 at the
// start and, after the 6 tail bits, at the end. mother holds 4 * (nbits + 6)
// soft values; out gets nbits bits, one per byte. Returns the metric of the
// path (higher = closer).
//
// Where the processor has SSE2 the 64 states are kept in 16 bits each and
// taken eight at a time; viterbiDecodePlain() is the decoder without that,
// with the same result (the tests compare the two).
int viterbiDecode(const int8_t* mother, int nbits, uint8_t* out);
int viterbiDecodePlain(const int8_t* mother, int nbits, uint8_t* out);

// The mother code of bits (one per byte), with the tail: 4 * (nbits + 6)
// bits of 0 / 1 (to count the errors the decoder corrected)
void convEncode(const uint8_t* bits, int nbits, uint8_t* mother);

// The code bits the decoder took as wrong, for an estimate of the bit error
// rate: the nbits it gave coded again (into recoded, 4 * (nbits + 6)),
// against the signs of the soft values of mother that were received (the
// punctured ones, 0, do not count). Adds those to received, the wrong ones
// to wrong.
void countCorrected(const int8_t* mother, const uint8_t* bits, int nbits, uint8_t* recoded, uint64_t& received,
                    uint64_t& wrong);

}  // namespace air
}  // namespace tvhair
