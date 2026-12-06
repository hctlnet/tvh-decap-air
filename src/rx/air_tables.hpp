// DAB from the air: the numbers and tables of transmission mode I
// (ETSI EN 300 401 clauses 11 to 14), with the receiver at 2.048 Msps.
//
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace tvhair {
namespace air {

using cf = std::complex<float>;

constexpr double kSampleRate = 2048000.0;
constexpr int kTu = 2048;                 // useful part of a symbol (= FFT size), samples
constexpr int kGuard = 504;               // guard interval
constexpr int kTs = kTu + kGuard;         // symbol
constexpr int kTnull = 2656;              // null symbol
constexpr int kSymbols = 76;              // after the null symbol: phase reference, 3 FIC, 72 MSC
constexpr int kFrame = kTnull + kSymbols * kTs;   // 196608 samples = 96 ms
constexpr int kCarriers = 1536;           // carriers k = -768..768 without 0, 1 kHz apart
constexpr int kBitsPerSymbol = 2 * kCarriers;
constexpr int kFicSymbols = 3;
constexpr int kMscSymbols = 72;
constexpr int kCifsPerFrame = 4;
constexpr int kFicBits = kFicSymbols * kBitsPerSymbol;     // 9216
constexpr int kFicBlockBits = 2304;       // one FIC block (3 FIBs) after puncturing
constexpr int kFicBlockInfoBits = 768;    // its 3 FIBs
constexpr int kCifCus = 864;
constexpr int kCuBits = 64;
constexpr int kCifBits = kCifCus * kCuBits;               // 55296
constexpr int kMscBits = kMscSymbols * kBitsPerSymbol;     // 221184 = 4 CIFs

// The frequency interleaving: the carrier k that carries the QPSK symbol
// n (0..1535) of an OFDM symbol (clause 14.6.1)
const std::vector<int>& frequencyInterleaver();

// The phase reference symbol in the frequency domain, by FFT bin
// (bin = k mod kTu; the bins of no carrier are 0) (clause 14.3.2)
const std::vector<cf>& phaseReference();

// Puncturing vector PI_1..PI_24 (clause 11.1.2): 32 bits, the first one in
// the most significant bit, 1 = the bit of the mother code is sent
uint32_t puncturingVector(int pi);

// The energy dispersal PRBS (x^9 + x^5 + 1, all ones at the start) XORed
// onto bits, one bit per byte (clause 10)
void energyDispersal(uint8_t* bits, size_t n);

// Equal error protection (clause 11.3.2): option 0 = profiles A, 1 = B;
// level 1..4. From the size of the subchannel in CUs: the number of blocks
// of 128 mother bits under each puncturing vector, the vectors, and the
// bit rate in kbit/s. false: no such profile.
struct EepGeometry {
    int l1, l2, pi1, pi2, bitrate;
};
bool eepGeometry(int option, int level, int size_cu, EepGeometry& g);

// Unequal error protection (clause 11.3.1, table 8): by the table index of
// the short form (0..63). The blocks of 128 mother bits under PI_1..PI_4
// (l = 0: none), the size in CUs and the bit rate; the code word is
// padded to the size. false: no such index.
struct UepGeometry {
    int size, level, bitrate;
    int l[4], pi[4];
};
bool uepGeometry(int index, UepGeometry& g);

}  // namespace air
}  // namespace tvhair
