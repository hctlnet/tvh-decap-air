// DAB from the air: the convolutional code and its puncturing.
//
// SPDX-License-Identifier: GPL-3.0-or-later
#include "coding.hpp"

#include <cmath>
#include <cstring>
#include <limits>

#if defined(__SSE2__)
#include <emmintrin.h>
#endif

namespace tvhair {
namespace air {

size_t depuncture(const int8_t* rx, const std::vector<std::pair<int, int>>& groups, int8_t* mother) {
    size_t r = 0, m = 0;
    for (const auto& g : groups) {
        // where in the 32 mother bits of a group the received ones go
        const uint32_t pv = puncturingVector(g.second);
        int at[32], kept = 0;
        for (int j = 0; j < 32; j++)
            if ((pv >> (31 - j)) & 1u) at[kept++] = j;
        for (int n = 0; n < g.first; n++) {
            std::memset(mother + m, 0, 32);
            for (int k = 0; k < kept; k++) mother[m + static_cast<size_t>(at[k])] = rx[r + static_cast<size_t>(k)];
            m += 32;
            r += static_cast<size_t>(kept);
        }
    }
    // the tail: PI_X = 1100 1100 1100 1100 1100 1100
    for (int j = 0; j < 24; j++) mother[m++] = (j & 3) < 2 ? rx[r++] : 0;
    return r;
}

namespace {

// The 4 code bits (x0 in bit 3) for register s (bit 5 = a(i-1) .. bit 0 =
// a(i-6)) and input a
struct CodeTable {
    uint8_t out[64][2];
    CodeTable() {
        for (int s = 0; s < 64; s++) {
            for (int a = 0; a < 2; a++) {
                auto b = [&](int i) { return (s >> (6 - i)) & 1; };   // a(i-1) .. a(i-6) for i = 1..6
                const int x0 = a ^ b(2) ^ b(3) ^ b(5) ^ b(6);
                const int x1 = a ^ b(1) ^ b(2) ^ b(3) ^ b(6);
                const int x2 = a ^ b(1) ^ b(4) ^ b(6);
                out[s][a] = static_cast<uint8_t>(x0 << 3 | x1 << 2 | x2 << 1 | x0);
            }
        }
    }
};
const CodeTable& codeTable() {
    static const CodeTable t;
    return t;
}

}  // namespace

namespace {
// the decisions of a code word: for each step the 64 states, a bit each
std::vector<uint64_t>& decisionBuffer(int steps) {
    static thread_local std::vector<uint64_t> d;
    if (d.size() < static_cast<size_t>(steps)) d.resize(static_cast<size_t>(steps));
    return d;
}

// back from the register 0 that the tail leaves
void traceBack(const std::vector<uint64_t>& decisions, int steps, int nbits, uint8_t* out) {
    int ns = 0;
    for (int t = steps - 1; t >= 0; t--) {
        const int b = static_cast<int>((decisions[static_cast<size_t>(t)] >> ns) & 1u);
        if (t < nbits) out[t] = static_cast<uint8_t>(ns >> 5);
        ns = ((ns & 31) << 1) | b;
    }
}
}  // namespace

#if defined(__SSE2__)

namespace {
// Butterfly j takes the registers 2j and 2j + 1 to j (a 0 came in) and
// j + 32 (a 1). All generators have the bit that comes in and the oldest
// bit of the register: the four code words of a butterfly are one and its
// complement, their branch metrics B and -B, with B the metric of the code
// word from register 2j with a 0. Its signs for the three different code
// bits (the fourth is the first again), for the butterflies eight at a time:
struct ButterflySigns {
    __m128i s0[4], s1[4], s2[4];
    ButterflySigns() {
        const CodeTable& ct = codeTable();
        for (int g = 0; g < 4; g++) {
            int16_t a[8], b[8], c[8];
            for (int i = 0; i < 8; i++) {
                const uint8_t w = ct.out[2 * (8 * g + i)][0];
                a[i] = (w & 8) ? -1 : 1;
                b[i] = (w & 4) ? -1 : 1;
                c[i] = (w & 2) ? -1 : 1;
            }
            s0[g] = _mm_loadu_si128(reinterpret_cast<const __m128i*>(a));
            s1[g] = _mm_loadu_si128(reinterpret_cast<const __m128i*>(b));
            s2[g] = _mm_loadu_si128(reinterpret_cast<const __m128i*>(c));
        }
    }
};
const ButterflySigns& butterflySigns() {
    static const ButterflySigns s;
    return s;
}
}  // namespace

int viterbiDecode(const int8_t* mother, int nbits, uint8_t* out) {
    const ButterflySigns& bs = butterflySigns();
    const int steps = nbits + 6;
    std::vector<uint64_t>& decisions = decisionBuffer(steps);

    // The metrics of the registers 8k .. 8k + 7 in m[k], 16 bits each. A
    // step changes one by 508 at most, and after the first six the best and
    // the worst are less than 6 * 1016 apart: with the best taken back to 0
    // every 16 steps nothing leaves the 16 bits. The registers other than 0
    // start so far below it that a path from them cannot win.
    __m128i m[8];
    m[0] = _mm_set_epi16(-8192, -8192, -8192, -8192, -8192, -8192, -8192, 0);
    for (int k = 1; k < 8; k++) m[k] = _mm_set1_epi16(-8192);
    long taken = 0;

    for (int t = 0; t < steps; t++) {
        const int8_t* s = mother + 4 * t;
        const __m128i m0 = _mm_set1_epi16(static_cast<int16_t>(s[0] + s[3]));
        const __m128i m1 = _mm_set1_epi16(s[1]);
        const __m128i m2 = _mm_set1_epi16(s[2]);
        __m128i lo[4], hi[4], dlo[4], dhi[4];
        for (int g = 0; g < 4; g++) {
            const __m128i a = m[2 * g], b = m[2 * g + 1];
            const __m128i even = _mm_packs_epi32(_mm_srai_epi32(_mm_slli_epi32(a, 16), 16),
                                                 _mm_srai_epi32(_mm_slli_epi32(b, 16), 16));
            const __m128i odd = _mm_packs_epi32(_mm_srai_epi32(a, 16), _mm_srai_epi32(b, 16));
            const __m128i bm = _mm_add_epi16(_mm_add_epi16(_mm_mullo_epi16(bs.s0[g], m0), _mm_mullo_epi16(bs.s1[g], m1)),
                                             _mm_mullo_epi16(bs.s2[g], m2));
            const __m128i p0 = _mm_adds_epi16(even, bm), p1 = _mm_subs_epi16(odd, bm);
            const __m128i q0 = _mm_subs_epi16(even, bm), q1 = _mm_adds_epi16(odd, bm);
            lo[g] = _mm_max_epi16(p0, p1);
            dlo[g] = _mm_cmpgt_epi16(p1, p0);
            hi[g] = _mm_max_epi16(q0, q1);
            dhi[g] = _mm_cmpgt_epi16(q1, q0);
        }
        for (int g = 0; g < 4; g++) {
            m[g] = lo[g];
            m[4 + g] = hi[g];
        }
        const uint32_t l = static_cast<uint32_t>(_mm_movemask_epi8(_mm_packs_epi16(dlo[0], dlo[1]))) |
                           static_cast<uint32_t>(_mm_movemask_epi8(_mm_packs_epi16(dlo[2], dlo[3]))) << 16;
        const uint32_t h = static_cast<uint32_t>(_mm_movemask_epi8(_mm_packs_epi16(dhi[0], dhi[1]))) |
                           static_cast<uint32_t>(_mm_movemask_epi8(_mm_packs_epi16(dhi[2], dhi[3]))) << 16;
        decisions[static_cast<size_t>(t)] = static_cast<uint64_t>(h) << 32 | l;

        if ((t & 15) == 15) {
            __m128i mx = _mm_max_epi16(_mm_max_epi16(_mm_max_epi16(m[0], m[1]), _mm_max_epi16(m[2], m[3])),
                                       _mm_max_epi16(_mm_max_epi16(m[4], m[5]), _mm_max_epi16(m[6], m[7])));
            mx = _mm_max_epi16(mx, _mm_srli_si128(mx, 8));
            mx = _mm_max_epi16(mx, _mm_srli_si128(mx, 4));
            mx = _mm_max_epi16(mx, _mm_srli_si128(mx, 2));
            const int16_t best = static_cast<int16_t>(_mm_extract_epi16(mx, 0));
            const __m128i v = _mm_set1_epi16(best);
            for (int k = 0; k < 8; k++) m[k] = _mm_sub_epi16(m[k], v);
            taken += best;
        }
    }

    traceBack(decisions, steps, nbits, out);
    return static_cast<int>(taken + static_cast<int16_t>(_mm_extract_epi16(m[0], 0)));
}

#else

int viterbiDecode(const int8_t* mother, int nbits, uint8_t* out) {
    return viterbiDecodePlain(mother, nbits, out);
}

#endif

int viterbiDecodePlain(const int8_t* mother, int nbits, uint8_t* out) {
    const CodeTable& ct = codeTable();
    const int steps = nbits + 6;
    std::vector<uint64_t>& decisions = decisionBuffer(steps);
    const int kNone = std::numeric_limits<int>::min() / 4;
    int metric[64], next[64];
    for (int s = 0; s < 64; s++) metric[s] = s == 0 ? 0 : kNone;

    for (int t = 0; t < steps; t++) {
        const int8_t* m = mother + 4 * t;
        // the branch metric of each of the 16 code words
        int bm[16];
        for (int w = 0; w < 16; w++)
            bm[w] = ((w & 8) ? -m[0] : m[0]) + ((w & 4) ? -m[1] : m[1]) + ((w & 2) ? -m[2] : m[2]) + ((w & 1) ? -m[3] : m[3]);
        uint64_t dec = 0;
        for (int ns = 0; ns < 64; ns++) {
            const int a = ns >> 5;
            const int s0 = (ns & 31) << 1, s1 = s0 | 1;
            const int m0 = metric[s0] + bm[ct.out[s0][a]];
            const int m1 = metric[s1] + bm[ct.out[s1][a]];
            if (m1 > m0) {
                next[ns] = m1;
                dec |= uint64_t(1) << ns;
            } else {
                next[ns] = m0;
            }
        }
        decisions[static_cast<size_t>(t)] = dec;
        for (int s = 0; s < 64; s++) metric[s] = next[s];
    }

    traceBack(decisions, steps, nbits, out);
    return metric[0];
}

void convEncode(const uint8_t* bits, int nbits, uint8_t* mother) {
    const CodeTable& ct = codeTable();
    int s = 0;
    for (int t = 0; t < nbits + 6; t++) {
        const int a = t < nbits ? (bits[t] & 1) : 0;
        const uint8_t w = ct.out[s][a];
        mother[4 * t + 0] = (w >> 3) & 1;
        mother[4 * t + 1] = (w >> 2) & 1;
        mother[4 * t + 2] = (w >> 1) & 1;
        mother[4 * t + 3] = w & 1;
        s = (a << 5) | (s >> 1);
    }
}

void countCorrected(const int8_t* mother, const uint8_t* bits, int nbits, uint8_t* recoded, uint64_t& received,
                    uint64_t& wrong) {
    convEncode(bits, nbits, recoded);
    const size_t n = 4 * (static_cast<size_t>(nbits) + 6);
    unsigned r = 0, w = 0;
    for (size_t i = 0; i < n; i++) {
        const unsigned known = mother[i] != 0;
        r += known;
        w += known & (static_cast<unsigned>(mother[i] < 0) ^ recoded[i]);
    }
    received += r;
    wrong += w;
}

}  // namespace air
}  // namespace tvhair
