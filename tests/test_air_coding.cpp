// DAB from the air: the tables and the coding checked by themselves.
//
// - the frequency interleaver is a permutation of the 1536 carriers, the
//   phase reference has one unit point on each of them
// - the FFT forth and back gives the input
// - the PRBS starts as clause 10 says
// - each profile of equal error protection and each index of table 8:
//   random bits through the mother code and the puncturing make exactly
//   the code bits the size has (with the padding of table 8); with code
//   bits flipped the Viterbi decoder gives the bits back
//
// SPDX-License-Identifier: GPL-3.0-or-later
#include "../src/rx/coding.hpp"
#include "../src/rx/dsp.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <set>
#include <vector>

using namespace tvhair::air;

static int failures = 0;
#define CHECK(c, ...)                         \
    do {                                      \
        if (!(c)) {                           \
            std::printf("FAIL: " __VA_ARGS__); \
            std::printf("\n");                \
            failures++;                       \
        }                                     \
    } while (0)

// the code bits that are sent, as the transmitter punctures them
static std::vector<uint8_t> puncture(const std::vector<uint8_t>& mother, const std::vector<std::pair<int, int>>& groups) {
    std::vector<uint8_t> out;
    size_t m = 0;
    for (const auto& g : groups) {
        const uint32_t pv = puncturingVector(g.second);
        for (int n = 0; n < g.first; n++)
            for (int j = 0; j < 32; j++, m++)
                if ((pv >> (31 - j)) & 1u) out.push_back(mother[m]);
    }
    for (int j = 0; j < 24; j++, m++)
        if ((j & 3) < 2) out.push_back(mother[m]);
    return out;
}

// info bits through code, puncturing, errors, depuncturing and Viterbi
static bool roundTrip(std::mt19937& rng, const std::vector<std::pair<int, int>>& groups, int info_bits, size_t code_bits,
                      double flip, const char* what) {
    std::vector<uint8_t> bits(static_cast<size_t>(info_bits)), mother(static_cast<size_t>(4 * (info_bits + 6)));
    for (auto& b : bits) b = rng() & 1;
    convEncode(bits.data(), info_bits, mother.data());
    std::vector<uint8_t> tx = puncture(mother, groups);
    CHECK(tx.size() == code_bits, "%s: %zu code bits, the size has %zu", what, tx.size(), code_bits);
    std::uniform_real_distribution<double> u(0, 1);
    std::vector<int8_t> rx(tx.size());
    for (size_t i = 0; i < tx.size(); i++) {
        int8_t v = tx[i] ? -64 : 64;
        if (u(rng) < flip) v = static_cast<int8_t>(-v / 2);
        rx[i] = v;
    }
    std::vector<int8_t> m(mother.size());
    const size_t used = depuncture(rx.data(), groups, m.data());
    CHECK(used == tx.size(), "%s: depuncturing took %zu of %zu", what, used, tx.size());
    std::vector<uint8_t> out(static_cast<size_t>(info_bits));
    viterbiDecode(m.data(), info_bits, out.data());
    const bool ok = out == bits;
    CHECK(ok, "%s: decoded bits differ", what);
    return ok;
}

int main() {
    // frequency interleaver
    const std::vector<int>& fi = frequencyInterleaver();
    std::set<int> carriers(fi.begin(), fi.end());
    CHECK(fi.size() == 1536 && carriers.size() == 1536 && !carriers.count(0) && *carriers.begin() == -768 &&
              *carriers.rbegin() == 768,
          "frequency interleaver is no permutation of the carriers");

    // phase reference: unit points on the carriers, 0 elsewhere
    const std::vector<cf>& prs = phaseReference();
    int on = 0;
    for (int b = 0; b < kTu; b++) {
        const int k = b < kTu / 2 ? b : b - kTu;
        const float a = std::abs(prs[static_cast<size_t>(b)]);
        if (k != 0 && k >= -768 && k <= 768) {
            on++;
            CHECK(std::fabs(a - 1.0f) < 1e-5f, "phase reference not 1 at carrier %d", k);
        } else {
            CHECK(a == 0.0f, "phase reference not 0 at bin %d", b);
        }
    }
    CHECK(on == 1536, "phase reference on %d carriers", on);

    // FFT forth and back
    {
        std::mt19937 rng(7);
        std::normal_distribution<float> g(0, 1);
        std::vector<cf> x(kTu), y;
        for (auto& v : x) v = cf(g(rng), g(rng));
        y = x;
        Fft fwd(false), inv(true);
        fwd.run(y.data());
        inv.run(y.data());
        double err = 0;
        for (int i = 0; i < kTu; i++) err = std::max(err, double(std::abs(y[static_cast<size_t>(i)] / float(kTu) - x[static_cast<size_t>(i)])));
        CHECK(err < 1e-4, "FFT forth and back off by %g", err);
    }

    // PRBS: 0000 0111 1011 1110 (clause 10)
    {
        uint8_t b[16] = {0};
        energyDispersal(b, 16);
        const uint8_t want[16] = {0, 0, 0, 0, 0, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1, 0};
        bool same = true;
        for (int i = 0; i < 16; i++) same = same && b[i] == want[i];
        CHECK(same, "PRBS does not start as clause 10 says");
    }

    std::mt19937 rng(1);
    char what[64];

    // the FIC: 768 bits into 2304
    roundTrip(rng, {{21 * 4, 16}, {3 * 4, 15}}, 768, 2304, 0.03, "FIC");

    // equal error protection: profiles A and B, all levels, several sizes
    int eep = 0;
    for (int option = 0; option < 2; option++) {
        static const int mulA[4] = {12, 8, 6, 4}, mulB[4] = {27, 21, 18, 15};
        for (int level = 1; level <= 4; level++) {
            for (int n : {1, 2, 4, 7}) {
                const int size = (option ? mulB : mulA)[level - 1] * n;
                EepGeometry g;
                if (!eepGeometry(option, level, size, g)) {
                    CHECK(false, "EEP %d%c size %d unknown", level, option ? 'B' : 'A', size);
                    continue;
                }
                std::vector<std::pair<int, int>> groups;
                if (g.l1 > 0) groups.emplace_back(4 * g.l1, g.pi1);
                if (g.l2 > 0) groups.emplace_back(4 * g.l2, g.pi2);
                std::snprintf(what, sizeof(what), "EEP %d%c %d kbit/s", level, option ? 'B' : 'A', g.bitrate);
                roundTrip(rng, groups, g.bitrate * 24, static_cast<size_t>(size) * 64, level == 4 ? 0.002 : 0.01, what);
                eep++;
            }
        }
    }

    // unequal error protection: all 64 indices; the code word is padded
    // to the size with at most a CU
    for (int idx = 0; idx < 64; idx++) {
        UepGeometry g;
        if (!uepGeometry(idx, g)) {
            CHECK(false, "UEP index %d unknown", idx);
            continue;
        }
        std::vector<std::pair<int, int>> groups;
        size_t code = 12;
        int info = 0;
        for (int i = 0; i < 4; i++) {
            if (g.l[i] <= 0) continue;
            groups.emplace_back(4 * g.l[i], g.pi[i]);
            code += static_cast<size_t>(g.l[i]) * 4 * (8 + g.pi[i]);
            info += 32 * g.l[i];
        }
        CHECK(info == g.bitrate * 24, "UEP index %d: blocks carry %d bits, the bit rate %d", idx, info, g.bitrate * 24);
        CHECK(code <= static_cast<size_t>(g.size) * 64 && code + 64 > static_cast<size_t>(g.size) * 64,
              "UEP index %d: %zu code bits for %d CUs", idx, code, g.size);
        std::snprintf(what, sizeof(what), "UEP %d (index %d)", g.level, idx);
        roundTrip(rng, groups, info, code, g.level == 5 ? 0.002 : 0.01, what);
    }

    // the Viterbi decoder that takes eight registers at a time (where the
    // processor has SSE2) against the plain one: soft values of noise alone,
    // with all ties and extremes, give the same bits and the same metric
    int compared = 0;
    for (int nbits : {1, 7, 16, 17, 250, 768, 2688, 4608}) {
        for (int kind = 0; kind < 4; kind++) {
            std::vector<int8_t> m(static_cast<size_t>(4 * (nbits + 6)));
            for (auto& v : m) {
                const int r = static_cast<int>(rng() % 256) - 128;
                v = static_cast<int8_t>(kind == 0   ? std::max(r, -127)                 // any value
                                        : kind == 1 ? (r < 0 ? -127 : 127)             // extremes
                                        : kind == 2 ? (r % 3 - (r < 0 ? -1 : 1)) % 2   // -1, 0, 1: ties
                                                    : 0);                              // nothing known
            }
            std::vector<uint8_t> a(static_cast<size_t>(nbits)), b(static_cast<size_t>(nbits));
            const int ma = viterbiDecode(m.data(), nbits, a.data());
            const int mb = viterbiDecodePlain(m.data(), nbits, b.data());
            CHECK(a == b && ma == mb, "Viterbi decoders differ: %d bits, input kind %d, metrics %d and %d", nbits, kind, ma, mb);
            compared++;
        }
    }

    std::printf("%s: %d EEP profiles and 64 UEP indices, %d comparisons of the Viterbi decoders\n", failures ? "FAILED" : "OK", eep, compared);
    return failures ? 1 : 0;
}
