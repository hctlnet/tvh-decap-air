// DAB from the air, made here: a transmitter of mode I for the tests. From
// FIBs and the logical frames of subchannels of its own to the complex
// samples at 2.048 Msps (EN 300 401: energy dispersal, the convolutional
// code and its puncturing, the time interleaving, QPSK with the frequency
// interleaving, the differential modulation, OFDM with its guard interval
// and the null symbol).
//
// What FIG 0/1 tells (told) and what the MSC carries (sent) are given apart:
// a test can tell what is not there. The logical frames are numbers of
// their own (logicalFrame()), so the receiver's frames can be checked.
//
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "../src/rx/coding.hpp"
#include "../src/rx/dsp.hpp"
#include "../src/rx/fic.hpp"
#include "../src/util/crc_utils.hpp"

#include <array>
#include <cmath>
#include <cstring>
#include <map>
#include <random>
#include <vector>

namespace dabsignal {

using namespace tvhair::air;

// a subchannel of equal error protection, profile A or B
struct Sub {
    int id, start, size, level;
    int option = 0;
};

inline int bitrateOf(const Sub& s) {
    EepGeometry g{};
    return eepGeometry(s.option, s.level, s.size, g) ? g.bitrate : 0;
}

// logical frame l of a subchannel: its bytes
inline std::vector<uint8_t> logicalFrame(int id, long l, size_t len) {
    std::vector<uint8_t> v(len);
    uint32_t x = static_cast<uint32_t>(id) * 2654435761u ^ static_cast<uint32_t>(l) * 40503u ^ 0x5bd1e995u;
    for (auto& b : v) {
        x = x * 1664525u + 1013904223u;
        b = static_cast<uint8_t>(x >> 24);
    }
    return v;
}

// the code bits that are sent, as the transmitter punctures them
inline std::vector<uint8_t> puncture(const std::vector<uint8_t>& mother, const std::vector<std::pair<int, int>>& groups) {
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

// bytes into bits (one a byte), the energy dispersal on them, the mother code, the puncturing
inline std::vector<uint8_t> codeWord(const uint8_t* bytes, size_t len, const std::vector<std::pair<int, int>>& groups) {
    std::vector<uint8_t> bits(len * 8);
    for (size_t i = 0; i < bits.size(); i++) bits[i] = (bytes[i / 8] >> (7 - i % 8)) & 1;
    energyDispersal(bits.data(), bits.size());
    std::vector<uint8_t> mother(4 * (bits.size() + 6));
    convEncode(bits.data(), static_cast<int>(bits.size()), mother.data());
    return puncture(mother, groups);
}

class Transmitter {
public:
    std::vector<Sub> told;      // what FIG 0/1 says
    std::vector<Sub> sent;      // what the MSC carries
    double noise = 0.002;       // of each of I and Q, against a signal of 0.25
    // the receiver is off by this much (Hz), and it moves by drift Hz a second
    double offset_hz = 0, drift_hz = 0;

    // the next transmission frame (96 ms)
    std::vector<cf> frame() {
        std::vector<uint8_t> bits(static_cast<size_t>(kFicBits + kMscBits), 0);
        for (int b = 0; b < kCifsPerFrame; b++) {
            const long cif = frame_ * kCifsPerFrame + b;
            fic(cif, bits.data() + static_cast<size_t>(b) * kFicBlockBits);
            msc(cif, bits.data() + kFicBits + static_cast<size_t>(b) * kCifBits);
        }
        frame_++;

        std::vector<cf> out(static_cast<size_t>(kFrame), cf(0, 0));
        const std::vector<int>& fi = frequencyInterleaver();
        std::vector<cf> z = phaseReference(), x(kTu);
        const float scale = 0.25f / std::sqrt(static_cast<float>(kCarriers));
        const float r = static_cast<float>(M_SQRT1_2);
        for (int l = 0; l < kSymbols; l++) {
            if (l > 0) {
                const uint8_t* p = bits.data() + static_cast<size_t>(l - 1) * kBitsPerSymbol;
                for (int n = 0; n < kCarriers; n++) {
                    const cf y((p[n] ? -r : r), (p[n + kCarriers] ? -r : r));
                    cf& c = z[static_cast<size_t>((fi[static_cast<size_t>(n)] + kTu) % kTu)];
                    c *= y;
                }
            }
            x = z;
            ifft_.run(x.data());
            cf* s = out.data() + kTnull + static_cast<size_t>(l) * kTs;
            for (int i = 0; i < kGuard; i++) s[i] = x[static_cast<size_t>(kTu - kGuard + i)] * scale;
            for (int i = 0; i < kTu; i++) s[kGuard + i] = x[static_cast<size_t>(i)] * scale;
        }
        if (offset_hz != 0 || drift_hz != 0) {
            for (auto& v : out) {
                v *= cf(static_cast<float>(std::cos(phase_)), static_cast<float>(std::sin(phase_)));
                phase_ = std::fmod(phase_ + 2 * M_PI * offset_hz / kSampleRate, 2 * M_PI);
                offset_hz += drift_hz / kSampleRate;
            }
        }
        if (noise > 0) {
            std::normal_distribution<float> g(0, static_cast<float>(noise));
            for (auto& v : out) v += cf(g(rng_), g(rng_));
        }
        return out;
    }

    long frames() const { return frame_; }
    // the FIC block of a CIF that was sent (the last 64), nullptr for none
    const std::vector<uint8_t>* ficOf(long cif) const {
        auto it = fic_.find(cif);
        return it != fic_.end() ? &it->second : nullptr;
    }

private:
    // FIB 0 of a block: FIG 0/0 with the CIF count and FIG 0/1 with up to 5
    // subchannels; FIBs 1 and 2 the next 7 each
    void fic(long cif, uint8_t* out) {
        uint8_t fibs[kFicBlockBytes];
        std::memset(fibs, 0, sizeof(fibs));
        size_t next = 0;
        for (int f = 0; f < kFibsPerBlock; f++) {
            uint8_t* fib = fibs + f * kFibBytes;
            size_t pos = 0;
            if (f == 0) {
                const long c = cif % 5000;
                const uint8_t fig00[] = {0x05, 0x00, 0x12, 0x34, static_cast<uint8_t>(c / 250), static_cast<uint8_t>(c % 250)};
                std::memcpy(fib, fig00, sizeof(fig00));
                pos = sizeof(fig00);
            }
            const size_t room = (30 - pos - 2) / 4;
            const size_t n = std::min(room, told.size() - next);
            if (n > 0) {
                fib[pos++] = static_cast<uint8_t>(1 + 4 * n);   // FIG type 0, its length
                fib[pos++] = 0x01;                              // C/N 0, OE 0, P/D 0, extension 1
                for (size_t i = 0; i < n; i++, next++) {
                    const Sub& s = told[next];
                    fib[pos++] = static_cast<uint8_t>(s.id << 2 | (s.start >> 8));
                    fib[pos++] = static_cast<uint8_t>(s.start & 0xFF);
                    fib[pos++] = static_cast<uint8_t>(0x80 | s.option << 4 | (s.level - 1) << 2 | (s.size >> 8));
                    fib[pos++] = static_cast<uint8_t>(s.size & 0xFF);
                }
            }
            if (pos < 30) fib[pos] = 0xFF;   // the end marker, padding after it
            const uint16_t crc = tvhair::crc16_ccitt_xor(fib, 30);
            fib[30] = static_cast<uint8_t>(crc >> 8);
            fib[31] = static_cast<uint8_t>(crc & 0xFF);
        }
        fic_[cif] = std::vector<uint8_t>(fibs, fibs + kFicBlockBytes);
        static const std::vector<std::pair<int, int>> groups = {{21 * 4, 16}, {3 * 4, 15}};
        const std::vector<uint8_t> code = codeWord(fibs, kFicBlockBytes, groups);
        std::memcpy(out, code.data(), code.size());
    }

    // the CIF: bit i of a subchannel is bit i of the code word of the logical frame kDelay[i % 16] CIFs before
    void msc(long cif, uint8_t* out) {
        static const int kDelay[16] = {0, 8, 4, 12, 2, 10, 6, 14, 1, 9, 5, 13, 3, 11, 7, 15};
        for (const Sub& s : sent) {
            const std::vector<uint8_t>* words[16];
            for (int r = 0; r < 16; r++) words[r] = &codeWordOf(s, cif - kDelay[r]);
            uint8_t* o = out + static_cast<size_t>(s.start) * kCuBits;
            for (size_t i = 0; i < static_cast<size_t>(s.size) * kCuBits; i++) o[i] = (*words[i % 16])[i];
        }
        // what is older than 16 CIFs is not needed any more
        for (auto it = words_.begin(); it != words_.end();) it = it->first.second < cif - 16 ? words_.erase(it) : std::next(it);
        for (auto it = fic_.begin(); it != fic_.end();) it = it->first < cif - 64 ? fic_.erase(it) : std::next(it);
    }

    const std::vector<uint8_t>& codeWordOf(const Sub& s, long l) {
        auto key = std::make_pair(s.id, l);
        auto it = words_.find(key);
        if (it != words_.end()) return it->second;
        EepGeometry g{};
        eepGeometry(s.option, s.level, s.size, g);
        std::vector<std::pair<int, int>> groups;
        if (g.l1 > 0) groups.emplace_back(4 * g.l1, g.pi1);
        if (g.l2 > 0) groups.emplace_back(4 * g.l2, g.pi2);
        const std::vector<uint8_t> data = logicalFrame(s.id, l, static_cast<size_t>(g.bitrate) * 3);
        return words_[key] = codeWord(data.data(), data.size(), groups);
    }

    long frame_ = 0;
    double phase_ = 0;
    Fft ifft_{true};
    std::mt19937 rng_{5};
    std::map<std::pair<int, long>, std::vector<uint8_t>> words_;
    std::map<long, std::vector<uint8_t>> fic_;
};

// The samples as a receiver with another clock takes them: one that is
// ppm parts per million fast takes that many more samples (a windowed sinc
// between the samples of the transmitter; the signal is well inside the
// band of the samples)
class ClockOff {
public:
    explicit ClockOff(double ppm) : step_(1.0 / (1.0 + ppm * 1e-6)), taps_(kPhases * 2 * kHalf) {
        // a sinc in a Kaiser window (beta 8), for each of kPhases places between two samples
        auto i0 = [](double x) {
            double sum = 1, term = 1;
            for (int k = 1; k < 30; k++) {
                term *= (x / (2 * k)) * (x / (2 * k));
                sum += term;
            }
            return sum;
        };
        for (int p = 0; p < kPhases; p++)
            for (int k = -kHalf + 1; k <= kHalf; k++) {
                const double t = k - static_cast<double>(p) / kPhases, w = t / kHalf;
                const double sinc = std::fabs(t) < 1e-12 ? 1.0 : std::sin(M_PI * t) / (M_PI * t);
                taps_[static_cast<size_t>(p * 2 * kHalf + k + kHalf - 1)] =
                    std::fabs(w) >= 1 ? 0.0f : static_cast<float>(sinc * i0(8.0 * std::sqrt(1 - w * w)) / i0(8.0));
            }
    }

    std::vector<cf> take(const std::vector<cf>& in) {
        buf_.insert(buf_.end(), in.begin(), in.end());
        std::vector<cf> out;
        for (;;) {
            const double at = pos_ - static_cast<double>(dropped_);
            const long i = static_cast<long>(std::floor(at));
            if (i + kHalf + 1 >= static_cast<long>(buf_.size())) break;
            if (i - kHalf >= 0) {
                const int p = static_cast<int>((at - static_cast<double>(i)) * kPhases);
                const float* h = taps_.data() + static_cast<size_t>(p * 2 * kHalf);
                const cf* x = buf_.data() + (i - kHalf + 1);
                cf v(0, 0);
                for (int k = 0; k < 2 * kHalf; k++) v += x[k] * h[k];
                out.push_back(v);
            }
            pos_ += step_;
        }
        // keep what the next ones need
        const long keep_from = static_cast<long>(std::floor(pos_ - static_cast<double>(dropped_))) - kHalf;
        if (keep_from > 0) {
            buf_.erase(buf_.begin(), buf_.begin() + keep_from);
            dropped_ += static_cast<uint64_t>(keep_from);
        }
        return out;
    }

private:
    static constexpr int kHalf = 16, kPhases = 256;
    double step_;
    std::vector<float> taps_;
    double pos_ = 0;
    uint64_t dropped_ = 0;
    std::vector<cf> buf_;
};

// What an ETI-NI frame (EN 300 799) says: false when it is not one
struct Eti {
    int nst = 0;
    long cif = -1;              // the CIF count of FIG 0/0 in its FIC, -1 none
    struct Stream {
        int id, start, tpl, stl;
        const uint8_t* data;
    };
    std::vector<Stream> streams;
};

inline bool parseEti(const uint8_t* f, size_t len, Eti& e, const char** why) {
    *why = nullptr;
    if (len != 6144) return *why = "not 6144 bytes", false;
    if (f[0] != 0xFF) return *why = "ERR", false;
    const uint32_t fsync = static_cast<uint32_t>(f[1]) << 16 | f[2] << 8 | f[3];
    if (fsync != 0x073AB6 && fsync != 0xF8C549) return *why = "FSYNC", false;
    if (!(f[5] & 0x80)) return *why = "no FIC", false;
    e.nst = f[5] & 0x7F;
    const int fl = (f[6] & 7) << 8 | f[7];
    size_t pos = 8;
    size_t mst = 0;
    for (int i = 0; i < e.nst; i++, pos += 4) {
        Eti::Stream s{};
        s.id = f[pos] >> 2;
        s.start = (f[pos] & 3) << 8 | f[pos + 1];
        s.tpl = f[pos + 2] >> 2;
        s.stl = (f[pos + 2] & 3) << 8 | f[pos + 3];
        mst += static_cast<size_t>(s.stl) * 8;
        e.streams.push_back(s);
    }
    if (8 + 4 * static_cast<size_t>(e.nst) + 4 + 96 + mst + 8 > len) return *why = "longer than the frame", false;
    if (static_cast<size_t>(fl) * 4 != 4 * static_cast<size_t>(e.nst) + 4 + 96 + mst) return *why = "FL", false;
    const uint16_t hcrc = tvhair::crc16_ccitt_xor(f + 4, pos + 2 - 4);
    if (hcrc != (f[pos + 2] << 8 | f[pos + 3])) return *why = "header CRC", false;
    pos += 4;
    const size_t m = pos;
    // FIG 0/0 of the first FIB, where the transmitter puts it
    if (f[pos] == 0x05 && f[pos + 1] == 0x00) e.cif = (f[pos + 4] & 0x1F) * 250 + f[pos + 5];
    pos += 96;
    for (auto& s : e.streams) {
        s.data = f + pos;
        pos += static_cast<size_t>(s.stl) * 8;
    }
    const uint16_t dcrc = tvhair::crc16_ccitt_xor(f + m, pos - m);
    if (dcrc != (f[pos] << 8 | f[pos + 1])) return *why = "MST CRC", false;
    return true;
}

}  // namespace dabsignal
