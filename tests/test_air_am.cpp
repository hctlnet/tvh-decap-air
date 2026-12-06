// AM broadcast from the air: the demodulator on signals made here.
//
// A carrier 300 kHz off the middle with a tone of 1 kHz at half modulation
// and noise, as 8-bit samples at 2.048 Msps: the tone comes out at its
// level, a station is found with its carrier where it is and about as far
// over the noise as it was made. A carrier without modulation is no
// station, noise is none, and a strong station 10 kHz away is not heard.
//
// SPDX-License-Identifier: GPL-3.0-or-later
#include "../src/rx/am.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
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

static double tone(const std::vector<int16_t>& pcm, double hz) {
    double re = 0, im = 0;
    for (size_t i = 0; i < pcm.size(); i++) {
        const double a = 2 * M_PI * hz * static_cast<double>(i) / AmDemod::kAudioRate;
        re += pcm[i] * std::cos(a);
        im += pcm[i] * std::sin(a);
    }
    return 2 * std::sqrt(re * re + im * im) / static_cast<double>(pcm.size()) / 32768.0;
}

struct Result {
    std::vector<int16_t> pcm;   // after the first second
    AmDemod::Stats stats;
};

// carrier: its amplitude (0: none); depth: of the tone of 1 kHz; neighbour:
// the amplitude of a station 10 kHz above with a tone of 2.5 kHz at 0.8
static Result run(double carrier, double depth, double noise_rms, double neighbour) {
    const double fs = AmDemod::kInputRate, station = 300000 + 20;
    const size_t n = static_cast<size_t>(fs * 2.5);
    std::vector<uint8_t> iq(2 * n);
    std::mt19937 rng(5);
    std::normal_distribution<double> noise(0, noise_rms);
    for (size_t i = 0; i < n; i++) {
        const double t = static_cast<double>(i) / fs;
        const double a = carrier * (1 + depth * std::sin(2 * M_PI * 1000 * t));
        const double b = neighbour * (1 + 0.8 * std::sin(2 * M_PI * 2500 * t));
        const double p = 2 * M_PI * station * t, q = 2 * M_PI * (station + 10000) * t;
        const double re = a * std::cos(p) + b * std::cos(q) + noise(rng), im = a * std::sin(p) + b * std::sin(q) + noise(rng);
        iq[2 * i] = static_cast<uint8_t>(std::max(0.0, std::min(255.0, std::floor(re * 128 + 128))));
        iq[2 * i + 1] = static_cast<uint8_t>(std::max(0.0, std::min(255.0, std::floor(im * 128 + 128))));
    }
    Result res;
    AmDemod am;
    am.setOffset(300000);
    uint64_t frames = 0;
    am.setAudioCallback([&](const int16_t* pcm, size_t f) {
        for (size_t i = 0; i < f; i++, frames++)
            if (frames >= static_cast<uint64_t>(AmDemod::kAudioRate)) res.pcm.push_back(pcm[i]);
    });
    for (size_t pos = 0; pos < iq.size(); pos += 65536) am.feedCu8(iq.data() + pos, std::min<size_t>(65536, iq.size() - pos));
    res.stats = am.stats();
    return res;
}

int main() {
    // a station: carrier 0.02, noise 0.05 per part (carrier over the noise in 9 kHz: 17.6 dB)
    {
        const Result r = run(0.02, 0.5, 0.05, 0);
        const double want = 10 * std::log10(0.02 * 0.02 / (2 * 0.05 * 0.05 * 9000 / AmDemod::kInputRate));
        std::printf("station: tone %.4f (0.25), carrier %.1f dB over the noise (made with %.1f), sidebands %.1f dB, offset %.0f Hz\n",
                    tone(r.pcm, 1000), r.stats.cnr_db, want, r.stats.sideband_db, r.stats.offset_hz);
        CHECK(r.stats.carrier, "station: not found");
        CHECK(std::fabs(tone(r.pcm, 1000) / 0.25 - 1) < 0.1, "station: level of the tone");
        CHECK(std::fabs(r.stats.cnr_db - want) < 2.0, "station: carrier over the noise %.1f dB, made with %.1f", r.stats.cnr_db, want);
        CHECK(std::fabs(r.stats.offset_hz - 20) < 70, "station: offset %.0f Hz", r.stats.offset_hz);
    }
    // the same with a station eight times as strong 10 kHz above
    {
        const Result r = run(0.02, 0.5, 0.02, 0.16);
        std::printf("with a neighbour: tone %.4f, its tone of 2.5 kHz %.5f, carrier %.1f dB\n", tone(r.pcm, 1000), tone(r.pcm, 2500),
                    r.stats.cnr_db);
        CHECK(r.stats.carrier && std::fabs(tone(r.pcm, 1000) / 0.25 - 1) < 0.1, "with a neighbour: the station");
        CHECK(tone(r.pcm, 2500) < 0.01, "with a neighbour: it is heard");
    }
    // a carrier alone, and noise alone
    {
        const Result r = run(0.02, 0, 0.05, 0);
        std::printf("carrier alone: %.1f dB over the noise, sidebands %.1f dB\n", r.stats.cnr_db, r.stats.sideband_db);
        CHECK(!r.stats.carrier, "carrier alone: taken for a station");
        const Result q = run(0, 0, 0.05, 0);
        std::printf("noise: carrier %.1f dB, sidebands %.1f dB\n", q.stats.cnr_db, q.stats.sideband_db);
        CHECK(!q.stats.carrier, "noise: taken for a station");
    }
    std::printf("%s\n", failures ? "FAILED" : "OK");
    return failures ? 1 : 0;
}
