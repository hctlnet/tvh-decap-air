// The stations in a window of the spectrum: FM stations and AM carriers
// made here, with noise, are found at their frequencies of the raster, and
// nothing else is - not the skirts of a strong station, not a carrier
// without sidebands, not what is off the raster.
//
// SPDX-License-Identifier: GPL-3.0-or-later
#include "../src/rx/radio_scan.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

static int failures = 0;
#define CHECK(c, ...)                         \
    do {                                      \
        if (!(c)) {                           \
            std::printf("FAIL: " __VA_ARGS__); \
            std::printf("\n");                \
            failures++;                       \
        }                                     \
    } while (0)

static const double kFs = 2048000.0;

struct Fm {
    double offset_hz, amplitude;
    bool stereo;
};
struct Am {
    double offset_hz, carrier, depth;
};

static std::vector<uint8_t> signal(double seconds, const std::vector<Fm>& fm, const std::vector<Am>& am, double noise_rms) {
    const size_t n = static_cast<size_t>(kFs * seconds);
    std::vector<uint8_t> iq(2 * n);
    std::vector<double> phase(fm.size(), 0.0);
    std::mt19937 rng(11);
    std::normal_distribution<double> noise(0, noise_rms);
    for (size_t i = 0; i < n; i++) {
        const double t = static_cast<double>(i) / kFs;
        double re = noise(rng), im = noise(rng);
        for (size_t k = 0; k < fm.size(); k++) {
            const double tone = 1000 + 700 * static_cast<double>(k);
            const double l = 0.4 * std::sin(2 * M_PI * tone * t), r = 0.4 * std::sin(2 * M_PI * 3 * tone * t);
            double m = 0.45 * (l + r);
            if (fm[k].stereo) m += 0.09 * std::sin(2 * M_PI * 19000 * t) + 0.45 * (l - r) * std::sin(2 * M_PI * 38000 * t);
            phase[k] += 2 * M_PI * (fm[k].offset_hz + 75000 * m) / kFs;
            re += fm[k].amplitude * std::cos(phase[k]);
            im += fm[k].amplitude * std::sin(phase[k]);
        }
        for (size_t k = 0; k < am.size(); k++) {
            const double a = am[k].carrier * (1 + am[k].depth * std::sin(2 * M_PI * (800 + 300 * static_cast<double>(k)) * t));
            const double p = 2 * M_PI * am[k].offset_hz * t;
            re += a * std::cos(p);
            im += a * std::sin(p);
        }
        iq[2 * i] = static_cast<uint8_t>(std::max(0.0, std::min(255.0, std::floor(re * 128 + 128))));
        iq[2 * i + 1] = static_cast<uint8_t>(std::max(0.0, std::min(255.0, std::floor(im * 128 + 128))));
    }
    return iq;
}

using tvhair::air::RadioScan;

static std::vector<RadioScan::Station> scan(RadioScan::Kind kind, uint64_t centre, uint32_t raster, const std::vector<uint8_t>& iq, bool* done) {
    RadioScan sc(kind, centre, raster);
    // pieces of odd sizes, as a radio gives them
    for (size_t pos = 0, n = 30000; pos < iq.size(); pos += n, n = 2 * (1 + (pos * 7) % 40000))
        sc.feedCu8(iq.data() + pos, std::min(n, iq.size() - pos));
    *done = sc.done();
    return sc.stations();
}

int main() {
    bool done = false;

    // FM around 89.0 MHz: a strong stereo station at 88.6, a weaker mono one
    // at 89.3, one at 89.75 that is on no frequency of the raster
    {
        const auto iq = signal(7.0, {{-400000, 0.30, true}, {300000, 0.05, false}, {750000, 0.1, true}}, {}, 0.01);
        const auto st = scan(RadioScan::Kind::Fm, 89000000, 100000, iq, &done);
        std::printf("FM:");
        for (const auto& s : st) std::printf(" %.1f MHz (%s, %.0f dB)", s.frequency_hz / 1e6, s.stereo ? "stereo" : "mono", s.snr_db);
        std::printf("%s\n", done ? ", done" : "");
        CHECK(st.size() == 2, "FM: %zu stations, there are two on the raster", st.size());
        CHECK(st.size() >= 1 && st[0].frequency_hz == 88600000 && st[0].stereo, "FM: no stereo station at 88.6 MHz");
        CHECK(st.size() >= 2 && st[1].frequency_hz == 89300000 && !st[1].stereo, "FM: no mono station at 89.3 MHz");
        CHECK(done, "FM: the scan is not done after seven seconds");
    }
    // the same band on the 50 kHz raster: the stations at 88.6 and 89.3 MHz
    // where they are and not beside, and the one at 89.75 MHz is a
    // frequency of this raster
    {
        const auto iq = signal(9.0, {{-400000, 0.30, true}, {300000, 0.05, false}, {750000, 0.1, true}}, {}, 0.01);
        const auto st = scan(RadioScan::Kind::Fm, 89000000, 50000, iq, &done);
        std::printf("FM, 50 kHz:");
        for (const auto& s : st) std::printf(" %.2f MHz (%s, %.0f dB)", s.frequency_hz / 1e6, s.stereo ? "stereo" : "mono", s.snr_db);
        std::printf("%s\n", done ? ", done" : "");
        CHECK(st.size() == 3, "FM on the 50 kHz raster: %zu stations, there are three", st.size());
        CHECK(st.size() == 3 && st[0].frequency_hz == 88600000 && st[1].frequency_hz == 89300000 && st[2].frequency_hz == 89750000,
              "FM on the 50 kHz raster: not at 88.6, 89.3 and 89.75 MHz");
    }
    // a station alone, at a frequency only the 50 kHz raster has: found
    // there, once (not at the frequencies next to it too)
    {
        const auto iq = signal(9.0, {{250000, 0.2, true}}, {}, 0.01);
        const auto st = scan(RadioScan::Kind::Fm, 100000000, 50000, iq, &done);
        CHECK(st.size() == 1 && st[0].frequency_hz == 100250000, "FM on the 50 kHz raster: %zu stations, there is one at 100.25 MHz", st.size());
    }
    // noise only: nothing
    {
        const auto iq = signal(7.0, {}, {}, 0.05);
        const auto st = scan(RadioScan::Kind::Fm, 100000000, 100000, iq, &done);
        CHECK(st.empty(), "FM: %zu stations in noise", st.size());
        CHECK(done, "FM: the scan of noise is not done after seven seconds");
    }
    // AM around 6.1 MHz on the 5 kHz raster: stations at 5995 and 6155 kHz
    // (their carriers 12.6 and 16.1 dB over the noise in 9 kHz), a carrier
    // without sidebands at 6050 kHz, a station too weak to receive at 6400
    // kHz (4.6 dB)
    {
        const auto iq = signal(8.0, {}, {{-105000 + 15, 0.02, 0.5}, {55000 - 10, 0.03, 0.6}, {-50000, 0.02, 0.0}, {300000, 0.008, 0.5}}, 0.05);
        const auto st = scan(RadioScan::Kind::Am, 6100000, 5000, iq, &done);
        std::printf("AM:");
        for (const auto& s : st) std::printf(" %u kHz (%.0f dB)", s.frequency_hz / 1000, s.snr_db);
        std::printf("%s\n", done ? ", done" : "");
        CHECK(st.size() == 2, "AM: %zu stations, there are two", st.size());
        CHECK(st.size() >= 1 && st[0].frequency_hz == 5995000, "AM: no station at 5995 kHz");
        CHECK(st.size() >= 2 && st[1].frequency_hz == 6155000, "AM: no station at 6155 kHz");
        CHECK(done, "AM: the scan is not done after eight seconds");
        // and the same with a raster of 1 kHz: each carrier where it is, once
        const auto st1 = scan(RadioScan::Kind::Am, 6100000, 1000, iq, &done);
        CHECK(st1.size() == 2 && st1[0].frequency_hz == 5995000 && st1[1].frequency_hz == 6155000,
              "AM with a raster of 1 kHz: %zu stations, there are those at 5995 and 6155 kHz", st1.size());
    }
    if (failures) {
        std::printf("%d checks failed\n", failures);
        return 1;
    }
    std::printf("all checks passed\n");
    return 0;
}
