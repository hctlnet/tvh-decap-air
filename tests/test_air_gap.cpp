// Samples lost before the receiver: the audio of an FM and of an AM station
// keeps its time line. The signal of a station (FM: a tone of 1 kHz in both
// channels, with the pilot; AM: a carrier with a tone of 1 kHz) goes through
// its demodulator and the line of its audio (AudioLine) once whole and once
// with half a second and some samples cut out of it, which the line is told
// of as a host tells a stage (the demodulator drops what waits for more
// and keeps what it learnt of the station, as FmStream::lost() and
// AmStream::lost() do):
//
// - the audio is as long as without the cut: the cut is silence, and so is
//   what the demodulator needs to start anew (as much as it holds back at
//   the start of the whole signal: FM 0.9 ms, AM 4 ms)
// - up to the cut the audio is that of the whole signal, faded out at its
//   end; the silence starts there, at the frame of the cut, and ends at the
//   frame of the first sample after the cut
// - after the silence it is that of the whole signal again at the same
//   place (the same time), faded in: no step on either side larger than
//   the tone has
// - a cut said to be longer than the line fills (or of unknown length):
//   no silence, the audio goes on where it is
// - the demodulator says the station is there right after the cut, as it
//   did before it
//
// SPDX-License-Identifier: GPL-3.0-or-later
#include "../src/rx/am.hpp"
#include "../src/rx/fm.hpp"
#include "../src/ts/radio_service.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>

using namespace tvhair;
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

namespace {

constexpr int kRate = 2048000;
constexpr size_t kUnit = 32768;     // samples a unit, as a host gives them

// 8-bit I/Q of a station in the middle: FM with a tone of 1 kHz in left and
// right and the pilot, or AM with a tone of 1 kHz at 50 %
std::vector<uint8_t> signal(bool fm, double seconds) {
    const size_t n = static_cast<size_t>(seconds * kRate);
    std::vector<uint8_t> iq(2 * n);
    std::mt19937 rng(5);
    std::normal_distribution<double> noise(0, 0.01);
    double phase = 0;
    for (size_t i = 0; i < n; i++) {
        const double t = static_cast<double>(i) / kRate;
        const double tone = std::sin(2 * M_PI * 1000 * t);
        double re, im;
        if (fm) {
            const double m = 0.9 * 0.4 * tone + 0.09 * std::sin(2 * M_PI * 19000 * t);
            phase += 2 * M_PI * 75000 * m / kRate;
            re = 0.3 * std::cos(phase);
            im = 0.3 * std::sin(phase);
        } else {
            re = 0.25 * (1 + 0.5 * tone);
            im = 0;
        }
        re += noise(rng);
        im += noise(rng);
        iq[2 * i] = static_cast<uint8_t>(std::max(0.0, std::min(255.0, std::floor(re * 128 + 128))));
        iq[2 * i + 1] = static_cast<uint8_t>(std::max(0.0, std::min(255.0, std::floor(im * 128 + 128))));
    }
    return iq;
}

struct Out {
    std::vector<int16_t> pcm;   // the first channel
    uint64_t silence = 0;
    // a station was there before the cut, right after it, and a unit later
    bool station_before = false, station_at = false, station_after = false;
};

// The signal through the demodulator and the line of its audio; the
// samples from cut on, n of them, lost and said to be `told` (no cut: n 0)
template <typename Demod>
Out run(const std::vector<uint8_t>& iq, int channels, size_t cut, size_t n, int64_t told) {
    Demod d;
    AudioLine line(kRate, Demod::kAudioRate, channels);
    Out o;
    line.start([&](const int16_t* pcm, size_t frames) {
        for (size_t f = 0; f < frames; f++) o.pcm.push_back(pcm[f * static_cast<size_t>(channels)]);
    });
    d.setAudioCallback([&](const int16_t* pcm, size_t frames) { line.audio(pcm, frames); });
    const size_t total = iq.size() / 2;
    auto feed = [&](size_t from, size_t to) {
        for (size_t at = from; at < to;) {
            const size_t m = std::min(kUnit, to - at);
            line.input(m);
            d.feedCu8(iq.data() + 2 * at, 2 * m);
            at += m;
        }
    };
    if (n == 0) {
        feed(0, total);
    } else {
        feed(0, cut);
        o.station_before = d.stats().carrier;
        d.lost();
        line.gap(told);
        o.station_at = d.stats().carrier;
        const size_t one = std::min(cut + n + kUnit, total);
        feed(cut + n, one);
        o.station_after = d.stats().carrier;
        feed(one, total);
    }
    o.silence = line.silence();
    return o;
}

// the longest run of zeros: where it starts, how long it is
std::pair<size_t, size_t> zeros(const std::vector<int16_t>& pcm) {
    size_t best_at = 0, best = 0;
    for (size_t i = 0; i < pcm.size();) {
        if (pcm[i] != 0) {
            i++;
            continue;
        }
        size_t j = i;
        while (j < pcm.size() && pcm[j] == 0) j++;
        if (j - i > best) {
            best = j - i;
            best_at = i;
        }
        i = j;
    }
    return {best_at, best};
}

template <typename Demod>
void gap(const char* what, bool fm, double settle) {
    const int out_rate = Demod::kAudioRate;
    const std::vector<uint8_t> iq = signal(fm, 2.5);
    // half a second and some, from an odd place
    const size_t cut = 1228801, n = kRate / 2 + 77;
    const int ch = fm ? 2 : 1;
    const Out whole = run<Demod>(iq, ch, 0, 0, 0);
    const Out cuts = run<Demod>(iq, ch, cut, n, static_cast<int64_t>(n));
    const double lost_frames = static_cast<double>(n) * out_rate / kRate;
    // what the demodulator holds back at a start: the audio of the whole
    // signal is that much shorter than the signal, and the line holds the fade
    const size_t fade = static_cast<size_t>(std::lround(AudioLine::kFadeSeconds * out_rate));
    const double start = static_cast<double>(iq.size() / 2) * out_rate / kRate - static_cast<double>(whole.pcm.size() + fade);
    const auto z = zeros(cuts.pcm);
    // the station is there as it was: a gap is no start (a host that asks
    // how it is received right after one is not told "no station")
    CHECK(cuts.station_before && cuts.station_at && cuts.station_after, "%s: a station before the cut %d, right after it %d, a unit later %d",
          what, cuts.station_before, cuts.station_at, cuts.station_after);
    // the audio before the cut: as that of the whole signal up to its fade
    bool before = z.first > fade;
    for (size_t i = 0; before && i + fade < z.first; i++) before = cuts.pcm[i] == whole.pcm[i];
    // after it, from `settle` on, half a second: as that of the whole signal at the same place
    double peak = 0, diff = 0;
    const size_t from = z.first + z.second + static_cast<size_t>(settle * out_rate), to = from + static_cast<size_t>(out_rate / 2);
    for (size_t i = from; i < to && i < cuts.pcm.size() && i < whole.pcm.size(); i++) {
        peak = std::max(peak, std::fabs(static_cast<double>(whole.pcm[i])));
        diff = std::max(diff, std::fabs(static_cast<double>(cuts.pcm[i]) - whole.pcm[i]));
    }
    // no step around the silence larger than those of the tone in the whole signal
    double step = 0, step_whole = 0;
    for (size_t i = 1; i < whole.pcm.size(); i++)
        step_whole = std::max(step_whole, std::fabs(static_cast<double>(whole.pcm[i]) - whole.pcm[i - 1]));
    for (size_t i = z.first > 2 * fade ? z.first - 2 * fade : 1; i < z.first + z.second + 4 * fade && i < cuts.pcm.size(); i++)
        step = std::max(step, std::fabs(static_cast<double>(cuts.pcm[i]) - cuts.pcm[i - 1]));
    const long longer = static_cast<long>(cuts.pcm.size()) - static_cast<long>(whole.pcm.size());
    std::printf("%s: %zu samples cut (%.1f frames of audio, the demodulator starts in %.0f): %zu frames of audio, %ld against "
                "the whole signal; silence %llu frames from %zu (%zu zero), the audio before it the same %d, after it off by %.1f of "
                "%.0f; steps %.0f (%.0f)\n",
                what, n, lost_frames, start, cuts.pcm.size(), longer, static_cast<unsigned long long>(cuts.silence), z.first,
                z.second, before, diff, peak, step, step_whole);
    CHECK(std::labs(longer) <= 2, "%s: the audio is %ld frames longer than without the cut", what, longer);
    CHECK(std::fabs(static_cast<double>(cuts.silence) - lost_frames - start) <= 2,
          "%s: %llu frames of silence for %.1f lost and %.0f to start anew", what, static_cast<unsigned long long>(cuts.silence),
          lost_frames, start);
    CHECK(z.second >= cuts.silence, "%s: the silence is not in one piece (%zu frames of it)", what, z.second);
    // where it is: from the frame of the cut on (in the whole signal that
    // frame is `start` after it) to the frame of the first sample after it
    const double begins = static_cast<double>(cut) * out_rate / kRate - start, ends = static_cast<double>(cut + n) * out_rate / kRate;
    CHECK(std::fabs(static_cast<double>(z.first) - begins) <= 5 && std::fabs(static_cast<double>(z.first + z.second) - ends) <= 5,
          "%s: the silence is from %zu to %zu, not from %.0f to %.0f", what, z.first, z.first + z.second, begins, ends);
    CHECK(before, "%s: the audio before the cut is not that of the whole signal", what);
    CHECK(peak > 1000 && diff < 0.03 * peak, "%s: the audio after the cut is not where it is in the whole signal (off by %.1f of %.0f)",
          what, diff, peak);
    CHECK(step <= 1.2 * step_whole, "%s: a step of %.0f at the cut, the tone has %.0f at most", what, step, step_whole);

    // a cut said to be too long to fill, and one of unknown length: no silence
    for (int64_t told : {static_cast<int64_t>((AudioLine::kMaxSilenceSeconds + 1) * kRate), static_cast<int64_t>(-1)}) {
        const Out o = run<Demod>(iq, ch, cut, n, told);
        const long shorter = static_cast<long>(whole.pcm.size()) - static_cast<long>(o.pcm.size());
        std::printf("%s, told %lld lost: silence %llu, %ld frames shorter\n", what, static_cast<long long>(told),
                    static_cast<unsigned long long>(o.silence), shorter);
        CHECK(o.silence == 0 && std::fabs(static_cast<double>(shorter) - lost_frames - start) <= 2,
              "%s, told %lld lost: silence %llu, %ld frames shorter", what, static_cast<long long>(told),
              static_cast<unsigned long long>(o.silence), shorter);
    }
}

}  // namespace

int main() {
    // (FM: the filters and the carrier offset have settled 50 ms after a
    // start; AM: the mean of the carrier its level is taken against 300 ms)
    gap<FmDemod>("FM", true, 0.05);
    gap<AmDemod>("AM", false, 0.3);
    std::printf("%s\n", failures ? "FAILED" : "OK");
    return failures ? 1 : 0;
}
