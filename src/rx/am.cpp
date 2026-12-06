// AM broadcast from the air: the demodulator.
//
// SPDX-License-Identifier: GPL-3.0-or-later
#include "am.hpp"

#include "dsp.hpp"

#include <algorithm>
#include <cmath>

namespace tvhair {
namespace air {

namespace {
constexpr double kWideRate = 128000.0, kChanRate = 16000.0;
// A station is there when its carrier is this much over the noise in 9 kHz
// and its sidebands that much over the noise in their width: a carrier
// alone is no station (a spur of a power supply). It stays one until they
// are below the second values: short wave fades.
constexpr double kCarrierDb = 10.0, kSidebandDb = 3.0;
constexpr double kCarrierOffDb = 7.0, kSidebandOffDb = 1.5;
// The first spectra after the start are not counted (the stick was just
// tuned, its gain control settles); then their mean, then a running one
constexpr int kMeasuresSkipped = 6, kMeasuresMean = 16;
// the carrier is looked for this far from where it should be
constexpr double kCarrierSearchHz = 300.0;
}  // namespace

AmDemod::AmDemod() : fft_(false), spec_(kTu), window_(kTu), power_(kTu) {
    // 2.048 MHz to 512 kHz to 128 kHz: what would fold onto the 30 kHz to
    // each side of the station (it and the noise around it) taken away
    taps1_ = firTwice(designLowpass(16, 0.125, 60));
    taps2_ = firTwice(designLowpass(28, 0.125, 60));
    // to 16 kHz: 4.4 kHz to each side kept, from 5.6 kHz on taken away
    taps3_ = firTwice(designLowpass(400, 5000.0 / kWideRate, 60));
    // 16 to 48 kHz: the audio kept, its images from 11.6 kHz on taken away
    const int per_phase = 16;
    taps4_len_ = per_phase;
    taps4_ = polyphase(designLowpass(3 * per_phase, 8000.0 / 48000.0, 60, 3.0), 3);
    window_ = hannWindow(kTu);
    reset();
}

void AmDemod::setOffset(double hz) {
    mixer_.setOffset(hz, kInputRate);
}

void AmDemod::reset() {
    stats_ = Stats{};
    carrier_p_ = side_p_ = noise_p_ = 0;
    measures_ = 0;
    mean_ = 0;
    chan_n_ = 0;
    lost();
}

void AmDemod::lost() {
    // the samples that wait in the low passes and the spectrum begun are of
    // before the gap. What was learnt of the station stays - it is there as
    // it was: whether it is one, its carrier and the noise around it (and
    // that the gain control of the stick has settled), the mean of its
    // envelope the audio is taken from
    in1_.clear();
    in2_.clear();
    in3_.clear();
    audio_.clear();
    spec_fill_ = 0;
    mixer_.restart();
}

void AmDemod::feedCu8(const uint8_t* iq, size_t bytes) {
    const size_t n = bytes / 2;
    const size_t at = in1_.size();
    in1_.resize(at + 2 * n);
    mixer_.cu8(iq, n, in1_.data() + at);
    stats_.samples += n;

    // of 4 samples one, twice
    firDecimate(in1_, taps1_, 4, in2_);
    const size_t before = in3_.size();
    firDecimate(in2_, taps2_, 4, in3_);

    // at 128 kHz: the spectrum, for the carrier and the noise
    for (size_t i = before; i + 1 < in3_.size(); i += 2) {
        spec_[spec_fill_] = cf(in3_[i] * window_[spec_fill_], in3_[i + 1] * window_[spec_fill_]);
        if (++spec_fill_ == static_cast<size_t>(kTu)) {
            spec_fill_ = 0;
            measure();
        }
    }

    // of 8 one: the station
    chan_.clear();
    const double level = firDecimate(in3_, taps3_, 8, chan_);
    if (!chan_.empty()) {
        stats_.level += 0.05 * (std::sqrt(level / static_cast<double>(chan_.size())) - stats_.level);
        narrow(chan_.data(), chan_.size());
    }
}

// every 16 ms
void AmDemod::measure() {
    fft_.run(spec_.data());
    const double bin = kWideRate / kTu;
    for (int i = 0; i < kTu; i++) power_[static_cast<size_t>(i)] = std::norm(spec_[static_cast<size_t>(i)]);
    auto at = [&](int k) { return static_cast<double>(power_[static_cast<size_t>((k + kTu) % kTu)]); };
    // the carrier: the largest near the middle, with its neighbours (the window widens it)
    const int reach = static_cast<int>(kCarrierSearchHz / bin);
    int peak = 0;
    for (int k = -reach; k <= reach; k++)
        if (at(k) > at(peak)) peak = k;
    const double carrier = at(peak - 1) + at(peak) + at(peak + 1);
    double side = 0;
    const int lo = static_cast<int>(100 / bin) + 1, hi = static_cast<int>(4500 / bin);
    for (int k = lo; k <= hi; k++) side += at(peak + k) + at(peak - k);
    // the noise: the median from 6 to 28 kHz to each side
    static thread_local std::vector<float> far;
    far.clear();
    for (int k = static_cast<int>(6000 / bin); k <= static_cast<int>(28000 / bin); k++) {
        far.push_back(power_[static_cast<size_t>((k + kTu) % kTu)]);
        far.push_back(power_[static_cast<size_t>((-k + kTu) % kTu)]);
    }
    std::nth_element(far.begin(), far.begin() + static_cast<std::ptrdiff_t>(far.size() / 2), far.end());
    // (the median of a power that is spread like noise is 0.69 of its mean)
    const double noise = far[far.size() / 2] / 0.693;
    // (counted no further than it is needed: it does not run over in a year
    // of a station)
    if (measures_ < kMeasuresSkipped + kMeasuresMean) measures_++;
    if (measures_ <= kMeasuresSkipped) return;
    const int n = measures_ - kMeasuresSkipped;
    const double k = n <= kMeasuresMean ? 1.0 / n : 1.0 / kMeasuresMean;    // over a quarter of a second
    carrier_p_ += k * (carrier - carrier_p_);
    side_p_ += k * (side - side_p_);
    noise_p_ += k * (noise - noise_p_);
    if (n < kMeasuresMean / 2) return;
    if (noise_p_ > 0) {
        // the three bins of a carrier hold its power as one bin holds that
        // of the noise in its width: the noise in 9 kHz is that of 9 kHz of bins
        stats_.cnr_db = 10 * std::log10(std::max(1e-12, carrier_p_ / (noise_p_ * 9000.0 / bin)));
        stats_.sideband_db = 10 * std::log10(std::max(1e-12, side_p_ / (noise_p_ * 2 * (hi - lo + 1))));
    }
    stats_.offset_hz = peak * bin;
    if (stats_.carrier)
        stats_.carrier = stats_.cnr_db >= kCarrierOffDb && stats_.sideband_db >= kSidebandOffDb;
    else
        stats_.carrier = stats_.cnr_db >= kCarrierDb && stats_.sideband_db >= kSidebandDb;
}

void AmDemod::narrow(const cf* z, size_t n) {
    for (size_t i = 0; i < n; i++) {
        const double env = std::abs(z[i]);
        // the carrier: the mean of the envelope over a quarter of a second, fast at first
        const double k = chan_n_ < 4000 ? 1.0 / static_cast<double>(chan_n_ + 1) : 1.0 / 4000.0;
        mean_ += k * (env - mean_);
        chan_n_++;
        // the modulation: 1 is full
        audio_.push_back(mean_ > 0 ? static_cast<float>(std::max(-2.0, std::min(2.0, env / mean_ - 1))) : 0.0f);
    }
    // 16 to 48 kHz: three samples for each
    pcm_.clear();
    size_t pos = 0;
    for (; pos + static_cast<size_t>(taps4_len_) <= audio_.size(); pos++) {
        for (int p = 0; p < 3; p++) {
            const double v = dotProduct(audio_.data() + pos, taps4_.data() + static_cast<size_t>(p * taps4_len_), taps4_len_);
            // full modulation to half of full scale
            pcm_.push_back(static_cast<int16_t>(std::max(-32768.0, std::min(32767.0, std::floor(v * 0.5 * 32767.0 + 0.5)))));
        }
    }
    audio_.erase(audio_.begin(), audio_.begin() + static_cast<std::ptrdiff_t>(pos));
    stats_.audio_frames += pcm_.size();
    if (audio_cb_ && !pcm_.empty()) audio_cb_(pcm_.data(), pcm_.size());
}

}  // namespace air
}  // namespace tvhair
