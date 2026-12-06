// FM broadcast from the air: the demodulator.
//
// SPDX-License-Identifier: GPL-3.0-or-later
#include "fm.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#if defined(__SSE2__)
#include <emmintrin.h>
#endif

namespace tvhair {
namespace air {

namespace {
constexpr double kTwoPi = 2 * M_PI;
// radians per sample of the multiplex for a deviation in Hz
constexpr double kRadPerHz = kTwoPi / FmDemod::kMpxRate;
constexpr double kPilotHz = 19000.0;
// the pilot counts from this deviation on, and no more below the second
constexpr double kPilotOnHz = 3500.0, kPilotOffHz = 2500.0;
// The noise is measured where the multiplex has nothing: between the audio
// (up to 15 kHz; in the stations recorded nothing of it above 16.25 kHz)
// and the pilot (19 kHz; in the spectrum of the Hann window it shows from
// 18.25 kHz on). Further up are subcarriers, whose power counted as noise
// and held the SNR of a station that has them down, whatever its signal
// (an SCA of 10 or 20 % at 37 or 31 dB): RDS at 57 kHz and RDS2 at 66.5,
// 71.25 and 76 kHz (ITU-R BS.643-4), those of the Americas (SCA, mostly at
// 67 and 92 kHz) anywhere from 53 to 99 kHz on a stereo station, on a mono
// one from 20 kHz (47 CFR 73.319(c)). ITU-R BS.450-4 allows a
// subcarrier of information between 15 and 23 kHz as well: a station that
// sends one there reads lower.
constexpr double kNoiseLowHz = 16500.0, kNoiseHighHz = 18000.0;
// A station is there from this SNR of the audio on (noise alone comes to
// 12 dB: the frequency of a sample cannot be off by more than half the
// sample rate, and noise without a carrier is as strong at every frequency
// of the multiplex), with its carrier no further off than this: beyond it
// is the edge of a station of another frequency
constexpr double kCarrierSnrDb = 30.0;
constexpr double kCarrierOffsetHz = 25000.0;

// The frequency is taken from one sample to the next, which is its mean over
// that time: a tone of the multiplex comes out lower by sin(x) / x, x = pi
// times its frequency by the sample rate. Made up for at the pilot and
// around the carrier of left - right; in the audio it is 0.03 dB at most.
double meanLoss(double hz) {
    const double x = M_PI * hz / FmDemod::kMpxRate;
    return std::sin(x) / x;
}

// The noise of the frequency so taken, of a station received with noise,
// rises with sin^2(pi f / rate): f^2 times meanLoss(f)^2. Its power from 0
// to f, but for a factor
double noiseUpTo(double hz) {
    return hz / 2 - FmDemod::kMpxRate / (4 * M_PI) * std::sin(kTwoPi * hz / FmDemod::kMpxRate);
}

}  // namespace

FmDemod::FmDemod() : fft_(false), spec_(kTu), window_(kTu) {
    // 2.048 MHz to 512 kHz: the station to +-110 kHz kept, what would fold
    // onto it (from 512 - 146 kHz on) taken away; then to 256 kHz with the
    // edge of the channel: stations 300 kHz away and more do not come through
    taps1_ = firTwice(designLowpass(36, 238e3 / kInputRate, 70));
    taps2_ = firTwice(designLowpass(64, 128e3 / 512e3, 60));
    // 256 kHz to 48 kHz, 3 of 16: the audio to 15 kHz, the pilot at 19 kHz
    // taken away. The low pass at 768 kHz, its coefficients by the phase
    // they are used in, each phase in the order of the samples.
    const int per_phase = 200;
    taps3_len_ = per_phase;
    taps3_ = polyphase(designLowpass(3 * per_phase, 17e3 / 768e3, 60, 3.0), 3);
    window_ = hannWindow(kTu);
    setDeemphasis(50e-6);
    reset();
}

void FmDemod::setOffset(double hz) {
    mixer_.setOffset(hz, kInputRate);
}

void FmDemod::setDeemphasis(double seconds) {
    deemph_ = seconds > 0 ? 1 - std::exp(-1.0 / (kAudioRate * seconds)) : 1.0;
}

void FmDemod::reset() {
    stats_ = Stats{};
    dc_ = 0;
    mpx_n_ = 0;
    pll_freq_ = pilot_i_ = 0;
    stereo_gain_ = 0;
    peak_ = 0;
    measures_ = 0;
    noise_known_ = false;
    level_sum_ = 0;
    level_n_ = 0;
    lost();
}

void FmDemod::lost() {
    // the samples that wait in the low passes, the spectrum begun and the
    // phases are of before the gap: the phase of the pilot is found again
    // by its loop, in some tens of milliseconds. What was learnt of the
    // station stays - it is there as it was: whether it is one and how it
    // is received, how far its carrier is off, the frequency of its pilot
    // and that it has one (stereo goes on, the loop has the pilot again
    // before its level is taken as gone)
    in1_.clear();
    in2_.clear();
    a_sum_.clear();
    a_diff_.clear();
    last_ = cf(1, 0);
    pll_cos_ = 1;
    pll_sin_ = 0;
    spec_fill_ = 0;
    phase3_ = 0;
    de_sum_ = de_diff_ = 0;
    mixer_.restart();
}

void FmDemod::feedCu8(const uint8_t* iq, size_t bytes) {
    const size_t n = bytes / 2;
    const size_t at = in1_.size();
    in1_.resize(at + 2 * n);
    mixer_.cu8(iq, n, in1_.data() + at);
    stats_.samples += n;
    channel();
}

void FmDemod::channel() {
    // of 4 samples one, then of 2 one
    firDecimate(in1_, taps1_, 4, in2_);
    chan_.clear();
    level_sum_ += firDecimate(in2_, taps2_, 2, chan_);
    level_n_ += chan_.size();
    if (!chan_.empty()) multiplex(chan_.data(), chan_.size());
}

void FmDemod::multiplex(const cf* z, size_t n) {
    mpx_.resize(n);
    sum_.resize(n);
    diff_.resize(n);
    // The PLL on the pilot: its phase follows that of the pilot, of which
    // the multiplex times the cosine is the error and times the sine the
    // level. 20 Hz wide for a pilot of 6.75 kHz.
    const double nominal = kTwoPi * kPilotHz / kMpxRate;
    const double nominal_cos = std::cos(nominal), nominal_sin = std::sin(nominal);
    const double kd = kRadPerHz * 6750.0 / 2;
    const double wn = kTwoPi * 20.0 / kMpxRate;
    const double alpha = 2 * 0.707 * wn / kd, beta = wn * wn / kd;
    // The frequency of the loop is held within 20 Hz of the pilot's (it is
    // 19 kHz +- 2 Hz, the clock of a stick adds 2 Hz at 100 ppm): without a
    // pilot - mono, a fade - the error is noise, and the frequency would
    // wander off by kHz, from where the loop takes seconds to catch it
    const double max_turn = kTwoPi * 20.0 / kMpxRate;
    const double pilot_loss = meanLoss(kPilotHz);
    const double on = kRadPerHz * kPilotOnHz / 2 * pilot_loss, off = kRadPerHz * kPilotOffHz / 2 * pilot_loss;
    const double diff_gain = 2 * 2 / meanLoss(2 * kPilotHz);
    // left - right comes in and goes over 10 ms when the pilot comes and
    // goes: not at once, which can be heard as a click
    const double blend = 1.0 / (0.01 * kMpxRate);
    cf last = last_;
    for (size_t i = 0; i < n; i++) {
        // the frequency: the turn from sample to sample
        const cf d = z[i] * std::conj(last);
        last = z[i];
        const double f = fastAtan2(d.imag(), d.real());
        // what stays is the carrier being off: followed fast at first
        const double k = mpx_n_ < 25600 ? 1.0 / static_cast<double>(mpx_n_ + 1) : 1.0 / 256000.0;
        dc_ += k * (f - dc_);
        mpx_n_++;
        const float m = static_cast<float>(f - dc_);
        mpx_[i] = m;
        peak_ = std::max(peak_, std::fabs(m));

        const double s = pll_sin_, c = pll_cos_;
        const double err = m * c;
        pll_freq_ = std::max(-max_turn, std::min(max_turn, pll_freq_ + beta * err));
        // the phase on by the pilot's step and what the loop adds, which is
        // small (some hundredths of a radian at most): its sine is itself,
        // its cosine 1 less half its square
        const double turn = pll_freq_ + alpha * err, turn_cos = 1 - turn * turn / 2;
        const double c1 = c * nominal_cos - s * nominal_sin, s1 = s * nominal_cos + c * nominal_sin;
        pll_cos_ = c1 * turn_cos - s1 * turn;
        pll_sin_ = s1 * turn_cos + c1 * turn;
        if ((mpx_n_ & 255) == 0) {
            const double norm = 1.0 / std::sqrt(pll_cos_ * pll_cos_ + pll_sin_ * pll_sin_);
            pll_cos_ *= norm;
            pll_sin_ *= norm;
        }
        pilot_i_ += (m * s - pilot_i_) * (1.0 / 5120.0);    // 20 ms
        if (pilot_i_ > on) stats_.stereo = true;
        else if (pilot_i_ < off) stats_.stereo = false;

        sum_[i] = m;
        // left - right on the carrier of twice the pilot: sin 2x = 2 sin x cos x
        stereo_gain_ = stats_.stereo ? std::min(1.0, stereo_gain_ + blend) : std::max(0.0, stereo_gain_ - blend);
        diff_[i] = stereo_gain_ > 0 ? static_cast<float>(stereo_gain_ * diff_gain * m * s * c) : 0.0f;

        spec_[spec_fill_] = cf(m * window_[spec_fill_], 0);
        if (++spec_fill_ == static_cast<size_t>(kTu)) {
            spec_fill_ = 0;
            measure();
        }
    }
    last_ = last;
    stats_.offset_hz = dc_ / kRadPerHz;
    stats_.pilot_khz = 2 * pilot_i_ / kRadPerHz / 1000.0 / pilot_loss;
    if (mpx_cb_) mpx_cb_(mpx_.data(), n);
    audio(sum_.data(), diff_.data(), n);
}

// every 8 ms: the noise from the spectrum of the multiplex
void FmDemod::measure() {
    fft_.run(spec_.data());
    const double bin = kMpxRate / kTu;
    const int lo = static_cast<int>(kNoiseLowHz / bin), hi = static_cast<int>(kNoiseHighHz / bin);
    double p = 0;
    for (int b = lo; b < hi; b++) p += std::norm(spec_[static_cast<size_t>(b)]);
    // the power in the band, of the multiplex as it is (both halves of the
    // spectrum; the Hann window keeps 3/8 of the power)
    p = 2 * p / (static_cast<double>(kTu) * kTu * 0.375);
    noise_ = noise_known_ ? noise_ + 0.1 * (p - noise_) : p;
    noise_known_ = true;
    // the noise of the audio, up to 15 kHz, from that of the band
    const double audio_noise = noise_ * noiseUpTo(15000.0) / (noiseUpTo(kNoiseHighHz) - noiseUpTo(kNoiseLowHz));
    const double tone = kRadPerHz * 75000.0;
    stats_.snr_db = audio_noise > 0 ? 10 * std::log10(tone * tone / 2 / audio_noise) : 0;
    stats_.carrier = stats_.snr_db >= kCarrierSnrDb && std::fabs(dc_ / kRadPerHz) <= kCarrierOffsetHz;
    if (level_n_ >= 32000) {    // an eighth of a second
        stats_.level = std::sqrt(level_sum_ / static_cast<double>(level_n_));
        level_sum_ = 0;
        level_n_ = 0;
    }
    if (++measures_ >= static_cast<int>(kMpxRate / kTu)) {    // a second
        measures_ = 0;
        stats_.deviation_khz = peak_ / kRadPerHz / 1000.0;
        peak_ = 0;
    }
}

void FmDemod::audio(const float* sum, const float* diff, size_t n) {
    a_sum_.insert(a_sum_.end(), sum, sum + n);
    a_diff_.insert(a_diff_.end(), diff, diff + n);
    pcm_.clear();
    // 75 kHz of deviation to 0.8 of full scale
    const double scale = 0.8 * 32767.0 / (kRadPerHz * 75000.0);
    size_t pos = 0;
    while (pos + static_cast<size_t>(taps3_len_) <= a_sum_.size()) {
        const float* h = taps3_.data() + static_cast<size_t>(phase3_ * taps3_len_);
        const double s = dotProduct(a_sum_.data() + pos, h, taps3_len_);
        const double d = dotProduct(a_diff_.data() + pos, h, taps3_len_);
        de_sum_ += deemph_ * (s - de_sum_);
        de_diff_ += deemph_ * (d - de_diff_);
        // what dies away (left - right after a change to mono) would stay
        // at the smallest denormal number for good, and each sample would
        // then be reckoned with denormals: so small is nothing
        if (std::fabs(de_sum_) < 1e-30) de_sum_ = 0;
        if (std::fabs(de_diff_) < 1e-30) de_diff_ = 0;
        const double l = (de_sum_ + de_diff_) * scale, r = (de_sum_ - de_diff_) * scale;
        pcm_.push_back(static_cast<int16_t>(std::max(-32768.0, std::min(32767.0, std::floor(l + 0.5)))));
        pcm_.push_back(static_cast<int16_t>(std::max(-32768.0, std::min(32767.0, std::floor(r + 0.5)))));
        // 16 thirds of a sample on
        phase3_ += 16;
        pos += static_cast<size_t>(phase3_ / 3);
        phase3_ %= 3;
    }
    a_sum_.erase(a_sum_.begin(), a_sum_.begin() + static_cast<std::ptrdiff_t>(std::min(pos, a_sum_.size())));
    a_diff_.erase(a_diff_.begin(), a_diff_.begin() + static_cast<std::ptrdiff_t>(std::min(pos, a_diff_.size())));
    stats_.audio_frames += pcm_.size() / 2;
    if (audio_cb_ && !pcm_.empty()) audio_cb_(pcm_.data(), pcm_.size() / 2);
}

}  // namespace air
}  // namespace tvhair
