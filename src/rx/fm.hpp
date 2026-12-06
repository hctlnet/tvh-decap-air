// FM broadcast from the air: from the I/Q samples of a stick (2.048 Msps,
// the station anywhere in them) to the audio at 48 kHz, mono or stereo, and
// the multiplex signal for the RDS decoder.
//
//   the station to the middle, low pass, a sample of 8 kept: 256 kHz
//   the frequency of each sample against the one before: the multiplex
//     0 .. 15 kHz left + right, 19 kHz pilot, 23 .. 53 kHz left - right on
//     the suppressed carrier of twice the pilot, 57 kHz RDS
//   a PLL on the pilot gives the carrier of left - right
//   both low passed to 15 kHz at 48 kHz, de-emphasis, left and right
//
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "dsp.hpp"

#include <cstdint>
#include <functional>
#include <vector>

namespace tvhair {
namespace air {

class FmDemod {
public:
    static constexpr double kInputRate = 2048000.0;
    static constexpr double kMpxRate = 256000.0;
    static constexpr int kAudioRate = 48000;

    struct Stats {
        bool carrier = false;       // a station is there
        bool stereo = false;        // with a pilot
        // of the audio (mono, a tone of the full deviation of 75 kHz against
        // the noise up to 15 kHz, before the de-emphasis), told from the
        // noise in the multiplex between the audio and the pilot (16.5 to
        // 18 kHz, below where subcarriers are), which rises with the
        // frequency as that of the audio does
        double snr_db = 0;
        double offset_hz = 0;       // the carrier against where it was looked for
        double pilot_khz = 0;       // the deviation the pilot makes (6.75 kHz by the book)
        double deviation_khz = 0;   // the largest of the last second
        double level = 0;           // RMS of the samples of the station, of full scale
        uint64_t samples = 0;
        uint64_t audio_frames = 0;
    };

    // 48 kHz, left and right in turn (the same for a mono station)
    using AudioCallback = std::function<void(const int16_t* stereo, size_t frames)>;
    // the multiplex at 256 kHz, as the frequency in radians per sample
    using MpxCallback = std::function<void(const float* mpx, size_t n)>;

    FmDemod();
    void setAudioCallback(AudioCallback cb) { audio_cb_ = std::move(cb); }
    void setMpxCallback(MpxCallback cb) { mpx_cb_ = std::move(cb); }
    // where the station is against the middle of the samples
    void setOffset(double hz);
    // time constant of the de-emphasis: 50e-6 (the default), 75e-6 in the Americas and South Korea
    void setDeemphasis(double seconds);
    // all of the signal dropped (the offset and the de-emphasis stay): the
    // a start: nothing is known of the station
    void reset();
    // samples were lost before the ones that come next: what waits for
    // more goes, what was learnt of the station stays
    void lost();

    // unsigned 8-bit I/Q pairs
    void feedCu8(const uint8_t* iq, size_t bytes);

    const Stats& stats() const { return stats_; }

private:
    void channel();
    void multiplex(const cf* z, size_t n);
    void audio(const float* sum, const float* diff, size_t n);
    void measure();

    AudioCallback audio_cb_;
    MpxCallback mpx_cb_;
    Stats stats_;

    Mixer mixer_;                           // to the middle
    // two low passes, of 4 samples one and of 2 one
    std::vector<float> taps1_, taps2_;      // each coefficient twice: for the real and the imaginary part
    std::vector<float> in1_, in2_;          // complex samples that wait, real and imaginary in turn
    std::vector<cf> chan_;
    double level_sum_ = 0;
    uint64_t level_n_ = 0;

    // the multiplex
    cf last_{1, 0};
    double dc_ = 0;
    uint64_t mpx_n_ = 0;
    std::vector<float> mpx_, sum_, diff_;
    double pll_cos_ = 1, pll_sin_ = 0;      // of the phase of the pilot
    double pll_freq_ = 0, pilot_i_ = 0;
    double stereo_gain_ = 0;                // of left - right: goes to 1 and to 0 over 10 ms
    float peak_ = 0;
    int measures_ = 0;
    // its spectrum, for the noise
    Fft fft_;
    std::vector<cf> spec_;
    std::vector<float> window_;
    size_t spec_fill_ = 0;
    double noise_ = 0;
    bool noise_known_ = false;

    // the audio: 3 samples of 16
    std::vector<float> taps3_;              // by phase
    int taps3_len_ = 0;
    std::vector<float> a_sum_, a_diff_;
    int phase3_ = 0;
    double deemph_ = 0, de_sum_ = 0, de_diff_ = 0;
    std::vector<int16_t> pcm_;
};

}  // namespace air
}  // namespace tvhair
