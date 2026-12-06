// AM broadcast from the air (long, medium and short wave): from the I/Q
// samples of a stick (2.048 Msps, the station anywhere in them) to the
// audio at 48 kHz.
//
//   the station to the middle, low passed in three steps to 16 kHz with
//     4.4 kHz to each side of the carrier (the next station is 5 kHz away
//     on short wave, 9 or 10 kHz on medium wave)
//   the envelope, by its mean (the carrier): the audio, at the same volume
//     however strong the station is and while it fades
//
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "dsp.hpp"

#include <cstdint>
#include <functional>
#include <vector>

namespace tvhair {
namespace air {

class AmDemod {
public:
    static constexpr double kInputRate = 2048000.0;
    static constexpr int kAudioRate = 48000;

    struct Stats {
        bool carrier = false;       // a station is there
        // the carrier over the noise in 9 kHz (the noise from 6 to 28 kHz
        // to each side, the median of it: other stations there do not count)
        double cnr_db = 0;
        // what is 0.1 to 4.5 kHz to each side of the carrier over the noise
        // in the same width: the audio of the station
        double sideband_db = 0;
        double offset_hz = 0;       // the carrier against where it was looked for
        double level = 0;           // RMS of the samples of the station, of full scale
        uint64_t samples = 0;
        uint64_t audio_frames = 0;
    };

    // 48 kHz, one channel
    using AudioCallback = std::function<void(const int16_t* mono, size_t frames)>;

    AmDemod();
    void setAudioCallback(AudioCallback cb) { audio_cb_ = std::move(cb); }
    // where the station is against the middle of the samples
    void setOffset(double hz);
    // a start: nothing is known of the station
    void reset();
    // samples were lost before the ones that come next: what waits for
    // more goes, what was learnt of the station stays
    void lost();

    // unsigned 8-bit I/Q pairs
    void feedCu8(const uint8_t* iq, size_t bytes);

    const Stats& stats() const { return stats_; }

private:
    void narrow(const cf* z, size_t n);
    void measure();

    AudioCallback audio_cb_;
    Stats stats_;

    Mixer mixer_;                           // to the middle
    // low passes: of 4 samples one twice (to 128 kHz), then of 8 one
    std::vector<float> taps1_, taps2_, taps3_;
    std::vector<float> in1_, in2_, in3_;    // complex samples that wait, real and imaginary in turn
    std::vector<cf> wide_, chan_;
    // the spectrum at 128 kHz, for the carrier and the noise
    Fft fft_;
    std::vector<cf> spec_;
    std::vector<float> window_, power_;
    size_t spec_fill_ = 0;
    double carrier_p_ = 0, side_p_ = 0, noise_p_ = 0;
    int measures_ = 0;
    // the audio
    double mean_ = 0;                       // of the envelope: the carrier
    uint64_t chan_n_ = 0;
    std::vector<float> taps4_;              // 16 to 48 kHz, by phase
    int taps4_len_ = 0;
    std::vector<float> audio_;
    std::vector<int16_t> pcm_;
};

}  // namespace air
}  // namespace tvhair
