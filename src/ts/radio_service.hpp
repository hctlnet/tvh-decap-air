// What FM and AM have in common: a station as the one radio service of a
// transport stream, its audio by libavcodec
//
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "audio_encoder.hpp"
#include "ts_tables.hpp"

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace tvhair {

// the audio of a station can be put out: libavcodec has one of the encoders
bool radioAudioAvailable();

// the audio of a kind of station
struct RadioAudio {
    int rate;
    int channels;
    int mp2_kbps, aac_kbps;
    uint8_t aac_type;           // AAC_type (EN 300 468): 0x01 one channel, 0x03 stereo
};

// The encoder of a station ("FM", "AM" says what): the codec asked for, the
// other one where libavcodec has not that one; null (and said) when it does
// not open. aac: which one it is
std::unique_ptr<AudioEncoder> radioEncoder(const char* what, AudioEncoder::Codec codec, const RadioAudio& audio,
                                           AudioEncoder::Output out, bool& aac);

// The service of a station: its PMT on PID 0x100, the audio on 0x1000, the
// RDS data on rds_pid (0: none)
TsService radioService(uint16_t sid, const std::string& name, const RadioAudio& audio, bool aac, uint16_t rds_pid);

/**
 * @brief The audio of a station on its way to the encoder, on the time line
 *        of the samples of the receiver it is made of
 *
 * Samples lost before the receiver (the host says how many) become silence
 * of as long; the demodulator starts anew after them. What it had of before
 * the gap and what it takes to give audio again is silence too: after the
 * gap the audio is where the samples it is made of say, as if nothing had
 * been lost. The audio before the gap is faded out and the audio after it in
 * (kFadeSeconds), so that no click is heard: the line holds that much back.
 * A gap longer than kMaxSilenceSeconds, or one whose length is not known,
 * gets no silence: the audio starts anew where it is.
 */
class AudioLine {
public:
    static constexpr double kFadeSeconds = 0.005;
    static constexpr double kMaxSilenceSeconds = 5.0;
    using Output = std::function<void(const int16_t* pcm, size_t frames)>;

    // the rate of the samples of the receiver, and of its audio
    AudioLine(int in_rate, int out_rate, int channels);

    // the audio goes out from the next audio() on; before, it is dropped
    void start(Output out);
    // samples given to the demodulator, and the audio it made
    void input(uint64_t samples) { epoch_in_ += samples; }
    void audio(const int16_t* pcm, size_t frames);
    // samples lost before the ones that come next; -1: how many is not
    // known. The demodulator is started anew before them
    void gap(int64_t lost);

    // frames of audio into the line since start(): the silence too, and
    // the frames it holds back
    uint64_t frames() const { return pcm_; }
    uint64_t silence() const { return silence_; }

private:
    void give(size_t frames);
    void silent(uint64_t frames);

    const int in_rate_, out_rate_, channels_;
    const size_t fade_;                 // frames
    Output out_;
    bool anchored_ = false;
    // since the demodulator started (anew): the samples given to it, the
    // frames it gave; the number of its first sample, and in the line the
    // number its first frame has (before start(): where it would be)
    uint64_t epoch_in_ = 0, epoch_out_ = 0;
    int64_t epoch_sample_ = 0, epoch_pcm_ = 0;
    uint64_t pcm_ = 0, silence_ = 0;
    std::vector<int16_t> held_;         // frames not given yet: the last fade_
    size_t fade_in_ = 0;                // frames of the fade in done (fade_: none to do)
};

} // namespace tvhair
