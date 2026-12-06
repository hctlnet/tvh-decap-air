#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>

namespace tvhair {

/**
 * @brief Audio samples to AAC-LC in ADTS or to MPEG-1 Layer II (libavcodec)
 *
 * Frames of 1024 samples (AAC) or 1152 (Layer II); the PTS of a frame from
 * the number of its first sample. Built only with libavcodec
 * (AIR_WITH_AVCODEC); available() says so.
 */
class AudioEncoder {
public:
    enum class Codec { AacLc, Mp2 };

    // a frame (AAC: with its ADTS header) and its PTS (90 kHz)
    using Output = std::function<void(const uint8_t* frame, size_t len, int64_t pts)>;

    AudioEncoder(Codec codec, int rate, int channels, int kbps, Output out);
    ~AudioEncoder();

    AudioEncoder(const AudioEncoder&) = delete;
    AudioEncoder& operator=(const AudioEncoder&) = delete;

    // the encoder opened
    bool ok() const;

    // samples of ch channels in turn; a channel the input does not have is
    // its last. (Silence for samples that were lost is fed as such samples:
    // AudioLine)
    void feed(const int16_t* pcm, size_t frames, int ch);

    // Whether the library has it: the libavcodec that is linked is the one
    // it was built with, and has the encoder
    static bool available(Codec codec);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace tvhair
