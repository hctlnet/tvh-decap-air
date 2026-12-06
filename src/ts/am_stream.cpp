// An AM station from the air as a transport stream

#include "am_stream.hpp"

#include "../util/logging.h"

#include <cstdio>

namespace tvhair {

namespace {
// one channel at 64 kbit/s
constexpr RadioAudio kAudio = {air::AmDemod::kAudioRate, 1, 64, 64, 0x01};
// a station is put out when it was there this long (seconds)
constexpr double kStationSeconds = 1.0;

// "AM 9570 kHz"
std::string frequencyName(uint32_t hz) {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "AM %u kHz", (hz + 500) / 1000);
    return buf;
}
} // namespace

AmStream::AmStream() {
    am_.setAudioCallback([this](const int16_t* pcm, size_t frames) { onAudio(pcm, frames); });
}

void AmStream::setStation(uint32_t frequency_hz, double offset_hz) {
    frequency_ = frequency_hz;
    am_.setOffset(offset_hz);
}

void AmStream::feedCu8(const uint8_t* iq, size_t bytes) {
    line_.input(bytes / 2);
    am_.feedCu8(iq, bytes);
}

void AmStream::lost(int64_t samples) {
    // (the station is there as it was: the demodulator keeps what it learnt
    // of it, and the second of carrier it is waited for goes on)
    am_.lost();
    line_.gap(samples);
}

AmStream::Stats AmStream::stats() const {
    Stats s;
    s.am = am_.stats();
    s.announced = announced_;
    s.silence_frames = line_.silence();
    return s;
}

void AmStream::announce() {
    bool aac = false;
    enc_ = radioEncoder("AM", codec_, kAudio,
                        [this](const uint8_t* frame, size_t len, int64_t pts) { muxer_.feedAudioFrame(sid_, frame, len, pts); }, aac);
    if (!enc_) {
        // (said once: an encoder that does not open does not a second later either)
        no_encoder_ = true;
        return;
    }
    const std::string name = frequencyName(frequency_);
    sid_ = static_cast<uint16_t>((frequency_ + 500) / 1000);
    muxer_.setStream(sid_, "AM");
    muxer_.addService(radioService(sid_, name, kAudio, aac, 0));
    announced_ = true;
    line_.start([this](const int16_t* pcm, size_t frames) { enc_->feed(pcm, frames, 1); });
    LOG_INFO(TRANSCODE, "AM: a station at " << (frequency_ + 500) / 1000 << " kHz, service " << sid_);
}

void AmStream::onAudio(const int16_t* pcm, size_t frames) {
    if (!announced_ && !no_encoder_) {
        if (!am_.stats().carrier) {
            carrier_frames_ = 0;
        } else {
            carrier_frames_ += frames;
            if (static_cast<double>(carrier_frames_) / air::AmDemod::kAudioRate >= kStationSeconds) announce();
        }
    }
    // (dropped before)
    line_.audio(pcm, frames);
}

} // namespace tvhair
