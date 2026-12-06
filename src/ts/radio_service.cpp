// What FM and AM have in common: a station as the one radio service of a
// transport stream
//
// SPDX-License-Identifier: GPL-3.0-or-later
#include "radio_service.hpp"

#include "../util/logging.h"

#include <algorithm>
#include <cmath>

namespace tvhair {

namespace {
constexpr uint16_t kPmtPid = 0x0100, kAudioPid = 0x1000;

const char* nameOf(AudioEncoder::Codec c) {
    return c == AudioEncoder::Codec::Mp2 ? "MP2" : "AAC";
}
} // namespace

bool radioAudioAvailable() {
    return AudioEncoder::available(AudioEncoder::Codec::Mp2) || AudioEncoder::available(AudioEncoder::Codec::AacLc);
}

std::unique_ptr<AudioEncoder> radioEncoder(const char* what, AudioEncoder::Codec codec, const RadioAudio& audio,
                                           AudioEncoder::Output out, bool& aac) {
    AudioEncoder::Codec use = codec;
    if (!AudioEncoder::available(use)) {
        use = use == AudioEncoder::Codec::Mp2 ? AudioEncoder::Codec::AacLc : AudioEncoder::Codec::Mp2;
        LOG_WARN(TRANSCODE, what << ": libavcodec has no " << nameOf(codec) << " encoder, the other is used");
    }
    aac = use == AudioEncoder::Codec::AacLc;
    auto enc = std::make_unique<AudioEncoder>(use, audio.rate, audio.channels, aac ? audio.aac_kbps : audio.mp2_kbps,
                                              std::move(out));
    if (!enc->ok()) {
        LOG_WARN(TRANSCODE, what << ": no audio encoder, the station is not put out");
        return nullptr;
    }
    return enc;
}

TsService radioService(uint16_t sid, const std::string& name, const RadioAudio& audio, bool aac, uint16_t rds_pid) {
    TsService svc{};
    svc.sid = sid;
    svc.pmt_pid = kPmtPid;
    svc.audio_pid = kAudioPid;
    svc.rds_pid = rds_pid;
    svc.name = name;
    svc.dabplus = aac;      // AAC in ADTS, else MPEG audio
    svc.sample_rate = audio.rate;
    svc.bitrate = aac ? audio.aac_kbps : audio.mp2_kbps;
    if (aac) {
        svc.aac_profile = AAC_PROFILE_LC_L2;
        svc.aac_type = audio.aac_type;
    }
    return svc;
}

AudioLine::AudioLine(int in_rate, int out_rate, int channels)
    : in_rate_(in_rate), out_rate_(out_rate), channels_(channels),
      fade_(static_cast<size_t>(std::lround(kFadeSeconds * out_rate))), fade_in_(fade_) {}

void AudioLine::start(Output out) {
    out_ = std::move(out);
}

void AudioLine::audio(const int16_t* pcm, size_t frames) {
    const uint64_t first = epoch_out_;
    epoch_out_ += frames;
    if (!out_ || frames == 0) return;
    if (!anchored_) {
        // its first frame here is that frame of the demodulator
        anchored_ = true;
        epoch_pcm_ = static_cast<int64_t>(pcm_) - static_cast<int64_t>(first);
    }
    const size_t ch = static_cast<size_t>(channels_);
    const size_t at = held_.size();
    held_.insert(held_.end(), pcm, pcm + frames * ch);
    // after a gap: faded in
    for (size_t f = 0; f < frames && fade_in_ < fade_; f++, fade_in_++) {
        const double g = 0.5 - 0.5 * std::cos(M_PI * static_cast<double>(fade_in_ + 1) / static_cast<double>(fade_));
        for (size_t c = 0; c < ch; c++) {
            int16_t& v = held_[at + f * ch + c];
            v = static_cast<int16_t>(std::lround(v * g));
        }
    }
    pcm_ += frames;
    const size_t held = held_.size() / ch;
    if (held > fade_) give(held - fade_);
}

void AudioLine::gap(int64_t lost) {
    const int64_t max = static_cast<int64_t>(kMaxSilenceSeconds * in_rate_);
    const bool fill = lost >= 0 && lost <= max;
    const int64_t next = epoch_sample_ + static_cast<int64_t>(epoch_in_) + (lost > 0 ? lost : 0);
    if (out_ && anchored_) {
        // what is held back, faded out
        const size_t ch = static_cast<size_t>(channels_), held = held_.size() / ch;
        for (size_t f = 0; f < held; f++) {
            const double g = 0.5 + 0.5 * std::cos(M_PI * static_cast<double>(f + 1) / static_cast<double>(held));
            for (size_t c = 0; c < ch; c++) {
                int16_t& v = held_[f * ch + c];
                v = static_cast<int16_t>(std::lround(v * g));
            }
        }
        give(held);
        // the frame the first one of the demodulator started anew has: where
        // its first sample is on the time line of this one
        if (fill) {
            const int64_t at = epoch_pcm_ + ((next - epoch_sample_) * out_rate_ + in_rate_ / 2) / in_rate_;
            if (at > static_cast<int64_t>(pcm_)) silent(static_cast<uint64_t>(at) - pcm_);
        }
        epoch_pcm_ = static_cast<int64_t>(pcm_);
        fade_in_ = 0;
    }
    epoch_sample_ = next;
    epoch_in_ = epoch_out_ = 0;
}

void AudioLine::give(size_t frames) {
    if (frames == 0) return;
    out_(held_.data(), frames);
    held_.erase(held_.begin(), held_.begin() + static_cast<std::ptrdiff_t>(frames * static_cast<size_t>(channels_)));
}

void AudioLine::silent(uint64_t frames) {
    // in pieces of a tenth of a second
    const size_t piece = static_cast<size_t>(out_rate_ / 10 + 1);
    const std::vector<int16_t> zero(piece * static_cast<size_t>(channels_), 0);
    for (uint64_t left = frames; left > 0;) {
        const size_t n = static_cast<size_t>(std::min<uint64_t>(left, piece));
        out_(zero.data(), n);
        left -= n;
    }
    pcm_ += frames;
    silence_ += frames;
}

} // namespace tvhair
