// An FM station from the air as a transport stream

#include "fm_stream.hpp"

#include "../util/logging.h"
#include "charsets.hpp"

#include <cstdio>

namespace tvhair {

namespace {
// stereo: Layer II at 256 kbit/s, AAC at 192
constexpr RadioAudio kAudio = {air::FmDemod::kAudioRate, 2, 256, 192, 0x03};
constexpr uint16_t kRdsPid = 0x1100;

// a text of RDS (in its character set, the G0 code table) as UTF-8, each
// byte one character of the result: the tags of RadioText Plus count them
std::string rdsTextAsIs(const std::string& raw) {
    return rdsToUtf8(reinterpret_cast<const uint8_t*>(raw.data()), raw.size());
}

// the same without the spaces around it
std::string rdsText(const std::string& raw) {
    const std::string out = rdsTextAsIs(raw);
    const size_t a = out.find_first_not_of(' ');
    if (a == std::string::npos) return "";
    return out.substr(a, out.find_last_not_of(' ') - a + 1);
}

// "FM 88.8", "FM 100.05"
std::string frequencyName(uint32_t hz) {
    char buf[32];
    const unsigned khz10 = (hz + 5000) / 10000;
    if (khz10 % 10)
        std::snprintf(buf, sizeof(buf), "FM %u.%02u", khz10 / 100, khz10 % 100);
    else
        std::snprintf(buf, sizeof(buf), "FM %u.%u", khz10 / 100, khz10 % 100 / 10);
    return buf;
}
} // namespace

uint16_t fmServiceId(uint32_t frequency_hz) {
    return static_cast<uint16_t>((frequency_hz + 5000) / 10000);
}

std::string fmServiceName(const air::RdsDecoder::Info& info) {
    if (!info.long_ps.empty()) return info.long_ps;
    return rdsText(info.ps_static);
}

FmStream::FmStream() {
    fm_.setMpxCallback([this](const float* mpx, size_t n) { rds_.feedMpx(mpx, n); });
    fm_.setAudioCallback([this](const int16_t* pcm, size_t frames) { onAudio(pcm, frames); });
}

void FmStream::setStation(uint32_t frequency_hz, double offset_hz, double deemphasis) {
    frequency_ = frequency_hz;
    sid_ = fmServiceId(frequency_hz);
    fm_.setOffset(offset_hz);
    fm_.setDeemphasis(deemphasis);
}

void FmStream::feedCu8(const uint8_t* iq, size_t bytes) {
    line_.input(bytes / 2);
    fm_.feedCu8(iq, bytes);
}

void FmStream::lost(int64_t samples) {
    fm_.lost();
    rds_.lost();
    line_.gap(samples);
}

FmStream::Stats FmStream::stats() const {
    Stats s;
    s.fm = fm_.stats();
    s.rds = rds_.stats();
    s.pi = rds_.info().pi;
    s.announced = announced_;
    s.silence_frames = line_.silence();
    return s;
}

void FmStream::announce() {
    bool aac = false;
    enc_ = radioEncoder("FM", codec_, kAudio,
                        [this](const uint8_t* frame, size_t len, int64_t pts) { muxer_.feedAudioFrame(sid_, frame, len, pts); }, aac);
    if (!enc_) {
        // (said once: an encoder that does not open does not with the next block either)
        no_encoder_ = true;
        return;
    }
    // the name RDS gives, when it came already; else none (and no SDT) until it comes
    name_ = fmServiceName(rds_.info());
    muxer_.setStream(sid_, "FM");
    muxer_.addService(radioService(sid_, name_, kAudio, aac, kRdsPid));
    announced_ = true;
    line_.start([this](const int16_t* pcm, size_t frames) { enc_->feed(pcm, frames, 2); });
    if (name_.empty())
        LOG_INFO(TRANSCODE, "FM: " << frequencyName(frequency_) << " MHz is service " << sid_ << ", not named yet");
    else
        LOG_INFO(TRANSCODE, "FM: " << frequencyName(frequency_) << " MHz is \"" << name_ << "\", service " << sid_);
}

void FmStream::onAudio(const int16_t* pcm, size_t frames) {
    const air::RdsDecoder::Info& info = rds_.info();
    if (!announced_) {
        // put out as soon as the station is there: what it is (the ids)
        // does not wait for RDS, its name (the SDT) comes when RDS gives one
        if (!no_encoder_ && fm_.stats().carrier) announce();
    }
    // (dropped before)
    line_.audio(pcm, frames);
    if (!announced_) return;
    if (info.changes == rds_changes_ || info.pi < 0) return;
    rds_changes_ = info.changes;
    if (info.pi != told_pi_) {
        // told, not used: the service is the frequency's
        told_pi_ = info.pi;
        char pi[8];
        std::snprintf(pi, sizeof(pi), "%04X", static_cast<unsigned>(info.pi) & 0xFFFF);
        LOG_INFO(TRANSCODE, "FM: " << frequencyName(frequency_) << " MHz has RDS, programme identification " << pi);
    }

    // the radio text as it is sent (the tags of RadioText Plus count its
    // characters), the programme type and its name
    const std::string text = rdsTextAsIs(info.text);
    muxer_.setRadioText(sid_, text);
    std::vector<std::array<uint8_t, 3>> tags;   // (may be empty: the station has withdrawn them)
    for (const auto& t : info.tags) tags.push_back({t.type, t.start, t.length_minus_1});
    muxer_.setRadioTextPlus(sid_, text, tags, info.item_toggle, info.item_running);
    muxer_.setProgrammeType(sid_, info.pty, info.ptyn);
    // the name, when RDS gives one or another one: the first SDT, or a new
    // version of it, has it (a name sent in turns whose words are on for a
    // reading or two is none: the name stays, or the station has none; a
    // word that stays three readings is a name, and so is the long name
    // that comes after the PS named the station)
    const std::string name = fmServiceName(info);
    if (!name.empty() && name != name_) {
        // (the first name is information; each one after it is for
        // debugging - a name sent in turns renames the station every few
        // seconds)
        const bool first = name_.empty();
        name_ = name;
        muxer_.updateServiceLabel(sid_, name_);
        if (first)
            LOG_INFO(TRANSCODE, "FM: " << frequencyName(frequency_) << " MHz is now \"" << name_ << "\"");
        else
            LOG_DEBUG(TRANSCODE, "FM: " << frequencyName(frequency_) << " MHz is now \"" << name_ << "\"");
    }
}

} // namespace tvhair
