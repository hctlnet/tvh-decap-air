// Audio samples to AAC-LC in ADTS or to MPEG-1 Layer II (libavcodec)

#include "audio_encoder.hpp"
#include "../util/logging.h"

#ifdef AIR_WITH_AVCODEC
extern "C" {
#include <libavcodec/avcodec.h>
#include <libavcodec/version.h>
#include <libavutil/channel_layout.h>
#include <libavutil/mathematics.h>
}
#include <algorithm>
#include <array>
#include <vector>
#endif

namespace tvhair {

#ifdef AIR_WITH_AVCODEC

namespace {
// sampling frequency index of a rate (ISO/IEC 14496-3)
int sfiOf(int rate) {
    static const int rates[] = {96000, 88200, 64000, 48000, 44100, 32000, 24000,
                                22050, 16000, 12000, 11025, 8000, 7350};
    for (int i = 0; i < 13; i++)
        if (rates[i] == rate) return i;
    return 3;
}
} // namespace

struct AudioEncoder::Impl {
    Codec codec = Codec::AacLc;
    Output out;
    AVCodecContext* enc = nullptr;
    AVFrame* frame = nullptr;
    AVPacket* pkt = nullptr;
    int rate = 0;
    int channels = 0;
    bool open = false;
    int64_t next_pts = 0;                   // sample number of the next sample into the encoder
    std::vector<std::vector<float>> fifo;   // per channel, waiting for a frame
    std::array<uint8_t, 8192> adts{};

    ~Impl() {
        if (enc) avcodec_free_context(&enc);
        av_frame_free(&frame);
        av_packet_free(&pkt);
    }
    void encodeReady();
    void emit();
};

AudioEncoder::AudioEncoder(Codec which, int rate, int channels, int kbps, Output out) : impl_(std::make_unique<Impl>()) {
    Impl& m = *impl_;
    m.codec = which;
    m.out = std::move(out);
    m.rate = rate;
    m.channels = channels;
    const bool aac = which == Codec::AacLc;
    const AVCodec* codec = avcodec_find_encoder(aac ? AV_CODEC_ID_AAC : AV_CODEC_ID_MP2);
    if (!codec || !(m.enc = avcodec_alloc_context3(codec))) {
        LOG_WARN(TRANSCODE, "no " << (aac ? "AAC" : "MP2") << " encoder in libavcodec");
        return;
    }
    // AAC takes float samples, each channel by itself; Layer II 16-bit ones, the channels in turn
    m.enc->sample_fmt = aac ? AV_SAMPLE_FMT_FLTP : AV_SAMPLE_FMT_S16;
    m.enc->sample_rate = rate;
    av_channel_layout_default(&m.enc->ch_layout, channels);
    m.enc->bit_rate = kbps * 1000;
    if (aac) {
#ifdef AV_PROFILE_AAC_LOW
        m.enc->profile = AV_PROFILE_AAC_LOW;
#else
        m.enc->profile = FF_PROFILE_AAC_LOW;
#endif
    }
    m.enc->time_base = AVRational{1, rate};
    m.enc->thread_count = 1;
    if (avcodec_open2(m.enc, codec, nullptr) < 0 || m.enc->frame_size <= 0) {
        LOG_WARN(TRANSCODE, "the " << (aac ? "AAC" : "MP2") << " encoder does not open");
        return;
    }
    m.frame = av_frame_alloc();
    m.pkt = av_packet_alloc();
    if (!m.frame || !m.pkt) return;
    m.frame->format = m.enc->sample_fmt;
    m.frame->sample_rate = rate;
    m.frame->nb_samples = m.enc->frame_size;
    av_channel_layout_copy(&m.frame->ch_layout, &m.enc->ch_layout);
    if (av_frame_get_buffer(m.frame, 0) < 0) return;
    m.fifo.assign(static_cast<size_t>(channels), {});
    m.open = true;
}

AudioEncoder::~AudioEncoder() = default;

bool AudioEncoder::ok() const {
    return impl_->open;
}

void AudioEncoder::feed(const int16_t* pcm, size_t frames, int ch) {
    Impl& m = *impl_;
    if (!m.open || ch <= 0) return;
    for (int c = 0; c < m.channels; c++) {
        auto& f = m.fifo[static_cast<size_t>(c)];
        size_t at = f.size();
        f.resize(at + frames);
        for (size_t i = 0; i < frames; i++)
            f[at + i] = pcm[i * static_cast<size_t>(ch) + static_cast<size_t>(std::min(c, ch - 1))] / 32768.0f;
    }
    m.encodeReady();
}

// a frame of the encoder for each frame_size samples there are
void AudioEncoder::Impl::encodeReady() {
    size_t fs = static_cast<size_t>(enc->frame_size);
    while (!fifo.empty() && fifo[0].size() >= fs) {
        if (av_frame_make_writable(frame) < 0) return;
        for (int c = 0; c < channels; c++) {
            auto& f = fifo[static_cast<size_t>(c)];
            if (codec == Codec::AacLc) {
                std::copy(f.begin(), f.begin() + static_cast<std::ptrdiff_t>(fs), reinterpret_cast<float*>(frame->data[c]));
            } else {
                int16_t* out16 = reinterpret_cast<int16_t*>(frame->data[0]) + c;
                for (size_t i = 0; i < fs; i++) {
                    const float v = std::max(-32768.0f, std::min(32767.0f, f[i] * 32768.0f));
                    out16[i * static_cast<size_t>(channels)] = static_cast<int16_t>(v < 0 ? v - 0.5f : v + 0.5f);
                }
            }
            f.erase(f.begin(), f.begin() + static_cast<std::ptrdiff_t>(fs));
        }
        frame->pts = next_pts;
        next_pts += static_cast<int64_t>(fs);
        if (avcodec_send_frame(enc, frame) < 0) return;
        while (avcodec_receive_packet(enc, pkt) == 0) {
            emit();
            av_packet_unref(pkt);
        }
    }
}

// an encoded frame, AAC with its ADTS header
void AudioEncoder::Impl::emit() {
    if (codec != Codec::AacLc) {
        if (pkt->size > 0) out(pkt->data, static_cast<size_t>(pkt->size), 90000 + av_rescale(pkt->pts, 90000, rate));
        return;
    }
    size_t len = static_cast<size_t>(pkt->size) + 7;
    if (pkt->size <= 0 || len > adts.size() || len > 0x1fff) return;
    int sfi = sfiOf(rate);
    adts[0] = 0xff;
    adts[1] = 0xf1;                                 // MPEG-4, no CRC
    adts[2] = static_cast<uint8_t>((1 << 6) | (sfi << 2) | ((channels >> 2) & 1));   // AAC LC
    adts[3] = static_cast<uint8_t>(((channels & 3) << 6) | ((len >> 11) & 3));
    adts[4] = (len >> 3) & 0xff;
    adts[5] = static_cast<uint8_t>(((len & 7) << 5) | 0x1f);
    adts[6] = 0xfc;
    std::copy(pkt->data, pkt->data + pkt->size, adts.begin() + 7);
    out(adts.data(), len, 90000 + av_rescale(pkt->pts, 90000, rate));
}

bool AudioEncoder::available(Codec codec) {
    // The program this is linked into may bring a libavcodec of its own (a
    // bundled FFmpeg): another major version than the headers this was
    // built with has other structures, and using it would write past them.
    static const bool same = [] {
        unsigned linked = avcodec_version() >> 16;
        if (linked != LIBAVCODEC_VERSION_MAJOR) {
            LOG_ERROR(TRANSCODE, "libavcodec " << linked << " is linked, the library was built with "
                      << LIBAVCODEC_VERSION_MAJOR << ": no audio encoder");
            return false;
        }
        return true;
    }();
    static const bool aac = [] {
        if (same && !avcodec_find_encoder(AV_CODEC_ID_AAC)) {
            LOG_ERROR(TRANSCODE, "the libavcodec that is linked has no AAC encoder");
            return false;
        }
        return same;
    }();
    static const bool mp2 = same && avcodec_find_encoder(AV_CODEC_ID_MP2) != nullptr;
    return codec == Codec::AacLc ? aac : mp2;
}

#else  // without libavcodec

struct AudioEncoder::Impl {};

AudioEncoder::AudioEncoder(Codec, int, int, int, Output) {}
AudioEncoder::~AudioEncoder() = default;
bool AudioEncoder::ok() const { return false; }
void AudioEncoder::feed(const int16_t*, size_t, int) {}
bool AudioEncoder::available(Codec) { return false; }

#endif

} // namespace tvhair
