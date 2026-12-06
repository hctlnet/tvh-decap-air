#pragma once

#include "../rx/am.hpp"
#include "audio_encoder.hpp"
#include "radio_service.hpp"
#include "ts_muxer.hpp"

#include <cstdint>
#include <memory>
#include <string>

namespace tvhair {

/**
 * @brief An AM station from the air as a transport stream
 *
 * The I/Q samples of a stick through the AM demodulator; the audio as
 * MPEG-1 Layer II or AAC-LC (64 kbit/s, one channel at 48 kHz) in one
 * service. AM says nothing about the station: the service is named by its
 * frequency ("AM 9570 kHz"), which in kHz is its service ID too.
 *
 * Nothing is put out until a station was there for a second; no station,
 * nothing. Samples lost before the receiver (lost()) are silence of as long
 * in the audio, its time line stays that of the samples (AudioLine).
 */
class AmStream {
public:
    struct Stats {
        air::AmDemod::Stats am;
        bool announced = false;     // the service is put out
        uint64_t silence_frames = 0;    // of the audio, for samples that were lost
    };

    AmStream();
    // the demodulator and the audio line call back into this object: no copies of it
    AmStream(const AmStream&) = delete;
    AmStream& operator=(const AmStream&) = delete;

    void setOutput(TsCallback cb) { muxer_.setOutput(std::move(cb)); }
    // the frequency of the station, and where it is in the samples against their middle
    void setStation(uint32_t frequency_hz, double offset_hz);
    void setCodec(AudioEncoder::Codec codec) { codec_ = codec; }

    void feedCu8(const uint8_t* iq, size_t bytes);
    // samples were lost before the ones that come next (-1: how many is not
    // known): the demodulator drops what waits for more and keeps what it
    // learnt of the station, the audio has silence for as long
    void lost(int64_t samples);

    Stats stats() const;

private:
    void onAudio(const int16_t* pcm, size_t frames);
    void announce();

    air::AmDemod am_;
    TsMuxer muxer_;
    std::unique_ptr<AudioEncoder> enc_;
    AudioLine line_{static_cast<int>(air::AmDemod::kInputRate), air::AmDemod::kAudioRate, 1};
    AudioEncoder::Codec codec_ = AudioEncoder::Codec::Mp2;
    uint32_t frequency_ = 0;
    uint64_t carrier_frames_ = 0;       // audio with a station there, in a row
    bool announced_ = false;
    bool no_encoder_ = false;           // it did not open: not tried again
    uint16_t sid_ = 0;
};

} // namespace tvhair
