#pragma once

#include "../rx/fm.hpp"
#include "../rx/rds.hpp"
#include "audio_encoder.hpp"
#include "radio_service.hpp"
#include "ts_muxer.hpp"

#include <cstdint>
#include <memory>
#include <string>

namespace tvhair {

/**
 * @brief An FM station from the air as a transport stream
 *
 * The I/Q samples of a stick through the FM demodulator and the RDS
 * decoder; the audio as MPEG-1 Layer II (256 kbit/s) or AAC-LC
 * (192 kbit/s), stereo at 48 kHz, in one service. Its service ID, and the
 * IDs of its TS and network, are the frequency in 10 kHz (fmServiceId): the
 * same at each start, whatever RDS says and how soon. The programme
 * identification is told in the log (as information), not used.
 *
 * The service is put out as soon as the demodulator finds the station: its
 * PAT, PMT and audio, without a name and so without an SDT. RDS names it
 * (fmServiceName): by its long name (group 15A) where it sends one, else by
 * its name (PS) once that came whole three times in a row. The first name
 * goes out in the first SDT, each new one in a new version of it, which a
 * host takes over. So a station with a long name is named by its PS first
 * and by the long name when that has come whole (it takes longer), and a
 * name sent in turns (a dynamic PS) names nothing only where each of its
 * words is on for a reading or two: a word that stays for three readings
 * is a name, and renames the service each time it comes. Both are meant:
 * names change by a new SDT, a host stores the one it has when it stops.
 * A station that RDS never names has no SDT (a host names it as it names a
 * service it has no name of). The radio text goes out as
 * RDS RadioText as that of a DAB service does, with RadioText Plus, the
 * programme type and its name.
 *
 * No station, nothing.
 */
class FmStream {
public:
    struct Stats {
        air::FmDemod::Stats fm;
        air::RdsDecoder::Stats rds;
        int pi = -1;
        bool announced = false;     // the service is put out
        uint64_t silence_frames = 0;    // of the audio, for samples that were lost
    };

    FmStream();
    // the demodulator and the audio line call back into this object: no copies of it
    FmStream(const FmStream&) = delete;
    FmStream& operator=(const FmStream&) = delete;

    void setOutput(TsCallback cb) { muxer_.setOutput(std::move(cb)); }
    // the frequency of the station (its IDs), where it is in the samples
    // against their middle, the de-emphasis in seconds
    void setStation(uint32_t frequency_hz, double offset_hz, double deemphasis);
    // Layer II (the default: a third of the time AAC takes to encode) or
    // AAC-LC; the other one where libavcodec does not have its encoder
    void setCodec(AudioEncoder::Codec codec) { codec_ = codec; }

    void feedCu8(const uint8_t* iq, size_t bytes);
    // samples were lost before the ones that come next (-1: how many is not
    // known): the demodulator and RDS drop what waits for more and keep what
    // they learnt of the station, and the audio has silence for as long
    // (AudioLine)
    void lost(int64_t samples);

    Stats stats() const;
    // the name of the service, "" until RDS names it
    const std::string& name() const { return name_; }
    // the service ID, from setStation() on
    uint16_t sid() const { return sid_; }

private:
    void onAudio(const int16_t* pcm, size_t frames);
    void announce();

    air::FmDemod fm_;
    air::RdsDecoder rds_;
    TsMuxer muxer_;
    std::unique_ptr<AudioEncoder> enc_;
    AudioLine line_{static_cast<int>(air::FmDemod::kInputRate), air::FmDemod::kAudioRate, 2};
    AudioEncoder::Codec codec_ = AudioEncoder::Codec::Mp2;
    uint32_t frequency_ = 0;
    bool announced_ = false;
    bool no_encoder_ = false;           // it did not open: not tried again with every block of audio
    uint16_t sid_ = 0;
    std::string name_;
    unsigned rds_changes_ = 0;      // of the RDS data that was passed on
    int told_pi_ = -1;              // the programme identification that was logged
};

// The service ID of an FM station (and the ID of its TS and network): its
// frequency in 10 kHz, 9840 for 98.4 MHz
uint16_t fmServiceId(uint32_t frequency_hz);

// What RDS names a station, as UTF-8; "" while it names nothing: the long
// name where it came, else the name that stays (Info::ps_static) without the
// spaces around it
std::string fmServiceName(const air::RdsDecoder::Info& info);

} // namespace tvhair
