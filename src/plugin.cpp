// The stages of the plugin: what a software defined radio receives, as
// transport streams
//
//   dab-air  IQ -> TS   the DAB ensemble of the block in the middle of the
//                       window, as ETI frames in a PID (TS NI): what makes
//                       a TS with services of it is another stage (the
//                       DAB one for TS NI, "dab-tsni pid=256")
//   fm       IQ -> TS   an FM station: a radio service with RDS
//   am       IQ -> TS   an AM station
//
// SPDX-License-Identifier: GPL-3.0-or-later
extern "C" {
#include <tvh_decap.h>
}

#include "rx/radio_scan.hpp"
#include "rx/receiver.hpp"
#include "ts/am_stream.hpp"
#include "ts/fm_stream.hpp"
#include "ts/tsni.hpp"
#include "util/logging.h"

#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <new>
#include <set>
#include <string>
#include <syslog.h>

using namespace tvhair;

namespace {

constexpr uint32_t kRate = 2048000;     // what the receivers take
constexpr uint16_t kEtiPid = 0x0100;    // of the ETI frames of dab-air

// the samples are such as the receivers take
bool samples(const decap_unit_t* u) {
    return u->iq != nullptr && u->iq->format == DECAP_IQ_CU8 && u->iq->rate == kRate && u->len >= 2;
}

// What was lost before a unit: something (the host says so, or the number
// of its first sample is not the one after the unit before), and how many
// samples - -1 when that is not known (the numbers went back)
struct Gap {
    bool any = false;
    int64_t samples = 0;
};

// The units of an instance by the numbers of their samples
struct Units {
    uint64_t taken = 0;     // units
    uint64_t gaps = 0;      // times something was lost between them: what stats() tells as lost,
                            // one each as the other stages count a gap (and "in" is in units too)
    uint64_t lost = 0;      // samples missing between them, where the numbers say
    bool started = false;
    uint64_t next = 0;      // the number the next one should have

    Gap take(const decap_unit_t* u) {
        Gap g;
        const uint64_t at = u->iq->sample;
        if (started) {
            if (at != next) {
                g.any = true;
                g.samples = at > next ? static_cast<int64_t>(at - next) : -1;
                if (at > next) lost += at - next;
            }
            if (u->flags & DECAP_UNIT_GAP) g.any = true;
            if (g.any) gaps++;
        }
        started = true;
        next = at + u->len / 2;
        taken++;
        return g;
    }
};

// A sync found again: the times it was found but the first
uint64_t resyncs(uint64_t syncs) {
    return syncs > 0 ? syncs - 1 : 0;
}

// The host of an instance is valid from its open() to its close() only: a
// host gives each chain one of its own (tvheadend one in each sub-mux, with
// the sub-mux as its context), and frees it with the chain. Each instance
// keeps the one it was opened with, and each call into the plugin makes it
// the host of its thread for the time of the call: what the receivers log
// in it goes there. They have no threads of their own.
thread_local const decap_host_t* t_host = nullptr;

struct HostScope {
    const decap_host_t* before;
    explicit HostScope(const decap_host_t* h) : before(t_host) { t_host = h; }
    ~HostScope() { t_host = before; }
    HostScope(const HostScope&) = delete;
    HostScope& operator=(const HostScope&) = delete;
};

// what the receivers log, to the host of the call with the level a host
// knows (as in syslog): errors, warnings, information - the station found,
// its programme identification, its first name - and what is for debugging,
// as each name of a station after its first one. The host decides what of
// it it shows. Without a host that logs (a tool that runs the stages) to
// stderr, as the receivers do by themselves
void logToHost(int level, const char* tag, const char* message) {
    const decap_host_t* h = t_host;
    if (h && h->log) {
        const int to = level == static_cast<int>(LogLevel::ERROR)  ? LOG_ERR
                       : level == static_cast<int>(LogLevel::WARN) ? LOG_WARNING
                       : level == static_cast<int>(LogLevel::INFO) ? 6     // (LOG_INFO and LOG_DEBUG of
                                                                   : 7;    // syslog: the macros here are others)
        h->log(h->ctx, to, "%s: %s", tag, message);
        return;
    }
    static const char* const names[] = {"ERROR", "WARN", "INFO", "DEBUG", "TRACE"};
    std::fprintf(stderr, "[%s] [%s] %s\n", level >= 0 && level <= 4 ? names[level] : "?", tag, message);
}

void put(decap_out_cb_t out, void* opaque, const uint8_t* data, size_t len) {
    decap_unit_t u{};
    u.data = data;
    u.len = len;
    if (data && len > 0) out(opaque, &u);
}

// ***************************************************************************
// dab-air
// ***************************************************************************

// What the receivers of the windows before this one counted (a counter of
// an instance never goes back)
struct DabBefore {
    uint64_t fibs = 0, fib_errors = 0, bits = 0, bit_errors = 0, syncs = 0;

    void add(const air::AirReceiver::Stats& st) {
        fibs += st.fic.fibs;
        fib_errors += st.fic.fib_errors;
        bits += st.fic.bits + st.msc_bits;
        bit_errors += st.fic.bit_errors + st.msc_bit_errors;
        syncs += st.ofdm.syncs;
    }
};

struct DabAir {
    const decap_host_t* host;
    std::unique_ptr<air::AirReceiver> rx;   // made for the window the samples are of
    uint64_t centre = 0;
    TsNiWriter ts{kEtiPid};
    decap_out_cb_t out;
    void* opaque;
    Units units;
    uint64_t packets = 0;   // TS packets given
    DabBefore before;
};

// the receiver of another window: the block there is another one, nothing
// of the one before goes on (its subchannels, its frames)
void dabAirTune(DabAir* d, uint64_t centre) {
    auto rx = std::make_unique<air::AirReceiver>();
    rx->wantAll();
    rx->setEtiCallback([d](const uint8_t* frame, size_t len) { d->ts.frame(frame, len); });
    if (d->rx) d->before.add(d->rx->stats());
    d->rx = std::move(rx);
    d->centre = centre;
}

void* dabAirOpen(const decap_host_t* h, const char* address, decap_out_cb_t out, void* opaque) {
    // the block is where the window is: nothing to say
    if (address[0] != '\0') return nullptr;
    // (what throws after the new takes it with it)
    std::unique_ptr<DabAir> owner(new (std::nothrow) DabAir);
    DabAir* d = owner.get();
    if (!d) return nullptr;
    d->host = h;
    d->out = out;
    d->opaque = opaque;
    d->ts.setOutput([d](const uint8_t* ts, size_t len) {
        d->packets += len / 188;
        put(d->out, d->opaque, ts, len);
    });
    return owner.release();
}

void dabAirFeed(void* inst, const decap_unit_t* u) {
    if (!samples(u)) return;
    DabAir* d = static_cast<DabAir*>(inst);
    const Gap gap = d->units.take(u);
    // the first samples, or the radio was tuned to another window: a
    // receiver anew. Else samples lost before these: the receiver is told
    // how many (it keeps its frames over a short gap, and finds them anew
    // after a long one or one of a length that is not known)
    if (!d->rx || u->iq->centre_hz != d->centre)
        dabAirTune(d, u->iq->centre_hz);
    else if (gap.any)
        d->rx->lost(gap.samples);
    d->rx->feedCu8(u->data, u->len - u->len % 2);
}

void dabAirClose(void* inst) {
    delete static_cast<DabAir*>(inst);
}

// what it counted: IQ units, TS packets, the times samples were lost before
// it, information blocks with a wrong CRC, the frames found again after
// their sync was lost
int dabAirStats(void* inst, decap_stats_t* st) {
    const DabAir* d = static_cast<DabAir*>(inst);
    DabBefore all = d->before;
    if (d->rx) all.add(d->rx->stats());
    st->in = d->units.taken;
    st->out = d->packets;
    st->lost = d->units.gaps;
    st->errors = all.fib_errors;
    st->resyncs = resyncs(all.syncs);
    return 0;
}

// how the block is received: the frames followed, the SNR from the null
// symbol, the code bits the Viterbi decoder corrected, the information
// blocks with a wrong checksum
int dabAirSignal(void* inst, decap_signal_t* out) {
    const DabAir* d = static_cast<DabAir*>(inst);
    if (!d->rx) return -1;
    const air::AirReceiver::Stats st = d->rx->stats();
    DabBefore all = d->before;
    all.add(st);
    out->lock = st.ofdm.synced;
    out->has_snr = st.ofdm.frames > 0;
    out->snr_mdb = static_cast<int32_t>(st.ofdm.snr_db * 1000);
    out->tc_bit = all.bits;
    out->ec_bit = all.bit_errors;
    out->tc_block = all.fibs;
    out->ec_block = all.fib_errors;
    return 0;
}

// The probe: a receiver that decodes nothing but the fast information
// channel. A block is found when its frames are followed and some of its
// information blocks came right.
struct DabAirProbe {
    const decap_host_t* host;
    std::unique_ptr<air::AirReceiver> rx;   // made for the window the samples are of
    uint64_t centre = 0;
    decap_found_cb_t found;
    void* opaque;
    bool told = false;
    Units units;
};

constexpr uint64_t kProbeFibs = 6;      // right ones: half a frame of the channel

void* dabAirProbeOpen(const decap_host_t* h, decap_found_cb_t found, void* opaque) {
    std::unique_ptr<DabAirProbe> owner(new (std::nothrow) DabAirProbe);
    DabAirProbe* p = owner.get();
    if (!p) return nullptr;
    p->host = h;
    p->found = found;
    p->opaque = opaque;
    return owner.release();
}

void dabAirProbeTell(DabAirProbe* p, bool with_info) {
    if (!p->rx) return;
    const air::AirReceiver::Stats st = p->rx->stats();
    if (!st.ofdm.synced && !p->told) return;
    if (st.fic.fibs - st.fic.fib_errors < kProbeFibs) return;
    // (what is in the block, not how well it is received: that is of the moment)
    char info[96];
    std::snprintf(info, sizeof(info), "%d subchannels", st.subchannels);
    // (no label: what is found is the ensemble, and the stage after this one names it. The TS this
    // stage makes only wraps its frames: no mux of its own)
    decap_found_t f{};
    f.address = "";
    f.label = nullptr;
    f.info = with_info ? info : nullptr;
    f.flags = DECAP_FOUND_WRAP;
    p->found(p->opaque, &f);
    p->told = true;
}

void dabAirProbeFeed(void* probe, const decap_unit_t* u) {
    DabAirProbe* p = static_cast<DabAirProbe*>(probe);
    if (!samples(u)) return;
    const Gap gap = p->units.take(u);
    // another window: the block found in the one before is told with what
    // it is, and the one here is looked for anew (the receiver is made
    // before anything changes: what throws leaves the probe as it was)
    if (!p->rx || u->iq->centre_hz != p->centre) {
        auto rx = std::make_unique<air::AirReceiver>();
        rx->setWanted({});
        if (p->told) dabAirProbeTell(p, true);
        p->rx = std::move(rx);
        p->centre = u->iq->centre_hz;
        p->told = false;
    } else if (gap.any) {
        p->rx->lost(gap.samples);
    }
    p->rx->feedCu8(u->data, u->len - u->len % 2);
    if (!p->told) dabAirProbeTell(p, false);
}

void dabAirProbeClose(void* probe) {
    DabAirProbe* p = static_cast<DabAirProbe*>(probe);
    if (p->told) dabAirProbeTell(p, true);
    delete p;
}

// ***************************************************************************
// fm, am: a station at a frequency of the window
// ***************************************************************************
//
// Address: "khz=<frequency of the station>", then if wanted ";audio=aac"
// (MPEG-1 Layer II otherwise) and for FM ";deemph=75" (the Americas and
// South Korea; 50 microseconds otherwise) - options of the stage
// (decap_stage_t.options): the probes tell an address without them, and a
// host knows the station by its frequency alone. The window may be
// anywhere around the station: where the station is in it, the samples say.

struct Kind {
    bool fm;
    const char* what;
    uint32_t raster;    // Hz: the frequencies the probe looks at
    int64_t edge;       // Hz: a station is this far inside the window, or not received
    // Hz: where such broadcast is. The probe finds nothing elsewhere: a
    // receiver takes many a signal of another band for a station (the
    // stage receives what its address says, wherever)
    uint32_t from, to;
};

// the bands of FM broadcast there are: 65.8 to 74 MHz, 76 to 108 MHz; the
// 50 kHz raster has the frequencies of the 100 kHz one in it
const Kind kFm = {true, "FM", 50000, 150000, 64000000, 108000000};
// long wave to the 11 m band of short wave; each carrier at its kHz (the
// rasters of the bands - 9, 10, 5 kHz - are all whole kHz)
const Kind kAm = {false, "AM", 1000, 10000, 148500, 26100000};

// the text of the field <key> of an address "a=b;c=d", "" for none
std::string field(const char* address, const char* key) {
    const size_t n = std::strlen(key);
    for (const char* f = address; f != nullptr; f = std::strchr(f, ';'), f = f ? f + 1 : f) {
        if (!std::strncmp(f, key, n) && f[n] == '=') {
            const char* v = f + n + 1;
            const char* e = std::strchr(v, ';');
            return e ? std::string(v, static_cast<size_t>(e - v)) : std::string(v);
        }
    }
    return "";
}

// whether an address has nothing but these fields
bool fieldsAre(const char* address, std::initializer_list<const char*> keys) {
    for (const char* f = address; f != nullptr && *f; f = std::strchr(f, ';'), f = f ? f + 1 : f) {
        bool known = false;
        for (const char* k : keys) known = known || (!std::strncmp(f, k, std::strlen(k)) && f[std::strlen(k)] == '=');
        if (!known) return false;
    }
    return true;
}

struct Station {
    const decap_host_t* host;
    const Kind* kind;
    decap_out_cb_t out;
    void* opaque;
    uint32_t hz;
    AudioEncoder::Codec codec;
    int deemph;                         // microseconds
    std::unique_ptr<FmStream> fm;       // made for the window the samples are of
    std::unique_ptr<AmStream> am;
    uint64_t centre = 0;
    bool outside = false;               // said once: the station is not in the window
    Units units;
    uint64_t packets = 0;               // TS packets given
    // what the receivers of the windows before counted: the blocks of RDS,
    // those of them dropped, the syncs of RDS
    uint64_t blocks_before = 0, errors_before = 0, syncs_before = 0;
};

// The blocks of RDS that were dropped: wrong ones, and those with one wrong
// bit or two next to each other, which are told but not put right. One
// count for signal() and stats()
uint64_t rdsDropped(const air::RdsDecoder::Stats& st) {
    return st.block_errors + st.nearly;
}

void* stationOpen(const Kind* k, const decap_host_t* h, const char* address, decap_out_cb_t out, void* opaque) {
    const std::string khz = field(address, "khz"), audio = field(address, "audio"), deemph = field(address, "deemph");
    char* end = nullptr;
    const unsigned long f = std::strtoul(khz.c_str(), &end, 10);
    if (khz.empty() || *end != '\0' || f == 0 || f > 4000000) return nullptr;
    if (!fieldsAre(address, {"khz", "audio", "deemph"}) || (!k->fm && !deemph.empty())) return nullptr;
    if (!audio.empty() && audio != "aac" && audio != "mp2") return nullptr;
    if (!deemph.empty() && deemph != "50" && deemph != "75") return nullptr;
    // (no audio encoder: no station)
    if (!radioAudioAvailable()) return nullptr;
    Station* s = new (std::nothrow) Station;
    if (!s) return nullptr;
    s->host = h;
    s->kind = k;
    s->out = out;
    s->opaque = opaque;
    s->hz = static_cast<uint32_t>(f) * 1000;
    s->codec = audio == "aac" ? AudioEncoder::Codec::AacLc : AudioEncoder::Codec::Mp2;
    s->deemph = deemph == "75" ? 75 : 50;
    return s;
}

// the receiver for where the station is in this window; none when it is
// not in it. The window is taken only when its receiver is made: what
// throws leaves none, and it is tried again with the next samples
void stationTune(Station* s, uint64_t centre) {
    const int64_t offset = static_cast<int64_t>(s->hz) - static_cast<int64_t>(centre);
    if (s->fm) {
        const FmStream::Stats st = s->fm->stats();
        s->blocks_before += st.rds.blocks;
        s->errors_before += rdsDropped(st.rds);
        s->syncs_before += st.rds.syncs;
    }
    s->fm.reset();
    s->am.reset();
    if (offset < -(kRate / 2 - s->kind->edge) || offset > kRate / 2 - s->kind->edge) {
        if (!s->outside)
            LOG_WARN(TRANSCODE, s->kind->what << ": " << s->hz / 1000 << " kHz is not in the window around " << centre / 1000 << " kHz");
        s->outside = true;
        s->centre = centre;
        return;
    }
    const auto ts = [s](const uint8_t* data, size_t len) {
        s->packets += len / 188;
        put(s->out, s->opaque, data, len);
    };
    if (s->kind->fm) {
        auto fm = std::make_unique<FmStream>();
        fm->setStation(s->hz, static_cast<double>(offset), s->deemph * 1e-6);
        fm->setCodec(s->codec);
        fm->setOutput(ts);
        s->fm = std::move(fm);
    } else {
        auto am = std::make_unique<AmStream>();
        am->setStation(s->hz, static_cast<double>(offset));
        am->setCodec(s->codec);
        am->setOutput(ts);
        s->am = std::move(am);
    }
    s->outside = false;
    s->centre = centre;
}

void stationFeed(void* inst, const decap_unit_t* u) {
    Station* s = static_cast<Station*>(inst);
    if (!samples(u)) return;
    const Gap gap = s->units.take(u);
    // the first samples, or the radio was tuned to another window: a
    // receiver anew, its audio from now on. Else samples lost: silence for
    // as long as they last (FmStream::lost)
    if (u->iq->centre_hz != s->centre) {
        stationTune(s, u->iq->centre_hz);
    } else if (gap.any) {
        if (s->fm) s->fm->lost(gap.samples);
        if (s->am) s->am->lost(gap.samples);
    }
    if (s->fm) s->fm->feedCu8(u->data, u->len - u->len % 2);
    if (s->am) s->am->feedCu8(u->data, u->len - u->len % 2);
}

void stationClose(void* inst) {
    delete static_cast<Station*>(inst);
}

// what it counted: IQ units, TS packets, the times samples were lost before
// it; FM the blocks of RDS it dropped (wrong, or with one or two wrong bits
// that are not put right), and the blocks found again after their sync was
// lost. AM has no blocks: none
int stationStats(void* inst, decap_stats_t* st) {
    const Station* s = static_cast<const Station*>(inst);
    uint64_t errors = s->errors_before, syncs = s->syncs_before;
    if (s->fm) {
        const FmStream::Stats f = s->fm->stats();
        errors += rdsDropped(f.rds);
        syncs += f.rds.syncs;
    }
    st->in = s->units.taken;
    st->out = s->packets;
    st->lost = s->units.gaps;
    st->errors = errors;
    st->resyncs = resyncs(syncs);
    return 0;
}

// how the station is received: whether one is there, FM with the SNR of
// its audio and the blocks of RDS that were dropped (as stats() counts
// them, and from open() on: those of the windows before too), AM with its
// carrier over the noise
int stationSignal(void* inst, decap_signal_t* out) {
    const Station* s = static_cast<Station*>(inst);
    if (s->fm) {
        const FmStream::Stats st = s->fm->stats();
        out->lock = st.fm.carrier;
        out->has_snr = st.fm.samples > 0;
        out->snr_mdb = static_cast<int32_t>(st.fm.snr_db * 1000);
        out->tc_block = s->blocks_before + st.rds.blocks;
        out->ec_block = s->errors_before + rdsDropped(st.rds);
        return 0;
    }
    if (s->am) {
        const AmStream::Stats st = s->am->stats();
        out->lock = st.am.carrier;
        out->has_snr = st.am.samples > 0;
        out->snr_mdb = static_cast<int32_t>(st.am.cnr_db * 1000);
        return 0;
    }
    return -1;
}

// The probe: the stations of the window
struct StationProbe {
    const decap_host_t* host;
    const Kind* kind;
    decap_found_cb_t found;
    void* opaque;
    std::unique_ptr<air::RadioScan> scan;   // of the window the samples are of
    uint64_t centre = 0;
    std::set<uint32_t> told;                // the frequencies of the stations of the scan that were told
    // the stations of the windows before this one, by their frequency
    std::map<uint32_t, air::RadioScan::Station> before;
};

void* stationProbeOpen(const Kind* k, const decap_host_t* h, decap_found_cb_t found, void* opaque) {
    // a station the stage could not put out is no find
    if (!radioAudioAvailable()) return nullptr;
    StationProbe* p = new (std::nothrow) StationProbe;
    if (!p) return nullptr;
    p->host = h;
    p->kind = k;
    p->found = found;
    p->opaque = opaque;
    return p;
}

// a station: its frequency as the address and the label, and with_info
// what it is - an FM station stereo or mono. Not how well it is received:
// that is of the moment, and a host asks signal() for it when it wants to
// know
void stationProbeTell(StationProbe* p, const air::RadioScan::Station& s, bool with_info) {
    const uint32_t hz = s.frequency_hz;
    if (hz < p->kind->from || hz > p->kind->to) return;
    char address[32], label[32];
    std::snprintf(address, sizeof(address), "khz=%u", hz / 1000);
    if (!p->kind->fm)
        std::snprintf(label, sizeof(label), "%u kHz", hz / 1000);
    else if (hz % 100000)
        std::snprintf(label, sizeof(label), "%u.%02u MHz", hz / 1000000, hz % 1000000 / 10000);
    else
        std::snprintf(label, sizeof(label), "%u.%u MHz", hz / 1000000, hz % 1000000 / 100000);
    decap_found_t f{};
    f.address = address;
    f.label = label;
    f.info = with_info && p->kind->fm ? (s.stereo ? "stereo" : "mono") : nullptr;
    p->found(p->opaque, &f);
}

// the stations of the scan that were not told yet: the scan keeps them in
// the order of their frequency, and finds them in the order of their
// strength - a new one may be anywhere in its list
void stationProbeTellNew(StationProbe* p) {
    if (!p->scan) return;
    for (const air::RadioScan::Station& s : p->scan->stations())
        if (p->told.insert(s.frequency_hz).second) stationProbeTell(p, s, false);
}

void stationProbeFeed(void* probe, const decap_unit_t* u) {
    StationProbe* p = static_cast<StationProbe*>(probe);
    // a window that reaches into the band
    if (!samples(u) || u->iq->centre_hz < kRate / 2 || u->iq->centre_hz + kRate / 2 < p->kind->from ||
        u->iq->centre_hz > static_cast<uint64_t>(p->kind->to) + kRate / 2)
        return;
    // another window: what was found in the one before stays told (and is
    // told again at the end), the scan starts anew. All of it is made
    // before anything changes: what throws leaves the probe as it was
    if (!p->scan || u->iq->centre_hz != p->centre) {
        auto scan = std::make_unique<air::RadioScan>(p->kind->fm ? air::RadioScan::Kind::Fm : air::RadioScan::Kind::Am,
                                                     u->iq->centre_hz, p->kind->raster);
        std::map<uint32_t, air::RadioScan::Station> before = p->before;
        if (p->scan)
            for (const air::RadioScan::Station& s : p->scan->stations()) before[s.frequency_hz] = s;
        p->before.swap(before);
        p->scan = std::move(scan);
        p->centre = u->iq->centre_hz;
        p->told.clear();
    }
    p->scan->feedCu8(u->data, u->len - u->len % 2);
    stationProbeTellNew(p);
}

// each station once more with what it is: those of the windows before too
void stationProbeClose(void* probe) {
    StationProbe* p = static_cast<StationProbe*>(probe);
    std::map<uint32_t, air::RadioScan::Station> all;
    try {
        all = p->before;
        if (p->scan)
            for (const air::RadioScan::Station& s : p->scan->stations()) all[s.frequency_hz] = s;
    } catch (...) {
        // (no memory: what there is)
    }
    for (const auto& kv : all) stationProbeTell(p, kv.second, true);
    delete p;
}

void* fmOpen(const decap_host_t* h, const char* a, decap_out_cb_t out, void* o) { return stationOpen(&kFm, h, a, out, o); }
void* amOpen(const decap_host_t* h, const char* a, decap_out_cb_t out, void* o) { return stationOpen(&kAm, h, a, out, o); }
void* fmProbeOpen(const decap_host_t* h, decap_found_cb_t f, void* o) { return stationProbeOpen(&kFm, h, f, o); }
void* amProbeOpen(const decap_host_t* h, decap_found_cb_t f, void* o) { return stationProbeOpen(&kAm, h, f, o); }

// ***************************************************************************
// The stages
// ***************************************************************************

// a stage must not throw into the host: what a receiver throws (it has no
// memory) ends the call
template <typename F, typename... A> auto guarded(F f, A... a) -> decltype(f(a...)) {
    try {
        return f(a...);
    } catch (...) {
        return decltype(f(a...))();
    }
}

// Each call with the host of its instance (open: the one it is opened with)
#define GUARD_OPEN(name, fn) \
    void* name(const decap_host_t* h, const char* a, decap_out_cb_t out, void* o) { \
        HostScope scope(h);                                                         \
        return guarded(fn, h, a, out, o);                                           \
    }
#define GUARD_PROBE_OPEN(name, fn)                                    \
    void* name(const decap_host_t* h, decap_found_cb_t f, void* o) { \
        HostScope scope(h);                                           \
        return guarded(fn, h, f, o);                                  \
    }
#define GUARD_FEED(name, fn, type)                      \
    void name(void* i, const decap_unit_t* u) {         \
        HostScope scope(static_cast<type*>(i)->host);   \
        guarded(fn, i, u);                              \
    }
#define GUARD_CLOSE(name, fn, type)                     \
    void name(void* i) {                                \
        HostScope scope(static_cast<type*>(i)->host);   \
        guarded(fn, i);                                 \
    }
// (signal() and stats(): what is asked of an instance, into a struct of the interface)
#define GUARD_ASK(name, fn, type, what)                 \
    int name(void* i, what* st) {                       \
        HostScope scope(static_cast<type*>(i)->host);   \
        try {                                           \
            return fn(i, st);                           \
        } catch (...) {                                 \
            return -1;                                  \
        }                                               \
    }

GUARD_OPEN(gDabAirOpen, dabAirOpen)
GUARD_OPEN(gFmOpen, fmOpen)
GUARD_OPEN(gAmOpen, amOpen)
GUARD_PROBE_OPEN(gDabAirProbeOpen, dabAirProbeOpen)
GUARD_PROBE_OPEN(gFmProbeOpen, fmProbeOpen)
GUARD_PROBE_OPEN(gAmProbeOpen, amProbeOpen)
GUARD_FEED(gDabAirFeed, dabAirFeed, DabAir)
GUARD_FEED(gDabAirProbeFeed, dabAirProbeFeed, DabAirProbe)
GUARD_FEED(gStationFeed, stationFeed, Station)
GUARD_FEED(gStationProbeFeed, stationProbeFeed, StationProbe)
GUARD_CLOSE(gDabAirClose, dabAirClose, DabAir)
GUARD_CLOSE(gDabAirProbeClose, dabAirProbeClose, DabAirProbe)
GUARD_CLOSE(gStationClose, stationClose, Station)
GUARD_CLOSE(gStationProbeClose, stationProbeClose, StationProbe)
GUARD_ASK(gDabAirSignal, dabAirSignal, DabAir, decap_signal_t)
GUARD_ASK(gStationSignal, stationSignal, Station, decap_signal_t)
GUARD_ASK(gDabAirStats, dabAirStats, DabAir, decap_stats_t)
GUARD_ASK(gStationStats, stationStats, Station, decap_stats_t)

decap_stage_t stage(const char* name, const char* title) {
    decap_stage_t s{};
    s.abi = TVH_DECAP_ABI;
    s.size = sizeof(decap_stage_t);
    s.name = name;
    s.title = title;
    s.in = DECAP_IQ;
    s.out = DECAP_TS;
    return s;
}

decap_stage_t g_stages[3];
const decap_stage_t* g_list[4];

} // namespace

extern "C" const decap_stage_t* const* tvh_decap_stages(int host_abi) {
    if (host_abi != TVH_DECAP_ABI) return nullptr;
    // what the receivers log: to the host of the call (logToHost)
    static std::once_flag logs;
    std::call_once(logs, [] { tvhair_set_log_callback(logToHost); });
    if (g_list[0] == nullptr) {
        g_stages[0] = stage("dab-air", "DAB (Air)");
        g_stages[0].probe_open = gDabAirProbeOpen;
        g_stages[0].probe_feed = gDabAirProbeFeed;
        g_stages[0].probe_close = gDabAirProbeClose;
        g_stages[0].open = gDabAirOpen;
        g_stages[0].feed = gDabAirFeed;
        g_stages[0].close = gDabAirClose;
        g_stages[0].signal = gDabAirSignal;
        g_stages[0].stats = gDabAirStats;
        // the receiver finds the frames of the block first
        g_stages[0].start_ms = 6000;
        g_stages[1] = stage("fm", "FM station");
        g_stages[1].probe_open = gFmProbeOpen;
        g_stages[1].probe_feed = gStationProbeFeed;
        g_stages[1].probe_close = gStationProbeClose;
        g_stages[1].open = gFmOpen;
        g_stages[1].feed = gStationFeed;
        g_stages[1].close = gStationClose;
        g_stages[1].signal = gStationSignal;
        g_stages[1].stats = gStationStats;
        // a station has neither: the ids of its TS are the service id again
        g_stages[1].made = DECAP_MADE_TSID | DECAP_MADE_ONID;
        // a station is put out as soon as the demodulator finds it, RDS is
        // not waited for (fm_stream.cpp); as long as for one of AM
        g_stages[1].start_ms = 3000;
        // how the station is put out, not which one it is: a host knows it
        // by its frequency
        g_stages[1].options = "audio,deemph";
        g_stages[2] = stage("am", "AM station");
        g_stages[2].probe_open = gAmProbeOpen;
        g_stages[2].probe_feed = gStationProbeFeed;
        g_stages[2].probe_close = gStationProbeClose;
        g_stages[2].open = gAmOpen;
        g_stages[2].feed = gStationFeed;
        g_stages[2].close = gStationClose;
        g_stages[2].signal = gStationSignal;
        g_stages[2].stats = gStationStats;
        g_stages[2].made = DECAP_MADE_TSID | DECAP_MADE_ONID;
        // ... one of AM after a second of carrier with sidebands
        g_stages[2].start_ms = 3000;
        g_stages[2].options = "audio";
        g_list[0] = &g_stages[0];
        g_list[1] = &g_stages[1];
        g_list[2] = &g_stages[2];
        g_list[3] = nullptr;
    }
    return g_list;
}
