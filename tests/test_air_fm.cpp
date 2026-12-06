// FM broadcast from the air: the demodulator on signals made here.
//
// A stereo multiplex (1 kHz left, 3 kHz right, the pilot, the difference on
// its suppressed carrier) frequency modulated at 2.048 Msps, off the middle
// and with noise, as 8-bit samples: the tones come out at their levels, each
// in its channel only, the pilot and the offset are found. The same without
// a pilot is mono; noise alone is no station. A subcarrier of the Americas
// (SCA, 67 kHz) on the stereo signal with RDS is not noise: the SNR is that
// of the signal without it.
//
// RDS: groups with a name and a radio text as bits into the decoder, then
// with wrong bits: their blocks are not used and the sync stays; and on the
// subcarrier of the stereo signal through the whole receiver.
//
// The name of a station: the name (PS) that stays is one read whole three
// times in a row - a name sent in turns has none, a name that stays and then
// another one that stays are taken one after the other, and a change of the
// name with groups lost, where the pairs of characters as they came twice
// the same are a mix of both names for a while, does not give the mix. The
// long name wins over it. The service ID is the frequency's: with RDS from
// the start and with RDS that comes only after some seconds the same. The
// TS of a station has its PAT, PMT and audio from the start, an SDT only
// once RDS names the station, a new version of it with another name, and
// none without RDS (the TS needs an audio encoder: without libavcodec not
// tried).
//
// SPDX-License-Identifier: GPL-3.0-or-later
#include "../src/ts/fm_stream.hpp"
#include "../src/rx/fm.hpp"
#include "../src/rx/rds.hpp"
#include "../src/util/logging.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

using namespace tvhair::air;

static int failures = 0;
#define CHECK(c, ...)                         \
    do {                                      \
        if (!(c)) {                           \
            std::printf("FAIL: " __VA_ARGS__); \
            std::printf("\n");                \
            failures++;                       \
        }                                     \
    } while (0)

// what the receivers logged, while it is kept: the level and the line
static std::vector<std::pair<tvhair::LogLevel, std::string>> logged;
static void keepLog(tvhair::LogLevel level, const char*, const char* message) { logged.emplace_back(level, message); }

// the level of the first line logged that has a text, -1 none
static int loggedAs(const std::string& what) {
    for (const auto& l : logged)
        if (l.second.find(what) != std::string::npos) return static_cast<int>(l.first);
    return -1;
}

// the amplitude of a tone in samples (of full scale)
static double tone(const std::vector<int16_t>& pcm, int channel, double hz) {
    double re = 0, im = 0;
    const size_t n = pcm.size() / 2;
    for (size_t i = 0; i < n; i++) {
        const double a = 2 * M_PI * hz * static_cast<double>(i) / FmDemod::kAudioRate;
        re += pcm[2 * i + static_cast<size_t>(channel)] * std::cos(a);
        im += pcm[2 * i + static_cast<size_t>(channel)] * std::sin(a);
    }
    return 2 * std::sqrt(re * re + im * im) / static_cast<double>(n) / 32768.0;
}

struct Result {
    std::vector<int16_t> pcm;   // after the first half second
    FmDemod::Stats stats;
    RdsDecoder::Stats rds;
    RdsDecoder::Info info;
    std::string ts;             // what a streamer makes of the signal (kind 4 to 6, or when asked)
};

// The bits of groups that say the name "RADIO  1" and the text "Hello RDS":
// 0A with each pair of the name, 2A with the text, again and again
static const unsigned kPi = 0xA2F3;
// With `more` also: RadioText Plus (announced in 3A, in 11A: "Hello" is the
// artist, "RDS" the title), the name of the programme type (10A) and the
// long name of the station (15A). From the group `from` on the name is
// `then`, when given.
static std::vector<int> rdsBits(int groups, bool more = false, const char* then = nullptr, int from = 0) {
    const char* rt = "Hello RDS\r  ";
    const char* ptyn = "TestType";
    const char* lps = "Radio Eins \xC3\x96\r  ";
    std::vector<int> bits;
    auto block = [&](unsigned data, int offset) {
        const unsigned b = (data << 10) | (rdsCheckword(data) ^ kRdsOffset[offset]);
        for (int i = 25; i >= 0; i--) bits.push_back((b >> i) & 1);
    };
    for (int g = 0; g < groups; g++) {
        const int n = g % (more ? 15 : 7);
        const char* ps = then && g >= from ? then : "RADIO  1";
        block(kPi, 0);
        if (n == 7) {
            block(3u << 12 | 10u << 5 | 22u, 1);                          // 3A: the application of group 11A
            block(0, 2);
            block(0x4BD7, 3);
        } else if (n == 8) {
            // 11A: item toggle 0, running 1; type 4 at 0, length 5; type 1 at 6, length 3
            block(11u << 12 | 10u << 5 | 1u << 3 | (4u >> 3), 1);
            block((4u & 7) << 13 | 0u << 7 | 4u << 1 | (1u >> 5), 2);
            block((1u & 31) << 11 | 6u << 5 | 2u, 3);
        } else if (n == 9 || n == 10) {
            const int s = n - 9;
            block(10u << 12 | 10u << 5 | static_cast<unsigned>(s), 1);    // 10A
            block(static_cast<unsigned>(ptyn[4 * s]) << 8 | static_cast<unsigned>(ptyn[4 * s + 1]), 2);
            block(static_cast<unsigned>(ptyn[4 * s + 2]) << 8 | static_cast<unsigned>(ptyn[4 * s + 3]), 3);
        } else if (n >= 11) {
            const int s = n - 11;
            auto c = [&](int i) { return static_cast<unsigned>(static_cast<unsigned char>(lps[4 * s + i])); };
            block(15u << 12 | 10u << 5 | static_cast<unsigned>(s), 1);    // 15A
            block(c(0) << 8 | c(1), 2);
            block(c(2) << 8 | c(3), 3);
        } else if (n < 4) {
            block(0u << 12 | 10u << 5 | static_cast<unsigned>(n), 1);     // 0A, PTY 10
            block(0xE0CD, 2);
            block(static_cast<unsigned>(ps[2 * n]) << 8 | static_cast<unsigned>(ps[2 * n + 1]), 3);
        } else {
            const int s = n - 4;
            block(2u << 12 | 10u << 5 | static_cast<unsigned>(s), 1);     // 2A
            block(static_cast<unsigned>(rt[4 * s]) << 8 | static_cast<unsigned>(rt[4 * s + 1]), 2);
            block(static_cast<unsigned>(rt[4 * s + 2]) << 8 | static_cast<unsigned>(rt[4 * s + 3]), 3);
        }
    }
    return bits;
}

// Groups one at a time into a decoder, and what it made of the name after
// each: the names it took as the one that stays, one after the other, and
// all it had as the name of pairs that came twice the same
struct Groups {
    RdsDecoder rds;
    std::vector<std::string> statics;
    std::set<std::string> ps;

    Groups() {
        for (int i = 0; i < 37; i++) rds.feedBit(i % 3 == 0);    // some bits before
        for (int i = 0; i < 3; i++) group(8u << 12, 0, 0);       // (8A: for the sync and the PI)
    }
    // one block (k: A, B, C, D) of 16 bits; wrong: a bit of it wrong
    void block(int k, unsigned data, bool wrong = false) {
        unsigned w = (data << 10) | (rdsCheckword(data) ^ kRdsOffset[k]);
        if (wrong) w ^= 1u << 13;
        for (int i = 25; i >= 0; i--) rds.feedBit((w >> i) & 1);
    }
    // one group: its blocks B, C and D; lost: a bit of D wrong, the group is not used
    void group(unsigned b, unsigned c, unsigned d, bool lost = false) {
        const unsigned data[4] = {kPi, b | 10u << 5, c, d};
        for (int k = 0; k < 4; k++) block(k, data[k], lost && k == 3);
        look();
    }
    void look() {
        const RdsDecoder::Info& in = rds.info();
        if (!in.ps_static.empty() && (statics.empty() || statics.back() != in.ps_static)) statics.push_back(in.ps_static);
        if (!in.ps.empty()) ps.insert(in.ps);
    }
    // a pair of the name (8 characters) in a group 0A
    void pair(const char* name, unsigned seg, bool lost = false) {
        group(seg, 0xE0CD, static_cast<unsigned>(name[2 * seg]) << 8 | static_cast<unsigned>(name[2 * seg + 1]), lost);
    }
    // the name `times` times, its pairs in their order; lost: a pair lost each time
    void name(const char* n, int times, int lost = -1) {
        for (int t = 0; t < times; t++)
            for (unsigned seg = 0; seg < 4; seg++) pair(n, seg, static_cast<int>(seg) == lost);
    }
    // a long name (group 15A), four bytes a group, ended by a carriage return
    void longName(const std::string& n) {
        std::string s = n + "\r";
        while (s.size() % 4) s += ' ';
        for (unsigned seg = 0; seg < s.size() / 4; seg++) {
            auto c = [&](unsigned i) { return static_cast<unsigned>(static_cast<unsigned char>(s[4 * seg + i])); };
            group(15u << 12 | seg, c(0) << 8 | c(1), c(2) << 8 | c(3));
        }
    }
    std::string said() const {
        std::string out;
        for (const auto& n : statics) out += " \"" + n + "\"";
        return out.empty() ? " none" : out;
    }
};

// What the TS of a station says: the service of its PAT, and the names of
// its SDT one after the other, each with the version of the SDT it came in;
// the packets of the PAT, the PMT and the audio before the first SDT, and
// the first packet of the PAT
struct TsSays {
    int service = -1;
    std::vector<std::pair<int, std::string>> names;
    int pat = 0, pmt = 0, audio = 0;
    long first_pat = -1;
};
static TsSays tsSays(const std::string& ts) {
    TsSays out;
    for (size_t i = 0; i + 188 <= ts.size(); i += 188) {
        const uint8_t* p = reinterpret_cast<const uint8_t*>(ts.data()) + i;
        const int pid = (p[1] & 0x1F) << 8 | p[2];
        if (pid == 0 && out.first_pat < 0) out.first_pat = static_cast<long>(i / 188);
        if (out.names.empty()) {
            out.pat += pid == 0;
            out.pmt += pid == 0x100;
            out.audio += pid == 0x1000;
        }
        const size_t at = 4 + ((p[3] & 0x20) ? 1u + p[4] : 0u);
        if (at >= 188 || !(p[1] & 0x40) || at + 1 + p[at] + 12 > 188) continue;
        const uint8_t* sec = p + at + 1 + p[at];
        // the service of the PAT: its programmes after eight bytes
        if (pid == 0 && out.service < 0) out.service = sec[8] << 8 | sec[9];
        // the SDT: its version; the first service, its service descriptor first
        if (pid == 0x11 && sec[0] == 0x42 && at + 1 + p[at] + 22 <= 188 && sec[16] == 0x48) {
            const uint8_t* name = sec + 16 + 4 + sec[19];
            if (name + 1 + name[0] > p + 188) continue;
            std::string n(reinterpret_cast<const char*>(name + 1), name[0]);
            if (!n.empty() && n[0] == 0x15) n.erase(0, 1);     // (UTF-8)
            const std::pair<int, std::string> v((sec[5] >> 1) & 0x1F, n);
            if (out.names.empty() || out.names.back() != v) out.names.push_back(v);
        }
    }
    return out;
}

// kind 0: stereo, 1: mono (no pilot, left = right), 2: noise alone, 3: stereo with RDS,
// 4: the same with all that rdsBits() has, also through a streamer of the C interface,
// 5: the same with RDS from 4.5 s on only, 6: stereo with RDS whose name is "RADIO  2"
// from 4 s on, through the streamer too. sca: a subcarrier at 67 kHz of this much of
// the deviation, frequency modulated by 5 kHz with a tone of 1 kHz; stream: through
// the streamer whatever the kind
static Result run(int kind, double station_hz, double tuned_hz, double sca = 0, bool stream = false) {
    const double fs = FmDemod::kInputRate;
    const size_t n = static_cast<size_t>(fs * (kind == 6 ? 8.0 : kind >= 4 ? 7.0 : kind == 3 ? 4.0 : 1.5));
    const double rds_from = kind == 5 ? 4.5 : 0.0;
    // RDS: each bit is the change of the sign of its shape
    std::vector<float> sign;
    if (kind >= 3) {
        int last = 0;
        const int groups_4s = static_cast<int>(4 * RdsDecoder::kBitRate / 104);
        for (int b : rdsBits(200, kind == 4 || kind == 5, kind == 6 ? "RADIO  2" : nullptr, groups_4s)) {
            last ^= b;
            sign.push_back(last ? 1.0f : -1.0f);
        }
    }
    const double shape_peak = rdsBitShape(0.25 / RdsDecoder::kBitRate);
    std::vector<uint8_t> iq(2 * n);
    std::mt19937 rng(3);
    std::normal_distribution<double> noise(0, kind == 2 ? 0.2 : 0.01);
    double phase = 0;
    for (size_t i = 0; i < n; i++) {
        const double t = static_cast<double>(i) / fs;
        const double l = 0.4 * std::sin(2 * M_PI * 1000 * t), r = kind == 1 ? l : 0.4 * std::sin(2 * M_PI * 3000 * t);
        double m = 0.45 * (l + r);
        if (kind == 0 || kind >= 3) m += 0.09 * std::sin(2 * M_PI * 19000 * t) + 0.45 * (l - r) * std::sin(2 * M_PI * 38000 * t);
        if (kind >= 3 && t >= rds_from) {
            // 2 kHz of deviation, on three times the pilot at some phase
            const double pos = (t - rds_from) * RdsDecoder::kBitRate;
            const long k0 = static_cast<long>(pos);
            double v = 0;
            for (long k = k0 - 1; k <= k0 + 2; k++)
                if (k >= 0 && k < static_cast<long>(sign.size()))
                    v += sign[static_cast<size_t>(k)] * rdsBitShape((pos - static_cast<double>(k) - 0.5) / RdsDecoder::kBitRate);
            m += 2000.0 / 75000.0 * v / shape_peak * std::cos(2 * M_PI * 57000 * t + 0.7);
        }
        if (sca > 0) m += sca * std::cos(2 * M_PI * 67000 * t + 5.0 * std::sin(2 * M_PI * 1000 * t));
        phase += 2 * M_PI * (station_hz + 75000 * m) / fs;
        const double a = kind == 2 ? 0 : 0.3;
        const double re = a * std::cos(phase) + noise(rng), im = a * std::sin(phase) + noise(rng);
        iq[2 * i] = static_cast<uint8_t>(std::max(0.0, std::min(255.0, std::floor(re * 128 + 128))));
        iq[2 * i + 1] = static_cast<uint8_t>(std::max(0.0, std::min(255.0, std::floor(im * 128 + 128))));
    }
    Result res;
    FmDemod fm;
    RdsDecoder rds;
    fm.setMpxCallback([&](const float* mpx, size_t len) { rds.feedMpx(mpx, len); });
    fm.setOffset(tuned_hz);
    uint64_t frames = 0;
    fm.setAudioCallback([&](const int16_t* pcm, size_t f) {
        for (size_t i = 0; i < f; i++, frames++)
            if (frames >= static_cast<uint64_t>(FmDemod::kAudioRate) / 2) {
                res.pcm.push_back(pcm[2 * i]);
                res.pcm.push_back(pcm[2 * i + 1]);
            }
    });
    for (size_t pos = 0; pos < iq.size(); pos += 65536) fm.feedCu8(iq.data() + pos, std::min<size_t>(65536, iq.size() - pos));
    res.stats = fm.stats();
    res.rds = rds.stats();
    res.info = rds.info();
    if ((kind >= 4 || stream) && tvhair::radioAudioAvailable()) {
        tvhair::FmStream st;
        st.setStation(99900000, tuned_hz, 50e-6);
        st.setCodec(tvhair::AudioEncoder::Codec::Mp2);
        st.setOutput([&res](const uint8_t* data, size_t len) { res.ts.append(reinterpret_cast<const char*>(data), len); });
        for (size_t pos = 0; pos < iq.size(); pos += 65536) st.feedCu8(iq.data() + pos, std::min<size_t>(65536, iq.size() - pos));
    }
    return res;
}

int main() {
    // the angle of a point
    {
        double worst = 0;
        for (int i = 0; i < 20000; i++) {
            const double a = -M_PI + 2 * M_PI * (i + 0.5) / 20000, r = 0.01 + i % 7;
            worst = std::max(worst, std::fabs(fastAtan2(static_cast<float>(r * std::sin(a)), static_cast<float>(r * std::cos(a))) - a));
        }
        CHECK(worst < 2e-5, "fastAtan2 is off by %g", worst);
    }

    // what a tone of 0.4 in one channel comes out as: 0.9 of the deviation is
    // audio, 75 kHz is 0.8 of full scale, the de-emphasis takes a little
    auto expected = [](double hz) { return 0.4 * 0.9 * 0.8 / std::sqrt(1 + std::pow(2 * M_PI * hz * 50e-6, 2)); };

    // stereo, the station 256 kHz below the middle and found 300 Hz off
    {
        const Result r = run(0, -256000 + 300, -256000);
        const double l1 = tone(r.pcm, 0, 1000), l3 = tone(r.pcm, 0, 3000), r1 = tone(r.pcm, 1, 1000), r3 = tone(r.pcm, 1, 3000);
        std::printf("stereo: left 1 kHz %.4f (%.4f), 3 kHz %.5f; right 3 kHz %.4f (%.4f), 1 kHz %.5f; pilot %.2f kHz, offset %.0f Hz, "
                    "SNR %.1f dB, 19 kHz %.5f\n", l1, expected(1000), l3, r3, expected(3000), r1, r.stats.pilot_khz, r.stats.offset_hz,
                    r.stats.snr_db, tone(r.pcm, 0, 19000));
        CHECK(r.stats.carrier && r.stats.stereo, "stereo: station %d, stereo %d", r.stats.carrier, r.stats.stereo);
        CHECK(std::fabs(l1 / expected(1000) - 1) < 0.05 && std::fabs(r3 / expected(3000) - 1) < 0.05, "stereo: levels of the tones");
        CHECK(l3 < 0.02 * r3 && r1 < 0.02 * l1, "stereo: the channels are not apart by 34 dB");
        CHECK(std::fabs(r.stats.pilot_khz - 6.75) < 0.5, "stereo: pilot %.2f kHz", r.stats.pilot_khz);
        CHECK(std::fabs(r.stats.offset_hz - 300) < 50, "stereo: offset %.0f Hz", r.stats.offset_hz);
        CHECK(tone(r.pcm, 0, 19000) < 0.001, "stereo: pilot in the audio");
    }
    // mono, in the middle
    {
        const Result r = run(1, 0, 0);
        const double l1 = tone(r.pcm, 0, 1000), r1 = tone(r.pcm, 1, 1000);
        std::printf("mono: left %.4f, right %.4f (%.4f), SNR %.1f dB\n", l1, r1, 2 * expected(1000) / 2, r.stats.snr_db);
        CHECK(r.stats.carrier && !r.stats.stereo, "mono: station %d, stereo %d", r.stats.carrier, r.stats.stereo);
        CHECK(std::fabs(l1 / expected(1000) - 1) < 0.05 && l1 == r1, "mono: levels");
    }
    // noise
    {
        const Result r = run(2, 0, 0);
        std::printf("noise: SNR %.1f dB\n", r.stats.snr_db);
        CHECK(!r.stats.carrier && !r.stats.stereo, "noise: station %d, stereo %d", r.stats.carrier, r.stats.stereo);
    }
    // RDS, the decoder alone (the first group goes by before it is in
    // sync): all bits right; after 21 groups one wrong bit in every block;
    // after them three wrong bits apart in every fifth block, which have the
    // syndrome of one wrong bit
    for (int errors = 0; errors < 3; errors++) {
        std::vector<int> bits = rdsBits(40);
        for (size_t b = 21 * 104; b + 26 <= bits.size(); b += 26) {
            if (errors == 1) bits[b + (b / 26 * 7) % 26] ^= 1;
            if (errors == 2 && (b / 26) % 5 == 4) {
                bits[b + 2] ^= 1;
                bits[b + 11] ^= 1;
                bits[b + 20] ^= 1;
            }
        }
        RdsDecoder rds;
        for (int i = 0; i < 37; i++) rds.feedBit(i % 3 == 0);     // some bits before
        for (int b : bits) rds.feedBit(b);
        const RdsDecoder::Stats& st = rds.stats();
        const RdsDecoder::Info& in = rds.info();
        std::printf("RDS bits, case %d: %llu blocks, %llu put right, %llu wrong, %llu groups, PI %04X, PS \"%s\", text \"%s\"\n", errors,
                    static_cast<unsigned long long>(st.blocks), static_cast<unsigned long long>(st.nearly),
                    static_cast<unsigned long long>(st.block_errors), static_cast<unsigned long long>(st.groups), in.pi & 0xFFFF,
                    in.ps.c_str(), in.text.c_str());
        CHECK(st.synced && in.pi == static_cast<int>(kPi) && in.ps == "RADIO  1" && in.text == "Hello RDS" && in.pty == 10,
              "RDS bits, case %d: not decoded", errors);
        CHECK(errors != 0 || (st.nearly == 0 && st.block_errors == 0 && st.groups >= 39), "RDS bits: errors where there are none");
        CHECK(errors != 1 || (st.nearly == 19 * 4 && st.block_errors == 0 && st.groups == 20), "RDS bits: blocks with a wrong bit");
        CHECK(errors != 2 || (st.nearly + st.block_errors == 16 && st.groups == 39 - 16), "RDS bits: blocks with three wrong bits");
    }
    // RDS, the decoder alone: RadioText Plus, the name of the programme type and the long name
    {
        RdsDecoder rds;
        for (int b : rdsBits(50, true)) rds.feedBit(b);
        const RdsDecoder::Info& in = rds.info();
        std::printf("RDS bits, more: PTYN \"%s\", long PS \"%s\", %zu tags, item bits %d %d\n", in.ptyn.c_str(), in.long_ps.c_str(),
                    in.tags.size(), in.item_toggle, in.item_running);
        CHECK(in.ps == "RADIO  1" && in.text == "Hello RDS" && in.ptyn == "TestType" && in.long_ps == "Radio Eins \xC3\x96",
              "RDS bits, more: texts not decoded");
        CHECK(in.tags.size() == 2 && in.tags[0] == (RdsDecoder::Info::Tag{4, 0, 4}) && in.tags[1] == (RdsDecoder::Info::Tag{1, 6, 2}) &&
                  !in.item_toggle && in.item_running,
              "RDS bits, more: RadioText Plus not decoded");
    }
    // RDS through the whole receiver
    double stereo_rds_snr = 0;
    {
        const Result r = run(3, 100, 0);
        stereo_rds_snr = r.stats.snr_db;
        std::printf("RDS on a stereo signal: %llu blocks, %llu put right, %llu wrong, %llu groups, PI %04X, PS \"%s\", text \"%s\"\n",
                    static_cast<unsigned long long>(r.rds.blocks), static_cast<unsigned long long>(r.rds.nearly),
                    static_cast<unsigned long long>(r.rds.block_errors), static_cast<unsigned long long>(r.rds.groups), r.info.pi & 0xFFFF,
                    r.info.ps.c_str(), r.info.text.c_str());
        CHECK(r.stats.stereo && r.rds.synced && r.info.pi == static_cast<int>(kPi) && r.info.ps == "RADIO  1" && r.info.text == "Hello RDS",
              "RDS on a stereo signal: not decoded");
        CHECK(r.rds.blocks >= 150 && r.rds.block_errors == 0 && r.rds.nearly == 0, "RDS on a stereo signal: wrong blocks");
        CHECK(tone(r.pcm, 0, 3000) < 0.02 * tone(r.pcm, 1, 3000), "RDS on a stereo signal: the channels are not apart");
    }
    // ... with an SCA of 10 and of 20 % (all the subcarriers of a stereo
    // station may have together, 47 CFR 73.319(d)): not noise
    for (double sca : {0.1, 0.2}) {
        const Result r = run(3, 100, 0, sca);
        std::printf("stereo, RDS and an SCA of %.0f %%: SNR %.1f dB (%.1f dB without), station %d, RDS %llu groups\n", 100 * sca,
                    r.stats.snr_db, stereo_rds_snr, r.stats.carrier, static_cast<unsigned long long>(r.rds.groups));
        CHECK(r.stats.carrier && r.stats.snr_db >= stereo_rds_snr - 1.0, "SCA of %.0f %%: SNR %.1f dB, %.1f dB without it", 100 * sca,
              r.stats.snr_db, stereo_rds_snr);
    }
    // The name that stays, the decoder alone: a name sent in turns has none;
    // one that stays (the same three times), then another one that stays
    {
        Groups g;
        g.name("ANTENNE ", 2);
        const bool not_yet = g.statics.empty();
        g.name("ANTENNE ", 1);
        std::printf("RDS name read whole: twice none %d, three times%s\n", not_yet, g.said().c_str());
        CHECK(not_yet && g.statics == std::vector<std::string>{"ANTENNE "}, "RDS: not the name that came three times:%s", g.said().c_str());
        CHECK(tvhair::fmServiceName(g.rds.info()) == "ANTENNE", "RDS: the station is named \"%s\", not \"ANTENNE\"",
              tvhair::fmServiceName(g.rds.info()).c_str());
    }
    for (int each : {1, 2}) {
        Groups g;
        for (int round = 0; round < 4; round++) {
            g.name("ANTENNE ", each);
            g.name("BAYERN  ", each);
            g.name("HITS    ", each);
        }
        std::printf("RDS name in turns, each %d times: %zu names, the one that stays:%s, named \"%s\"\n", each, g.ps.size(),
                    g.said().c_str(), tvhair::fmServiceName(g.rds.info()).c_str());
        // (each name once: not even its pairs came twice the same)
        CHECK((each == 1 || g.ps.size() >= 3) && g.statics.empty() && tvhair::fmServiceName(g.rds.info()).empty(),
              "RDS name in turns, each %d times: taken as one that stays:%s", each, g.said().c_str());
        // ... the long name wins
        g.longName("Antenne Bayern");
        g.longName("Antenne Bayern");
        CHECK(tvhair::fmServiceName(g.rds.info()) == "Antenne Bayern", "RDS name in turns with a long name: named \"%s\"",
              tvhair::fmServiceName(g.rds.info()).c_str());
    }
    // ... but a word that is on for three readings or four is a name that
    // stays, by the rule: each one names the station when it comes (a new
    // SDT each time - a host takes the names as they come; this is known
    // and meant, see fm_stream.hpp)
    for (int each : {3, 4}) {
        Groups g;
        for (int round = 0; round < 2; round++) {
            g.name("ANTENNE ", each);
            g.name("BAYERN  ", each);
            g.name("HITS    ", each);
        }
        std::printf("RDS name in turns, each %d times: the ones that stay:%s\n", each, g.said().c_str());
        CHECK((g.statics == std::vector<std::string>{"ANTENNE ", "BAYERN  ", "HITS    ", "ANTENNE ", "BAYERN  ", "HITS    "}),
              "RDS name in turns, each %d times: the ones that stay are%s", each, g.said().c_str());
        CHECK(tvhair::fmServiceName(g.rds.info()) == "HITS", "RDS name in turns, each %d times: named \"%s\" at the end", each,
              tvhair::fmServiceName(g.rds.info()).c_str());
    }
    // a name that stays, then another one: the change across a reading (its
    // first pairs of the old name, the last ones of the new), then the second
    // pair lost twice - the pairs as they came twice the same are a mix of
    // both names then ("BATERN  ")
    {
        Groups g;
        g.name("ANTENNE ", 4);
        g.pair("ANTENNE ", 0);
        g.pair("ANTENNE ", 1);
        g.pair("BAYERN  ", 2);
        g.pair("BAYERN  ", 3);
        g.name("BAYERN  ", 2, 1);
        const bool mixed = g.ps.count("BATERN  ") > 0;
        g.name("BAYERN  ", 4);
        std::string ps;
        for (const auto& n : g.ps) ps += " \"" + n + "\"";
        std::printf("RDS name changed: the names of pairs%s; the ones that stay%s\n", ps.c_str(), g.said().c_str());
        CHECK(mixed, "RDS name changed: the case is not one that mixes the pairs");
        CHECK((g.statics == std::vector<std::string>{"ANTENNE ", "BAYERN  "}), "RDS name changed: the ones that stay are%s",
              g.said().c_str());
        g.longName("Bayern 3");
        g.longName("Bayern 3");
        CHECK(tvhair::fmServiceName(g.rds.info()) == "Bayern 3", "RDS: the long name does not win (\"%s\")",
              tvhair::fmServiceName(g.rds.info()).c_str());
    }
    // Samples lost before the demodulator in a group, twice: its blocks A
    // and B came, then those of another group from C on - the PS pair "ZZ"
    // of a group that is not of the name. Told (lost()): the half groups
    // are none, the blocks are found anew each time, and the name never has
    // the pair; not told, the decoder puts a group together of both each
    // time - the pair came twice the same and goes into the name
    for (bool told : {true, false}) {
        Groups g;
        g.name("ANTENNE ", 3);
        const uint64_t syncs = g.rds.stats().syncs;
        for (int twice = 0; twice < 2; twice++) {
            g.block(0, kPi);
            g.block(1, 0u << 12 | 10u << 5 | 1u);
            if (told) g.rds.lost();
            g.block(2, 0xE0CD);
            g.block(3, static_cast<unsigned>('Z') << 8 | 'Z');
            g.look();
        }
        g.name("ANTENNE ", 2);
        bool zz = false;
        for (const auto& n : g.ps) zz = zz || n.find("ZZ") != std::string::npos;
        std::printf("RDS, samples lost in a group, %s: the pair of the other group in the name %d; blocks found %llu times again\n",
                    told ? "told" : "not told", zz, static_cast<unsigned long long>(g.rds.stats().syncs - syncs));
        CHECK(zz != told, "RDS, samples lost in a group, %s: the pair of the other group %s in the name", told ? "told" : "not told",
              zz ? "is" : "is not");
        CHECK(!told || (g.rds.stats().syncs == syncs + 2 && g.rds.info().ps == "ANTENNE " && g.rds.info().pi == static_cast<int>(kPi)),
              "RDS, samples lost: the blocks not found again each time, or the name or PI gone");
    }

    // the service ID is the frequency's, before anything is received
    {
        tvhair::FmStream st;
        st.setStation(98400000, 0, 50e-6);
        CHECK(st.sid() == 9840 && tvhair::fmServiceId(100050000) == 10005 && tvhair::fmServiceId(87500000) == 8750,
              "service ID of 98.4 MHz %u", st.sid());
    }

    // all of it through the stream of a station: the PAT, the PMT and the
    // audio from the start, no SDT until RDS names the station - then its
    // long name in the first SDT - and on the PID of RDS the radio text,
    // RadioText Plus, the programme type and its name; the service is the
    // frequency's, also with RDS only from 4.5 s on. A station without a long
    // name: the name that stays in the first SDT, another one that stays in
    // a new version. A station without RDS: no SDT at all
    if (tvhair::radioAudioAvailable()) {
        auto names = [](const TsSays& t) {
            std::string out;
            for (const auto& v : t.names) out += " v" + std::to_string(v.first) + " \"" + v.second + "\"";
            return out.empty() ? std::string(" none") : out;
        };
        // each name in a version of its own
        auto versions = [](const TsSays& t) {
            for (size_t i = 1; i < t.names.size(); i++)
                if (t.names[i].first == t.names[i - 1].first || t.names[i].second == t.names[i - 1].second) return false;
            return true;
        };
        // put out at once: the PAT first, and the PAT, the PMT and audio before an SDT
        auto atOnce = [](const TsSays& t) { return t.first_pat == 0 && t.pat >= 3 && t.pmt >= 3 && t.audio >= 20; };
        auto said = [&](const char* what, const TsSays& t) {
            std::printf("streamer, %s: service %d; before the first SDT %d packets of the PAT, %d of the PMT, %d of audio; SDT%s\n",
                        what, t.service, t.pat, t.pmt, t.audio, names(t).c_str());
        };
        const Result r = run(4, 0, 0);
        std::string rds;
        for (size_t i = 0; i + 188 <= r.ts.size(); i += 188) {
            const uint8_t* p = reinterpret_cast<const uint8_t*>(r.ts.data()) + i;
            const int pid = (p[1] & 0x1F) << 8 | p[2];
            const size_t at = 4 + ((p[3] & 0x20) ? 1u + p[4] : 0u);
            if (at < 188 && pid == 0x1100) rds.append(reinterpret_cast<const char*>(p) + at, 188 - at);
        }
        const TsSays says = tsSays(r.ts);
        auto has = [](const std::string& in, const std::string& what) { return in.find(what) != std::string::npos; };
        const bool text = has(rds, "Hello RDS"), pty = has(rds, std::string("\x07\x00\x00\x0A", 4)),
                   ptyn = has(rds, std::string("\x3E\x00\x00", 3) + "TestType"), plus = has(rds, std::string("\x4B\xD7", 2));
        said("with a long name", says);
        std::printf("streamer: %zu bytes of TS; RDS: text %d, RT+ %d, PTY %d, PTYN %d\n", r.ts.size(), text, plus, pty, ptyn);
        CHECK(r.info.long_ps == "Radio Eins \xC3\x96" && r.info.ptyn == "TestType" && r.info.tags.size() == 2,
              "streamer: the signal itself is not decoded (long PS \"%s\", PTYN \"%s\", %zu tags)", r.info.long_ps.c_str(),
              r.info.ptyn.c_str(), r.info.tags.size());
        CHECK(text && plus && pty && ptyn, "streamer: not all of RDS is in the TS");
        CHECK(!says.names.empty() && says.names.front().second == "Radio Eins \xC3\x96" && says.names.back().second == says.names.front().second &&
                  versions(says),
              "streamer: the first SDT has not the long name:%s", names(says).c_str());
        CHECK(atOnce(says), "streamer: the PAT, PMT and audio do not come from the start, before the SDT");
        CHECK(says.service == 9990, "streamer: the service is %d, not 9990 (99.9 MHz)", says.service);
        const Result late = run(5, 0, 0);
        const TsSays late_says = tsSays(late.ts);
        said("RDS from 4.5 s on", late_says);
        CHECK(late.info.pi == static_cast<int>(kPi) && late_says.service == says.service,
              "streamer, RDS from 4.5 s on: service %d, with RDS from the start %d", late_says.service, says.service);
        CHECK(atOnce(late_says) && (late_says.names.empty() || late_says.names.front().second == "Radio Eins \xC3\x96"),
              "streamer, RDS from 4.5 s on: an SDT before the long name, or no audio before it:%s", names(late_says).c_str());
        // the name that stays (no long name)
        const TsSays ps = tsSays(run(3, 0, 0, 0, true).ts);
        said("the name that stays", ps);
        CHECK(ps.names.size() == 1 && ps.names.front().second == "RADIO  1" && atOnce(ps),
              "streamer: not the name that stays in the first SDT, or not the PAT, PMT and audio before it:%s", names(ps).c_str());
        // ... and another one that stays, from 4 s on: the first name is
        // logged as information, the one after it for debugging (a name sent
        // in turns renames the station every few seconds)
        logged.clear();
        tvhair::set_log_callback(keepLog);
        const TsSays change = tsSays(run(6, 0, 0).ts);
        tvhair::set_log_callback(nullptr);
        said("another name that stays from 4 s on", change);
        CHECK(change.names.size() == 2 && change.names[0].second == "RADIO  1" && change.names[1].second == "RADIO  2" &&
                  versions(change),
              "streamer: the other name that stays is not in a new version of the SDT:%s", names(change).c_str());
        const int first = loggedAs("is now \"RADIO  1\""), then = loggedAs("is now \"RADIO  2\"");
        std::printf("streamer: the first name logged at level %d, the next one at %d (information %d, debugging %d)\n", first, then,
                    static_cast<int>(tvhair::LogLevel::INFO), static_cast<int>(tvhair::LogLevel::DEBUG));
        CHECK(first == static_cast<int>(tvhair::LogLevel::INFO) && then == static_cast<int>(tvhair::LogLevel::DEBUG),
              "streamer: the first name is logged at level %d, the next one at %d", first, then);
        // no RDS: no SDT
        const TsSays none = tsSays(run(0, 0, 0, 0, true).ts);
        said("without RDS", none);
        CHECK(none.names.empty() && atOnce(none), "streamer: a station without RDS has an SDT, or no PAT, PMT and audio:%s",
              names(none).c_str());
    } else {
        std::printf("streamer: not tried, the library has no audio encoder\n");
    }
    // RDS that comes again after 45 s of noise on the multiplex (two cases in
    // which the frequency of the subcarrier ran off to pi a bit before)
    for (unsigned seed : {103u, 122u}) {
        RdsDecoder rds;
        std::mt19937 rng(seed);
        std::normal_distribution<float> g(0, 1);
        const double peak = rdsBitShape(0.25 / RdsDecoder::kBitRate);
        auto feed = [&](double seconds, double t0, bool with_rds) {
            std::vector<float> sign;
            int last = 0;
            for (int b : rdsBits(static_cast<int>(seconds * RdsDecoder::kBitRate / 104) + 2)) {
                last ^= b;
                sign.push_back(last ? 1.0f : -1.0f);
            }
            std::vector<float> mpx(1 << 16);
            const size_t n = static_cast<size_t>(seconds * FmDemod::kMpxRate);
            for (size_t at = 0; at < n; at += mpx.size()) {
                const size_t m = std::min(mpx.size(), n - at);
                for (size_t i = 0; i < m; i++) {
                    if (!with_rds) {
                        mpx[i] = 0.05f * g(rng);
                        continue;
                    }
                    const double t = static_cast<double>(at + i) / FmDemod::kMpxRate;
                    const double pos = t * RdsDecoder::kBitRate;
                    const long k0 = static_cast<long>(pos);
                    double v = 0;
                    for (long k = k0 - 1; k <= k0 + 2; k++)
                        if (k >= 0 && k < static_cast<long>(sign.size()))
                            v += sign[static_cast<size_t>(k)] * rdsBitShape((pos - static_cast<double>(k) - 0.5) / RdsDecoder::kBitRate);
                    mpx[i] = static_cast<float>(2 * M_PI * 2000.0 / FmDemod::kMpxRate * v / peak *
                                                    std::cos(2 * M_PI * 57000 * (t + t0) + 0.7) +
                                                0.002 * g(rng));
                }
                rds.feedMpx(mpx.data(), m);
            }
        };
        feed(5, 0, true);
        feed(45, 0, false);
        const uint64_t before = rds.stats().groups;
        feed(20, 1000, true);
        const uint64_t after = rds.stats().groups - before;
        std::printf("RDS after 45 s of noise (%u): %llu groups in 20 s\n", seed, static_cast<unsigned long long>(after));
        CHECK(after > 150, "RDS after 45 s of noise (%u): %llu groups in 20 s", seed, static_cast<unsigned long long>(after));
    }

    std::printf("%s\n", failures ? "FAILED" : "OK");
    return failures ? 1 : 0;
}
