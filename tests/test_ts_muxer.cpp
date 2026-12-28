// The TS writer of FM and AM: audio frames of many sizes, each in a PES of
// its own, come out as packets of 188 bytes whose payloads are the PES and
// nothing else - a PES shorter than a packet is stuffed in the adaptation
// field, also in the first packet with the PCR - with the continuity
// counters without a gap.
//
// A service without a name is in the PAT with its PMT from the start, but
// no SDT goes out for it; its first name comes in the first SDT, with the
// next PAT. A new name goes out in a new version of the SDT (a host reads
// the SDT again only when its version changes), the same name again makes
// none. A service named from the start has its SDT from the start.
//
// The RadioText of a service changes the A/B flag (UECP: bit 0 of the
// configuration) when it goes out first, not when it is sent again; tags of
// RadioText Plus that a station withdraws while its text stays are
// followed by a group without tags.
//
// SPDX-License-Identifier: GPL-3.0-or-later
#include "../src/ts/ts_muxer.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

using namespace tvhair;

static int failures = 0;
#define CHECK(c, ...)                         \
    do {                                      \
        if (!(c)) {                           \
            std::printf("FAIL: " __VA_ARGS__); \
            std::printf("\n");                \
            failures++;                       \
        }                                     \
    } while (0)

// the SDT sections of a TS (each in one packet, as the muxer writes them):
// where each is in the TS (byte), its version and the name of its first service
struct Sdt {
    size_t at;
    int version;
    std::string name;
};
static std::vector<Sdt> sdts(const std::vector<uint8_t>& ts) {
    std::vector<Sdt> out;
    for (size_t at = 0; at + 188 <= ts.size(); at += 188) {
        const uint8_t* p = ts.data() + at;
        if (((p[1] & 0x1F) << 8 | p[2]) != 0x11 || !(p[1] & 0x40)) continue;
        const size_t pay = 4 + ((p[3] & 0x20) ? 1u + p[4] : 0u);
        if (pay >= 188 || pay + 1 + p[pay] + 22 > 188) continue;
        const uint8_t* sec = p + pay + 1 + p[pay];
        if (sec[0] != 0x42) continue;
        const int version = (sec[5] >> 1) & 0x1F;
        // the first service: its descriptors after 5 bytes, the service descriptor first
        const uint8_t* d = sec + 11 + 5;
        if (d[0] != 0x48) continue;
        const uint8_t* name = d + 4 + d[3];
        if (name + 1 + name[0] > p + 188) continue;
        out.push_back({at, version, std::string(reinterpret_cast<const char*>(name + 1), name[0])});
    }
    return out;
}

// packets of a PID
static int packets(const std::vector<uint8_t>& ts, int pid) {
    int n = 0;
    for (size_t at = 0; at + 188 <= ts.size(); at += 188) n += ((ts[at + 1] & 0x1F) << 8 | ts[at + 2]) == pid;
    return n;
}

// A muxer with one service of that name, the time line in steps of 30 ms
struct Timed {
    TsMuxer mux;
    std::vector<uint8_t> ts;
    int64_t pts = 90000;
    std::vector<std::pair<size_t, int64_t>> marks;    // the TS up to here was out before pts

    explicit Timed(const std::string& name) {
        mux.setOutput([this](const uint8_t* d, size_t n) { ts.insert(ts.end(), d, d + n); });
        mux.setStream(9840, "FM");
        TsService svc{};
        svc.sid = 9840;
        svc.pmt_pid = 0x0100;
        svc.audio_pid = 0x1000;
        svc.name = name;
        mux.addService(svc);
    }
    void seconds(double s) {
        for (const int64_t end = pts + static_cast<int64_t>(s * 90000); pts < end; pts += 2700) {
            marks.emplace_back(ts.size(), pts);
            mux.tick(pts);
        }
    }
    // the time of a byte of the TS
    int64_t when(size_t at) const {
        int64_t t = -1;
        for (const auto& m : marks)
            if (m.first <= at) t = m.second;
        return t;
    }
};

static void sdtVersions() {
    Timed t("");
    t.seconds(2);
    const size_t unnamed = t.ts.size();
    const int pat = packets(t.ts, 0), pmt = packets(t.ts, 0x100), sdt_unnamed = static_cast<int>(sdts(t.ts).size());
    const int64_t named_at = t.pts;
    t.mux.updateServiceLabel(9840, "ANTENNE");
    t.seconds(2);
    t.mux.updateServiceLabel(9840, "ANTENNE");     // the same: no new version
    t.seconds(2);
    t.mux.updateServiceLabel(9840, "BAYERN");
    t.seconds(2);
    // the names one after the other, each with its version
    const std::vector<Sdt> all = sdts(t.ts);
    std::vector<std::pair<int, std::string>> runs;
    for (const auto& v : all)
        if (runs.empty() || runs.back() != std::make_pair(v.version, v.name)) runs.emplace_back(v.version, v.name);
    std::string said;
    for (const auto& r : runs) said += " v" + std::to_string(r.first) + " \"" + r.second + "\"";
    const double first_ms = all.empty() ? -1 : (t.when(all.front().at) - named_at) / 90.0;
    std::printf("SDT: none in 2 s without a name (%d PAT, %d PMT, %d SDT, %zu bytes);%s; the first %.0f ms after the name\n", pat,
                pmt, sdt_unnamed, unnamed, said.c_str(), first_ms);
    CHECK(sdt_unnamed == 0 && pat >= 8 && pmt >= 8, "SDT: %d SDT, %d PAT, %d PMT in 2 s without a name", sdt_unnamed, pat, pmt);
    CHECK(runs.size() == 2 && runs[0].second == "ANTENNE" && runs[1].second == "BAYERN", "SDT: not the names one after the other:%s",
          said.c_str());
    CHECK(runs.size() == 2 && runs[1].first != runs[0].first, "SDT: a new name without a new version:%s", said.c_str());
    CHECK(first_ms >= 0 && first_ms <= 300, "SDT: the first %.0f ms after the name, not with the next PAT", first_ms);
    // a service named from the start
    Timed am("6155 kHz");
    am.seconds(1);
    const std::vector<Sdt> am_sdts = sdts(am.ts);
    CHECK(!am_sdts.empty() && am_sdts.front().name == "6155 kHz" && am.when(am_sdts.front().at) == 90000,
          "SDT: a service named from the start has none at the start");
}

static void radioText() {
    TsMuxer mux;
    std::vector<uint8_t> ts;
    mux.setOutput([&](const uint8_t* d, size_t n) { ts.insert(ts.end(), d, d + n); });
    mux.setStream(1, "FM");
    TsService svc{};
    svc.sid = 1;
    svc.pmt_pid = 0x100;
    svc.audio_pid = 0x200;
    svc.rds_pid = 0x1100;
    mux.addService(svc);
    int64_t pts = 90000;
    const std::vector<uint8_t> frame(200, 0x55);
    auto run = [&](int seconds) {
        for (int64_t end = pts + seconds * 90000; pts < end; pts += 2160) mux.feedAudioFrame(1, frame.data(), frame.size(), pts);
    };
    auto find = [&](const std::vector<uint8_t>& what, size_t from) {
        for (size_t i = from; i + what.size() <= ts.size(); i++)
            if (std::equal(what.begin(), what.end(), ts.begin() + static_cast<std::ptrdiff_t>(i))) return i;
        return ts.size();
    };
    const std::vector<uint8_t> group = {0x46, 0x08, 0x4B, 0xD7}, none = {0x46, 0x08, 0x4B, 0xD7, 0, 0, 0, 0, 0, 0};
    const std::string text = "Hello RDS";
    auto flags = [&](size_t from) {   // bit 0 of the configuration of each RadioText message with that text
        std::vector<uint8_t> head = {0x0A, 0x00, 0x00, static_cast<uint8_t>(1 + text.size())};
        std::string out;
        for (size_t p = from; (p = find(head, p)) < ts.size(); p++)
            if (find({text.begin(), text.end()}, p) == p + 5) out += static_cast<char>('0' + (ts[p + 4] & 1));
        return out;
    };
    mux.setRadioText(1, text);
    mux.setRadioTextPlus(1, text, {}, false, false);
    run(5);
    CHECK(find(group, 0) == ts.size(), "RT+ of a station that has no tags");
    mux.setRadioTextPlus(1, text, {{4, 0, 4}, {1, 6, 2}}, false, true);
    run(8);
    const std::string f = flags(0);
    CHECK(f.size() >= 4 && f[0] == '1' && f.find('1', 1) == std::string::npos,
          "the A/B flag is to be changed by the first message of a text alone: %s", f.c_str());
    CHECK(find(group, 0) < ts.size() && find(none, 0) == ts.size(), "the tags of the text are not in the TS");
    const size_t mark = ts.size();
    mux.setRadioTextPlus(1, text, {}, false, false);
    run(8);
    size_t with = 0, without = 0;
    for (size_t p = mark; (p = find(group, p)) < ts.size(); p++) (find(none, p) == p ? without : with)++;
    CHECK(with == 0 && without >= 2, "tags withdrawn: %zu groups with tags after that, %zu without", with, without);
    const std::string again = flags(mark);
    CHECK(again.find('1') == std::string::npos, "the text stayed, but the A/B flag is changed: %s", again.c_str());
}

int main() {
    sdtVersions();
    constexpr uint16_t kAudioPid = 0x1000;
    std::vector<uint8_t> ts;
    TsMuxer mux;
    mux.setOutput([&ts](const uint8_t* d, size_t n) { ts.insert(ts.end(), d, d + n); });
    mux.setStream(1, "Test");
    TsService svc{};
    svc.sid = 1;
    svc.pmt_pid = 0x0100;
    svc.audio_pid = kAudioPid;
    svc.name = "Test";
    svc.dabplus = true;
    mux.addService(svc);

    // frames 60 ms apart: from the third on each is a PES of its own (the
    // first two go into one); sizes around what fits into the packet with
    // the PCR (176 bytes after the adaptation field, 14 of them the PES
    // header)
    const size_t sizes[] = {40, 40, 1, 2, 15, 45, 86, 147, 148, 161, 162, 163, 170, 300, 333, 1000, 1, 161, 162, 7};
    std::vector<uint8_t> audio;
    unsigned r = 7;
    int64_t pts = 90000;
    for (size_t n : sizes) {
        std::vector<uint8_t> f(n);
        for (auto& b : f) {
            r = r * 1103515245u + 12345u;
            b = static_cast<uint8_t>(r >> 16);
        }
        mux.feedAudioFrame(static_cast<uint16_t>(1), f.data(), f.size(), pts);
        audio.insert(audio.end(), f.begin(), f.end());
        pts += 5400;
    }

    CHECK(ts.size() % 188 == 0, "%zu bytes of TS", ts.size());
    std::vector<std::vector<uint8_t>> pes;
    std::vector<uint8_t> got;     // the audio of the PES, one after the other
    int cc = -1, pcrs = 0, starts = 0;
    for (size_t at = 0; at + 188 <= ts.size(); at += 188) {
        const uint8_t* p = ts.data() + at;
        CHECK(p[0] == 0x47, "packet %zu: no sync byte", at / 188);
        const uint16_t pid = static_cast<uint16_t>((p[1] & 0x1F) << 8 | p[2]);
        if (pid != kAudioPid) continue;
        const int afc = (p[3] >> 4) & 3;
        size_t payload = 4;
        if (afc & 2) {
            CHECK(p[4] <= 183, "packet %zu: adaptation field of %u bytes", at / 188, p[4]);
            payload = 5 + p[4];
            if (p[4] > 0 && (p[5] & 0x10)) pcrs++;
            // what is after the flags (and the PCR) is stuffing
            for (size_t i = (p[4] > 0 && (p[5] & 0x10)) ? 12 : 6; i < payload; i++)
                CHECK(p[i] == 0xFF, "packet %zu: byte %zu of the adaptation field is not stuffing", at / 188, i);
        }
        CHECK(afc & 1, "packet %zu of the audio has no payload", at / 188);
        CHECK(cc < 0 || (p[3] & 0x0F) == ((cc + 1) & 0x0F), "packet %zu: continuity counter %d after %d", at / 188, p[3] & 0x0F, cc);
        cc = p[3] & 0x0F;
        if (p[1] & 0x40) {
            starts++;
            pes.emplace_back();
            CHECK(p[5] & 0x10, "packet %zu: a PES starts without a PCR", at / 188);
        }
        if (!pes.empty()) pes.back().insert(pes.back().end(), p + payload, p + 188);
    }
    for (size_t i = 0; i < pes.size(); i++) {
        const std::vector<uint8_t>& e = pes[i];
        CHECK(e.size() >= 14 && e[0] == 0 && e[1] == 0 && e[2] == 1, "PES %zu: no start code", i);
        if (e.size() < 14) continue;
        const size_t len = static_cast<size_t>(e[4] << 8 | e[5]);
        CHECK(len + 6 == e.size(), "PES %zu: %zu bytes in the packets, its length says %zu", i, e.size(), len + 6);
        got.insert(got.end(), e.begin() + 14, e.end());
    }
    CHECK(got == audio, "the audio of the PES is not the audio that went in (%zu bytes, %zu in)", got.size(), audio.size());
    CHECK(pcrs == starts && starts == static_cast<int>(sizeof(sizes) / sizeof(sizes[0])) - 1,
          "%d PES, %d PCRs, for %zu frames", starts, pcrs, sizeof(sizes) / sizeof(sizes[0]));

    radioText();

    std::printf("%d PES of audio, %zu bytes\n", starts, got.size());
    if (failures) {
        std::printf("%d checks failed\n", failures);
        return 1;
    }
    std::printf("all checks passed\n");
    return 0;
}
