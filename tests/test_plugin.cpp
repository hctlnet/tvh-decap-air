// The plugin as a host sees it: air.so (next to this program) loaded, its
// stages called through the ABI of tvh-decap.
//
// - The host of an instance is valid from its open() to its close() only,
//   as tvheadend gives one to each sub-mux and frees it with it: each host
//   here is freed right after the close of its instance, and what an
//   instance logs goes to its own host (under ASan a line to one that was
//   freed would be a use after free).
// - The probe of FM tells each station as soon as it is found, also one
//   that is found after a stronger one of a higher frequency (the scan
//   keeps its stations in the order of their frequency); and at the end
//   each once more, with what it is.
// - What a stage counted (stats()): dab-air with a DAB signal made here
//   (tests/dab_signal.hpp), whole and with samples cut out of it that the
//   numbers of the units tell - the units, the TS packets, the gap as one
//   thing lost, and no frames found anew for it (its length is known). An
//   FM station likewise:
//   its audio keeps the time line of the samples (the last audio frame has
//   the PTS it has without the cut), and what it counted.
//
// The FM and AM stages need an audio encoder: without libavcodec they are
// not tried.
//
// SPDX-License-Identifier: GPL-3.0-or-later
extern "C" {
#include <tvh_decap.h>
}

#include "dab_signal.hpp"

#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <dlfcn.h>
#include <random>
#include <string>
#include <vector>

static int failures = 0;
#define CHECK(c, ...)                         \
    do {                                      \
        if (!(c)) {                           \
            std::printf("FAIL: " __VA_ARGS__); \
            std::printf("\n");                \
            failures++;                       \
        }                                     \
    } while (0)

namespace {

constexpr uint32_t kRate = 2048000;

// A host that keeps what was logged to it; its context is itself
struct Host {
    decap_host_t h{};
    std::vector<std::string> lines;
    Host() {
        h.abi = TVH_DECAP_ABI;
        h.size = sizeof(h);
        h.ctx = this;
        h.log = log;
    }
    static void log(void* ctx, int, const char* fmt, ...) {
        char buf[512];
        va_list ap;
        va_start(ap, fmt);
        std::vsnprintf(buf, sizeof(buf), fmt, ap);
        va_end(ap);
        static_cast<Host*>(ctx)->lines.push_back(buf);
    }
};

const decap_stage_t* stageOf(const decap_stage_t* const* list, const char* name) {
    for (; list && *list; list++)
        if (!std::strcmp((*list)->name, name)) return *list;
    return nullptr;
}

// noise as a radio gives it, unsigned 8-bit I/Q
std::vector<uint8_t> noise(double seconds, unsigned seed) {
    std::vector<uint8_t> iq(2 * static_cast<size_t>(kRate * seconds));
    std::mt19937 rng(seed);
    std::normal_distribution<double> g(127.5, 6.0);
    for (auto& v : iq) v = static_cast<uint8_t>(std::max(0.0, std::min(255.0, std::floor(g(rng)))));
    return iq;
}

// FM stations (mono, a tone each) with noise: each from its start on (seconds)
struct Fm {
    double offset_hz, amplitude, from;
};
std::vector<uint8_t> fmSignal(double seconds, const std::vector<Fm>& fm, double noise_rms) {
    const size_t n = static_cast<size_t>(kRate * seconds);
    std::vector<uint8_t> iq(2 * n);
    std::vector<double> phase(fm.size(), 0.0);
    std::mt19937 rng(11);
    std::normal_distribution<double> g(0, noise_rms);
    for (size_t i = 0; i < n; i++) {
        const double t = static_cast<double>(i) / kRate;
        double re = g(rng), im = g(rng);
        for (size_t k = 0; k < fm.size(); k++) {
            const double m = 0.4 * std::sin(2 * M_PI * (1000 + 700 * static_cast<double>(k)) * t);
            phase[k] += 2 * M_PI * (fm[k].offset_hz + 75000 * m) / kRate;
            if (t < fm[k].from) continue;
            re += fm[k].amplitude * std::cos(phase[k]);
            im += fm[k].amplitude * std::sin(phase[k]);
        }
        iq[2 * i] = static_cast<uint8_t>(std::max(0.0, std::min(255.0, std::floor(re * 128 + 128))));
        iq[2 * i + 1] = static_cast<uint8_t>(std::max(0.0, std::min(255.0, std::floor(im * 128 + 128))));
    }
    return iq;
}

// what a probe found: the addresses while it was fed, and at its close with their info
struct Finds {
    bool closing = false;
    std::vector<std::string> fed, closed;
    static void found(void* o, const decap_found_t* f) {
        Finds* x = static_cast<Finds*>(o);
        std::string a = f->address ? f->address : "";
        if (x->closing) a += std::string(" ") + (f->info ? f->info : "-");
        (x->closing ? x->closed : x->fed).push_back(a);
    }
    bool fedHas(const char* a) const {
        for (const auto& f : fed)
            if (f == a) return true;
        return false;
    }
};

// The samples in units of 65536 bytes, each with the number of its first
// sample; cut: from that sample on n samples are lost (the numbers jump,
// as after a host that lost them). Returns the units fed
size_t feed(const decap_stage_t* s, void* inst, const std::vector<uint8_t>& iq, uint64_t centre, bool probe, size_t cut = 0,
            size_t n = 0) {
    decap_iq_t q{.centre_hz = centre, .rate = kRate, .format = DECAP_IQ_CU8, .sample = 0};
    size_t units = 0;
    for (size_t pos = 0; pos < iq.size();) {
        size_t len = std::min<size_t>(65536, iq.size() - pos);
        if (n > 0 && pos < 2 * cut && pos + len > 2 * cut) len = 2 * cut - pos;
        if (n > 0 && pos == 2 * cut) {
            pos += 2 * n;
            if (pos >= iq.size()) break;
            len = std::min<size_t>(65536, iq.size() - pos);
        }
        decap_unit_t u{};
        u.data = iq.data() + pos;
        u.len = len;
        q.sample = pos / 2;
        u.iq = &q;
        (probe ? s->probe_feed : s->feed)(inst, &u);
        pos += len;
        units++;
    }
    return units;
}

// what a stage gave: the TS packets, and of the audio of a station (PID
// 0x1000) the PTS of each PES
struct Ts {
    size_t packets = 0;
    std::vector<int64_t> pts;
    static void out(void* o, const decap_unit_t* u) {
        Ts* t = static_cast<Ts*>(o);
        for (size_t at = 0; at + 188 <= u->len; at += 188) {
            const uint8_t* p = u->data + at;
            t->packets++;
            const size_t pay = 4 + ((p[3] & 0x20) ? 1u + p[4] : 0u);
            if (((p[1] & 0x1F) << 8 | p[2]) != 0x1000 || !(p[1] & 0x40) || pay + 14 > 188) continue;
            const uint8_t* e = p + pay;
            if (e[0] != 0 || e[1] != 0 || e[2] != 1 || !(e[7] & 0x80)) continue;
            t->pts.push_back(static_cast<int64_t>(e[9] & 0x0E) << 29 | static_cast<int64_t>(e[10]) << 22 |
                             static_cast<int64_t>(e[11] & 0xFE) << 14 | static_cast<int64_t>(e[12]) << 7 | e[13] >> 1);
        }
    }
};

// DAB of mode I, 2.048 Msps, as 8-bit samples: one subchannel, `frames` frames of 96 ms
std::vector<uint8_t> dabSignal(int frames) {
    dabsignal::Transmitter tx;
    tx.told = tx.sent = {{0, 0, 864, 4}};
    std::vector<uint8_t> iq;
    for (int f = 0; f < frames; f++)
        for (const auto& v : tx.frame()) {
            iq.push_back(static_cast<uint8_t>(std::max(0.0f, std::min(255.0f, std::floor(v.real() * 128 + 128)))));
            iq.push_back(static_cast<uint8_t>(std::max(0.0f, std::min(255.0f, std::floor(v.imag() * 128 + 128)))));
        }
    return iq;
}

void noOut(void*, const decap_unit_t*) {}
void noFind(void*, const decap_found_t*) {}

bool logged(const Host& h, const char* what) {
    for (const auto& l : h.lines)
        if (l.find(what) != std::string::npos) return true;
    return false;
}

}  // namespace

int main(int, char** argv) {
    std::string path = argv[0];
    path = path.substr(0, path.rfind('/') + 1) + "air.so";
    void* lib = dlopen(path.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (!lib) {
        std::printf("FAIL: %s\n", dlerror());
        return 1;
    }
    using StagesFn = const decap_stage_t* const* (*)(int);
    const auto stages = reinterpret_cast<StagesFn>(dlsym(lib, "tvh_decap_stages"));
    const decap_stage_t* const* list = stages ? stages(TVH_DECAP_ABI) : nullptr;
    const decap_stage_t *dab = stageOf(list, "dab-air"), *fm = stageOf(list, "fm"), *am = stageOf(list, "am");
    CHECK(dab && fm && am, "the plugin has not the stages dab-air, fm and am");
    if (!dab || !fm || !am) return 1;

    const std::vector<uint8_t> second = noise(1.0, 3);

    // the host of each instance is freed after its close: dab-air, its
    // probe, then the stations
    {
        Host* h = new Host;
        void* d = dab->open(&h->h, "", noOut, nullptr);
        CHECK(d != nullptr, "dab-air does not open");
        if (d) {
            feed(dab, d, second, 223936000, false);
            dab->close(d);
        }
        delete h;
        h = new Host;
        void* p = dab->probe_open(&h->h, noFind, nullptr);
        if (p) {
            feed(dab, p, second, 223936000, true);
            dab->probe_close(p);
        }
        delete h;
    }
    bool stations = false;
    for (const decap_stage_t* s : {fm, am}) {
        const bool is_fm = s == fm;
        // a station the window does not have: said to the host of its instance
        Host* h = new Host;
        void* inst = s->open(&h->h, is_fm ? "khz=88000" : "khz=6000", noOut, nullptr);
        if (!inst) {
            delete h;
            continue;
        }
        stations = true;
        feed(s, inst, second, is_fm ? 100000000 : 15000000, false);
        CHECK(logged(*h, "is not in the window"), "%s: the station outside the window is not said to its host", s->name);
        s->close(inst);
        delete h;
        // ... and to the host of the next instance, when the first one is gone
        h = new Host;
        inst = s->open(&h->h, is_fm ? "khz=90000" : "khz=7000", noOut, nullptr);
        CHECK(inst != nullptr, "%s does not open a second time", s->name);
        if (inst) {
            feed(s, inst, second, is_fm ? 100000000 : 15000000, false);
            CHECK(logged(*h, "is not in the window"), "%s: the second station outside the window is not said to its host",
                  s->name);
            s->close(inst);
        }
        delete h;
    }
    if (!stations) std::printf("stations: not tried, the library has no audio encoder\n");

    // what dab-air counted: whole, and with 20000 samples cut out at sample
    // 1000000 (in the sixth frame)
    {
        const std::vector<uint8_t> iq = dabSignal(30);
        for (size_t n : {size_t(0), size_t(20000)}) {
            Host* h = new Host;
            Ts ts;
            void* d = dab->open(&h->h, "", Ts::out, &ts);
            if (!d) {
                delete h;
                continue;
            }
            const size_t units = feed(dab, d, iq, 223936000, false, 1000000, n);
            decap_stats_t st{};
            const int r = dab->stats ? dab->stats(d, &st) : -1;
            dab->close(d);
            delete h;
            std::printf("dab-air, %zu samples cut: %zu units, %zu TS packets; stats in %llu out %llu lost %llu errors %llu resyncs %llu\n",
                        n, units, ts.packets, static_cast<unsigned long long>(st.in), static_cast<unsigned long long>(st.out),
                        static_cast<unsigned long long>(st.lost), static_cast<unsigned long long>(st.errors),
                        static_cast<unsigned long long>(st.resyncs));
            CHECK(r == 0 && st.in == units && st.out == ts.packets && ts.packets > 0 && st.lost == (n ? 1u : 0u) && st.errors == 0 &&
                      st.resyncs == 0,
                  "dab-air, %zu samples cut: not what it counted", n);
        }
    }

    // the radio is tuned to another window while dab-air and its probe are
    // open: the block there is found anew (the probe tells it again), the
    // stage goes on giving packets, and what it counted does not go back
    {
        const std::vector<uint8_t> iq = dabSignal(14);
        Host* h = new Host;
        Finds finds;
        void* p = dab->probe_open(&h->h, Finds::found, &finds);
        if (p) {
            feed(dab, p, iq, 223936000, true);
            const size_t first = finds.fed.size();
            feed(dab, p, iq, 225648000, true);
            std::printf("dab-air probe, two windows: told %zu times in the first, %zu in all\n", first, finds.fed.size());
            // (the block of the first window once more with what it is when the window goes, then that of the second)
            CHECK(first == 1 && finds.fed.size() == 3, "dab-air probe: told %zu times in the first window, %zu in two", first,
                  finds.fed.size());
            dab->probe_close(p);
        }
        Ts ts;
        void* d = dab->open(&h->h, "", Ts::out, &ts);
        if (d) {
            decap_signal_t a{}, b{};
            decap_stats_t sa{}, sb{};
            feed(dab, d, iq, 223936000, false);
            const size_t first = ts.packets;
            const int ra = dab->signal(d, &a) | dab->stats(d, &sa);
            feed(dab, d, iq, 225648000, false);
            const int rb = dab->signal(d, &b) | dab->stats(d, &sb);
            std::printf("dab-air, two windows: %zu TS packets in the first, %zu in all; information blocks %llu, then %llu; resyncs %llu, then %llu\n",
                        first, ts.packets, static_cast<unsigned long long>(a.tc_block), static_cast<unsigned long long>(b.tc_block),
                        static_cast<unsigned long long>(sa.resyncs), static_cast<unsigned long long>(sb.resyncs));
            CHECK(ra == 0 && rb == 0 && first > 0 && ts.packets > first + first / 2, "dab-air, two windows: %zu TS packets, then %zu", first,
                  ts.packets);
            CHECK(a.tc_block > 0 && b.tc_block > a.tc_block + a.tc_block / 2 && b.tc_bit > a.tc_bit && sb.in > sa.in && sb.out > sa.out,
                  "dab-air, two windows: a counter went back");
            CHECK(sa.resyncs == 0 && sb.resyncs == 1, "dab-air, two windows: %llu resyncs, then %llu",
                  static_cast<unsigned long long>(sa.resyncs), static_cast<unsigned long long>(sb.resyncs));
            dab->close(d);
        }
        delete h;
    }

    // an FM station, whole and with half a second cut out: the last PES of
    // its audio has the same PTS (within a frame of MP2, 24 ms), and it
    // counted the gap
    if (stations) {
        const std::vector<uint8_t> iq = fmSignal(3.0, {{300000, 0.3, 0}}, 0.01);
        int64_t last[2] = {-1, -1};
        for (size_t n : {size_t(0), size_t(kRate / 2 + 77)}) {
            Host* h = new Host;
            Ts ts;
            void* inst = fm->open(&h->h, "khz=100300", Ts::out, &ts);
            if (!inst) {
                delete h;
                continue;
            }
            const size_t units = feed(fm, inst, iq, 100000000, false, 1228801, n);
            decap_stats_t st{};
            const int r = fm->stats ? fm->stats(inst, &st) : -1;
            fm->close(inst);
            // what the receiver tells as information reaches the host too
            CHECK(logged(*h, "is service 10030"), "fm: the station found is not told to its host");
            delete h;
            last[n ? 1 : 0] = ts.pts.empty() ? -1 : ts.pts.back();
            std::printf("fm, %zu samples cut: %zu units, %zu TS packets, %zu PES of audio, the last at PTS %lld; stats in %llu out "
                        "%llu lost %llu\n",
                        n, units, ts.packets, ts.pts.size(), static_cast<long long>(last[n ? 1 : 0]),
                        static_cast<unsigned long long>(st.in), static_cast<unsigned long long>(st.out),
                        static_cast<unsigned long long>(st.lost));
            CHECK(r == 0 && st.in == units && st.out == ts.packets && ts.packets > 0 && st.lost == (n ? 1u : 0u),
                  "fm, %zu samples cut: not what it counted", n);
        }
        CHECK(last[0] > 0 && std::llabs(last[1] - last[0]) <= 2160,
              "fm: the audio with the cut ends at PTS %lld, without it at %lld", static_cast<long long>(last[1]),
              static_cast<long long>(last[0]));
    }

    // the probe of FM in a window around 89 MHz: a strong station at 89.5
    // MHz, then one at 88.6 MHz that comes on later (found in a later
    // spectrum, and put before the first one in the list of the scan)
    {
        Host* h = new Host;
        Finds finds;
        void* p = fm->probe_open(&h->h, Finds::found, &finds);
        if (p) {
            const std::vector<uint8_t> iq = fmSignal(5.0, {{500000, 0.2, 0}, {-400000, 0.1, 1.1}}, 0.01);
            feed(fm, p, iq, 89000000, true);
            finds.closing = true;
            fm->probe_close(p);
            std::printf("FM probe: told while fed");
            for (const auto& f : finds.fed) std::printf(" %s", f.c_str());
            std::printf("; at the end");
            for (const auto& f : finds.closed) std::printf(" (%s)", f.c_str());
            std::printf("\n");
            CHECK(finds.fedHas("khz=89500") && finds.fedHas("khz=88600"), "FM probe: not each station told when it was found");
            CHECK(finds.fed.size() == 2, "FM probe: %zu stations told while fed, there are two", finds.fed.size());
            CHECK(finds.closed.size() == 2 && finds.closed[0] == "khz=88600 mono" && finds.closed[1] == "khz=89500 mono",
                  "FM probe: the stations are not told once more at the end");
        }
        delete h;
    }

    dlclose(lib);
    std::printf("%s\n", failures ? "FAILED" : "all checks passed");
    return failures ? 1 : 0;
}
