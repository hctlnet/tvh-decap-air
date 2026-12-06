// DAB from the air: a signal made here (tests/dab_signal.hpp) through the
// whole receiver, as dab-air runs it (all subchannels decoded).
//
// - a clean ensemble: each ETI frame is well formed, has the FIC of its CIF
//   and the logical frames that were sent in it
// - FIG 0/1 with two subchannels on the same 864 CUs: the ETI frames stay
//   in their bounds (the organisation keeps one of them)
// - a reconfiguration that gives the CUs of a subchannel to a new one: the
//   old one goes at once
// - a subchannel that FIG 0/1 no longer names: it goes after a while
// - an information block that came wrong but passed its CRC, with a
//   subchannel over all the others: they are back with their next FIG 0/1
// - a frequency offset that moves over the edge of half a carrier spacing
//   (a stick that warms up): the receiver follows it
// - a receiver whose clock is 100 ppm off (a stick without TCXO): the
//   carriers that the drift turns are turned back, every logical frame
//   comes right, and the clock is said with its sign
// - a frame lost in a fade: the logical frames it had bits of are decoded
//   without them, none is put together from CIFs before and after it; two
//   or three lost in a signal with noise: the logical frames that lost more
//   than their code can do without are empty, none is wrong; a longer
//   fade, with the sync lost: the decoders start anew
// - samples lost before the receiver, and said (DECAP_UNIT_GAP): the
//   frames are found anew, no logical frame is wrong; said with their
//   number: the frames go on in their raster, nothing starts anew
//
// SPDX-License-Identifier: GPL-3.0-or-later
#include "dab_signal.hpp"
#include "../src/rx/receiver.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <random>
#include <set>

using namespace dabsignal;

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

// The receiver with a transmitter, and what came out of it
struct Run {
    Transmitter tx;
    std::unique_ptr<ClockOff> clock;         // the receiver's clock, when it is off
    AirReceiver rx;
    std::map<long, std::set<int>> sent_at;   // the subchannels sent in each CIF
    long frames = 0, bad = 0;                // ETI frames, of them not well formed
    long good = 0, zero = 0, stale = 0, wrong = 0, fic_wrong = 0;   // the streams in them
    int last_nst = -1;
    std::set<int> last_ids;

    Run() {
        rx.wantAll();
        rx.setEtiCallback([this](const uint8_t* f, size_t len) { take(f, len); });
    }

    void frame() {
        for (int b = 0; b < kCifsPerFrame; b++) {
            std::set<int>& ids = sent_at[tx.frames() * kCifsPerFrame + b];
            for (const Sub& s : tx.sent) ids.insert(s.id);
        }
        const std::vector<cf> x = clock ? clock->take(tx.frame()) : tx.frame();
        rx.feed(x.data(), x.size());
    }
    void frames_(int n) {
        for (int i = 0; i < n; i++) frame();
    }
    // a frame of which n samples from at on were lost before the receiver
    // (the host lost them): tell says so to the receiver
    // ... and with how many they were (known), as a host does that numbers its samples
    void cut(size_t at, size_t n, bool tell, bool known = false) {
        for (int b = 0; b < kCifsPerFrame; b++) {
            std::set<int>& ids = sent_at[tx.frames() * kCifsPerFrame + b];
            for (const Sub& s : tx.sent) ids.insert(s.id);
        }
        const std::vector<cf> x = tx.frame();
        rx.feed(x.data(), at);
        if (tell) rx.lost(known ? static_cast<int64_t>(n) : -1);
        rx.feed(x.data() + at + n, x.size() - at - n);
    }
    // frames sent that the receiver gets as noise (a fade)
    void lose(int n) {
        std::mt19937 rng(17);
        std::normal_distribution<float> g(0, 0.18f);
        for (int i = 0; i < n; i++) {
            for (int b = 0; b < kCifsPerFrame; b++) {
                std::set<int>& ids = sent_at[tx.frames() * kCifsPerFrame + b];
                for (const Sub& s : tx.sent) ids.insert(s.id);
            }
            std::vector<cf> x = tx.frame();
            for (auto& v : x) v = cf(g(rng), g(rng));
            rx.feed(x.data(), x.size());
        }
    }

    void take(const uint8_t* f, size_t len) {
        frames++;
        Eti e;
        const char* why = nullptr;
        if (!parseEti(f, len, e, &why)) {
            if (bad++ < 3) std::printf("  ETI frame %ld: %s\n", frames, why);
            return;
        }
        last_nst = e.nst;
        last_ids.clear();
        const std::vector<uint8_t>* fic = tx.ficOf(e.cif);
        const uint8_t* mst = f + 8 + 4 * e.nst + 4;
        if (!fic || !std::equal(fic->begin(), fic->end(), mst)) fic_wrong++;
        for (const Eti::Stream& s : e.streams) {
            last_ids.insert(s.id);
            const size_t n = static_cast<size_t>(s.stl) * 8;
            if (std::all_of(s.data, s.data + n, [](uint8_t b) { return b == 0; })) {
                zero++;
            } else if (!sentWhole(s.id, e.cif)) {
                stale++;
            } else {
                const std::vector<uint8_t> want = logicalFrame(s.id, e.cif, n);
                if (std::equal(want.begin(), want.end(), s.data)) good++;
                else wrong++;
            }
        }
    }

    // the logical frame of a subchannel was sent: in all the 16 CIFs it is spread over
    bool sentWhole(int id, long cif) {
        for (long c = cif; c < cif + 16; c++)
            if (!sent_at[c].count(id)) return false;
        return true;
    }

    std::set<int> organisation() const {
        std::set<int> ids;
        for (const Subchannel& s : rx.subchannels()) ids.insert(s.id);
        return ids;
    }
};

std::string idsText(const std::set<int>& ids) {
    std::string t;
    for (int i : ids) t += (t.empty() ? "" : " ") + std::to_string(i);
    return "{" + t + "}";
}

}  // namespace

int main() {
    const std::vector<Sub> ensemble = {{1, 0, 54, 3}, {2, 54, 84, 3}, {3, 138, 54, 3}};

    // a clean ensemble
    {
        Run r;
        r.tx.told = r.tx.sent = ensemble;
        r.frames_(40);
        std::printf("clean: %ld ETI frames, %ld streams right, %ld empty, %ld wrong, %ld FIC wrong\n", r.frames, r.good,
                    r.zero, r.wrong, r.fic_wrong);
        CHECK(r.frames >= 100, "clean: only %ld ETI frames", r.frames);
        CHECK(r.bad == 0 && r.wrong == 0 && r.stale == 0 && r.zero == 0 && r.fic_wrong == 0,
              "clean: %ld frames not well formed, %ld streams wrong, %ld stale, %ld empty, %ld FICs wrong", r.bad, r.wrong,
              r.stale, r.zero, r.fic_wrong);
        CHECK(r.good == 3 * r.frames, "clean: %ld streams right of %ld", r.good, 3 * r.frames);
        CHECK(r.organisation() == std::set<int>({1, 2, 3}), "clean: organisation %s", idsText(r.organisation()).c_str());
        const AirReceiver::Stats st = r.rx.stats();
        CHECK(st.fic.fib_errors == 0 && st.ofdm.sync_losses == 0, "clean: %llu FIBs wrong, %llu sync losses",
              static_cast<unsigned long long>(st.fic.fib_errors), static_cast<unsigned long long>(st.ofdm.sync_losses));
    }

    // two subchannels on all the CUs: one of them is kept
    {
        Run r;
        r.tx.told = {{0, 0, 864, 4}, {1, 0, 864, 4}};
        r.frames_(25);
        std::printf("overlapping: %ld ETI frames (%ld not well formed), organisation %s\n", r.frames, r.bad,
                    idsText(r.organisation()).c_str());
        CHECK(r.bad == 0, "overlapping: %ld ETI frames not well formed", r.bad);
        CHECK(r.organisation().size() == 1, "overlapping: organisation %s", idsText(r.organisation()).c_str());
    }

    // a reconfiguration: the CUs of subchannel 0 to the new subchannel 1
    {
        Run r;
        r.tx.told = r.tx.sent = {{0, 0, 864, 4}};
        r.frames_(20);
        r.tx.told = r.tx.sent = {{1, 0, 864, 4}};
        r.frames_(20);
        std::printf("reconfigured: %ld ETI frames, %ld streams right, %ld empty, %ld stale, %ld wrong; organisation %s\n",
                    r.frames, r.good, r.zero, r.stale, r.wrong, idsText(r.organisation()).c_str());
        CHECK(r.bad == 0 && r.wrong == 0, "reconfigured: %ld ETI frames not well formed, %ld streams wrong", r.bad, r.wrong);
        CHECK(r.organisation() == std::set<int>({1}), "reconfigured: organisation %s", idsText(r.organisation()).c_str());
        CHECK(r.last_ids == std::set<int>({1}), "reconfigured: the last ETI frame has %s", idsText(r.last_ids).c_str());
    }

    // subchannel 2 is not named any more: it goes, the others go on
    {
        Run r;
        r.tx.told = r.tx.sent = ensemble;
        r.frames_(20);
        r.tx.told = r.tx.sent = {ensemble[0], ensemble[2]};
        r.frames_(70);
        std::printf("one less: %ld ETI frames, %ld streams right, %ld empty, %ld stale, %ld wrong; organisation %s\n",
                    r.frames, r.good, r.zero, r.stale, r.wrong, idsText(r.organisation()).c_str());
        CHECK(r.bad == 0 && r.wrong == 0, "one less: %ld ETI frames not well formed, %ld streams wrong", r.bad, r.wrong);
        CHECK(r.organisation() == std::set<int>({1, 3}), "one less: organisation %s", idsText(r.organisation()).c_str());
        CHECK(r.last_ids == std::set<int>({1, 3}) && r.last_nst == 2, "one less: the last ETI frame has %s",
              idsText(r.last_ids).c_str());
    }

    // one frame names a subchannel over all CUs as well (a FIB that came
    // wrong and passed its CRC): the ensemble is back with its next FIG 0/1
    {
        Run r;
        r.tx.told = r.tx.sent = ensemble;
        r.frames_(20);
        r.tx.told.push_back({9, 0, 864, 4});
        r.frames_(1);
        r.tx.told = ensemble;
        r.frames_(30);
        std::printf("phantom: %ld ETI frames, %ld streams right, %ld empty, %ld stale, %ld wrong; organisation %s\n",
                    r.frames, r.good, r.zero, r.stale, r.wrong, idsText(r.organisation()).c_str());
        CHECK(r.bad == 0 && r.wrong == 0, "phantom: %ld ETI frames not well formed, %ld streams wrong", r.bad, r.wrong);
        CHECK(r.organisation() == std::set<int>({1, 2, 3}), "phantom: organisation %s", idsText(r.organisation()).c_str());
        CHECK(r.last_ids == std::set<int>({1, 2, 3}), "phantom: the last ETI frame has %s", idsText(r.last_ids).c_str());
    }

    // the offset from 300 to 900 Hz in 6 s: over the 500 Hz where the
    // fraction of a carrier spacing goes from + to -
    {
        Run r;
        r.tx.told = r.tx.sent = ensemble;
        r.tx.offset_hz = 300;
        r.tx.drift_hz = 100;
        r.frames_(63);
        const AirReceiver::Stats st = r.rx.stats();
        std::printf("offset 300 to 900 Hz: %ld ETI frames, %ld streams right, %ld wrong; %llu sync losses, %.0f Hz at the end\n",
                    r.frames, r.good, r.wrong, static_cast<unsigned long long>(st.ofdm.sync_losses), st.ofdm.cfo_hz);
        CHECK(st.ofdm.sync_losses == 0, "moving offset: %llu sync losses", static_cast<unsigned long long>(st.ofdm.sync_losses));
        CHECK(r.bad == 0 && r.wrong == 0 && r.good == 3 * r.frames && r.frames >= 220,
              "moving offset: %ld ETI frames, %ld streams right, %ld wrong", r.frames, r.good, r.wrong);
        CHECK(std::fabs(st.ofdm.cfo_hz - 900) < 30, "moving offset: %.0f Hz at the end, it is 900", st.ofdm.cfo_hz);
    }

    // the clock of the receiver 100 ppm fast and slow
    for (double ppm : {100.0, -100.0}) {
        Run r;
        r.tx.told = r.tx.sent = ensemble;
        r.clock = std::make_unique<ClockOff>(ppm);
        r.frames_(40);
        const AirReceiver::Stats st = r.rx.stats();
        const double ber = st.fic.bits ? static_cast<double>(st.fic.bit_errors) / static_cast<double>(st.fic.bits) : 1;
        std::printf("clock %+.0f ppm: %ld ETI frames, %ld streams right, %ld wrong; FIC BER %.1e, the clock %+.1f ppm\n", ppm,
                    r.frames, r.good, r.wrong, ber, st.ofdm.clock_ppm);
        CHECK(r.bad == 0 && r.wrong == 0 && r.good == 3 * r.frames && r.frames >= 120,
              "clock %+.0f ppm: %ld ETI frames, %ld streams right, %ld wrong", ppm, r.frames, r.good, r.wrong);
        CHECK(ber < 1e-3, "clock %+.0f ppm: FIC BER %.1e", ppm, ber);
        CHECK(std::fabs(st.ofdm.clock_ppm - ppm) < 5, "clock %+.0f ppm: said to be %+.1f ppm", ppm, st.ofdm.clock_ppm);
    }

    // a frame lost, then five (the sync goes and comes again)
    for (int gap : {1, 5}) {
        Run r;
        r.tx.told = r.tx.sent = ensemble;
        r.frames_(25);
        r.lose(gap);
        r.frames_(25);
        const AirReceiver::Stats st = r.rx.stats();
        std::printf("%d frame%s lost: %ld ETI frames, %ld streams right, %ld empty, %ld wrong; %llu sync losses\n", gap,
                    gap > 1 ? "s" : "", r.frames, r.good, r.zero, r.wrong, static_cast<unsigned long long>(st.ofdm.sync_losses));
        CHECK(r.bad == 0 && r.wrong == 0 && r.zero == 0, "%d frames lost: %ld ETI frames not well formed, %ld streams wrong, %ld empty",
              gap, r.bad, r.wrong, r.zero);
        CHECK(r.good == 3 * r.frames && r.frames >= (gap == 1 ? 160 : 140), "%d frames lost: %ld ETI frames, %ld streams right", gap,
              r.frames, r.good);
    }

    // One, two and three frames lost in a signal with noise (11 dB), the
    // sync kept. The subchannels have a code of rate 1/2: with a quarter of
    // a logical frame lost it is decoded all the same, with half of it or
    // more nothing is left to put the noise right - such a frame is given
    // as none (its place is empty), not as what the decoder made of it
    for (int gap : {1, 2, 3}) {
        Run r;
        r.tx.told = r.tx.sent = ensemble;
        r.tx.noise = 0.05;
        r.frames_(25);
        r.lose(gap);
        r.frames_(25);
        const AirReceiver::Stats st = r.rx.stats();
        std::printf("%d frame%s lost in noise: %ld ETI frames, %ld streams right, %ld empty, %ld wrong; %llu sync losses\n", gap,
                    gap > 1 ? "s" : "", r.frames, r.good, r.zero, r.wrong, static_cast<unsigned long long>(st.ofdm.sync_losses));
        CHECK(st.ofdm.sync_losses == 0, "%d frames lost in noise: the sync was lost, the case is another one", gap);
        CHECK(r.bad == 0 && r.wrong == 0, "%d frames lost in noise: %ld ETI frames not well formed, %ld streams wrong", gap, r.bad,
              r.wrong);
        CHECK(gap == 1 ? r.zero == 0 : r.zero > 0, "%d frames lost in noise: %ld streams empty", gap, r.zero);
        CHECK(r.good + r.zero == 3 * r.frames && r.frames >= 150, "%d frames lost in noise: %ld ETI frames, %ld streams right, %ld empty",
              gap, r.frames, r.good, r.zero);
    }

    // 20000 samples lost in the middle of a frame (after its phase reference)
    for (bool tell : {false, true}) {
        Run r;
        r.tx.told = r.tx.sent = ensemble;
        r.frames_(25);
        r.cut(60000, 20000, tell);
        r.frames_(25);
        std::printf("samples lost%s: %ld ETI frames, %ld streams right, %ld empty, %ld wrong\n", tell ? " and said" : "", r.frames,
                    r.good, r.zero, r.wrong);
        if (tell)
            CHECK(r.bad == 0 && r.wrong == 0 && r.zero == 0 && r.good == 3 * r.frames && r.frames >= 140,
                  "samples lost and said: %ld ETI frames, %ld streams right, %ld wrong, %ld empty", r.frames, r.good, r.wrong, r.zero);
    }

    // ... and said with their number: the frames go on in their raster, the
    // one frame that has the gap is CIFs that were lost (as a fade of one
    // frame), and nothing starts anew - no sync lost, and every frame that
    // was received gives its ETI frames (168 here; found anew: 140 and more
    // is all that is asked above). In the middle of a frame,
    // across the end of one, and a gap of two frames and a bit
    {
        struct Case {
            const char* what;
            size_t at, n;
            long frames;
        };
        for (const Case& c : {Case{"in a frame", 60000, 20000, 166}, Case{"across the end of a frame", 190000, 20000, 166},
                              Case{"of two frames and more", 60000, 2 * 196608 + 5000, 166}}) {
            Run r;
            r.tx.told = r.tx.sent = ensemble;
            r.frames_(25);
            // (the frames the gap runs over are sent, and not received)
            std::vector<cf> x;
            const size_t whole = c.at + c.n;
            for (size_t have = 0; have < whole + 1; have += kFrame) {
                for (int b = 0; b < kCifsPerFrame; b++) {
                    std::set<int>& ids = r.sent_at[r.tx.frames() * kCifsPerFrame + b];
                    for (const Sub& s : r.tx.sent) ids.insert(s.id);
                }
                const std::vector<cf> f = r.tx.frame();
                x.insert(x.end(), f.begin(), f.end());
            }
            r.rx.feed(x.data(), c.at);
            r.rx.lost(static_cast<int64_t>(c.n));
            r.rx.feed(x.data() + whole, x.size() - whole);
            r.frames_(25);
            const AirReceiver::Stats st = r.rx.stats();
            std::printf("samples lost %s, with their number: %ld ETI frames, %ld streams right, %ld empty, %ld wrong; %llu sync losses\n",
                        c.what, r.frames, r.good, r.zero, r.wrong, static_cast<unsigned long long>(st.ofdm.sync_losses));
            CHECK(st.ofdm.sync_losses == 0 && st.ofdm.syncs == 1, "samples lost %s: the frames were found anew (%llu times)", c.what,
                  static_cast<unsigned long long>(st.ofdm.syncs));
            CHECK(r.bad == 0 && r.wrong == 0 && r.good + r.zero == 3 * r.frames && r.frames >= c.frames,
                  "samples lost %s: %ld ETI frames, %ld streams right, %ld wrong, %ld empty", c.what, r.frames, r.good, r.wrong, r.zero);
        }
    }

    std::printf("%s\n", failures ? "FAILED" : "OK");
    return failures ? 1 : 0;
}
