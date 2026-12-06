// ETI frames through the TS NI writer and back, the way a reader of TS NI
// takes them out: every frame comes back as it went in (its sync bytes by
// its frame count), in 34 packets of the PID with a payload unit start in
// the first and counters without a gap.
//
// SPDX-License-Identifier: GPL-3.0-or-later
#include "../src/ts/tsni.hpp"

#include <cstdio>
#include <cstring>
#include <vector>

using tvhair::TsNiWriter;

int main() {
    constexpr uint16_t pid = 0x0100;
    constexpr int frames = 300;         // more than the 250 the frame count wraps at
    std::vector<uint8_t> ts;
    TsNiWriter w(pid);
    w.setOutput([&ts](const uint8_t* d, size_t n) { ts.insert(ts.end(), d, d + n); });
    std::vector<std::vector<uint8_t>> in;
    unsigned r = 99;
    for (int f = 0; f < frames; f++) {
        std::vector<uint8_t> e(TsNiWriter::kFrameSize);
        for (auto& b : e) {
            r = r * 1103515245u + 12345u;
            b = static_cast<uint8_t>(r >> 16);
        }
        // the sync of an even and of an odd frame, and the frame count after it
        const uint8_t even[4] = {0xff, 0x07, 0x3a, 0xb6}, odd[4] = {0xff, 0xf8, 0xc5, 0x49};
        e[4] = static_cast<uint8_t>(f % 250);
        std::memcpy(e.data(), e[4] % 2 == 0 ? even : odd, 4);
        in.push_back(e);
        w.frame(e.data(), e.size());
    }
    if (ts.size() != static_cast<size_t>(frames) * TsNiWriter::kPackets * 188) {
        std::printf("FAIL: %zu bytes for %d frames\n", ts.size(), frames);
        return 1;
    }
    // back: a frame starts with a payload unit start (a pointer field, then
    // the frame after its sync) and ends where the next one starts
    std::vector<std::vector<uint8_t>> out;
    std::vector<uint8_t> cur;
    int cc = -1, bad = 0;
    for (size_t i = 0; i < ts.size(); i += 188) {
        const uint8_t* p = ts.data() + i;
        if (p[0] != 0x47 || (((p[1] & 0x1f) << 8) | p[2]) != pid || !(p[3] & 0x10)) bad++;
        if (cc >= 0 && (p[3] & 0x0f) != ((cc + 1) & 0x0f)) bad++;
        cc = p[3] & 0x0f;
        size_t at = 4 + ((p[3] & 0x20) ? 1u + p[4] : 0u);
        if (p[1] & 0x40) {
            if (!cur.empty()) out.push_back(cur);
            cur.clear();
            if (p[at] != 0) bad++;
            at++;
        }
        cur.insert(cur.end(), p + at, p + 188);
    }
    if (!cur.empty()) out.push_back(cur);
    if (bad || out.size() != in.size()) {
        std::printf("FAIL: %d wrong packets, %zu frames back of %zu\n", bad, out.size(), in.size());
        return 1;
    }
    for (size_t f = 0; f < in.size(); f++)
        if (out[f].size() != TsNiWriter::kFrameSize - 4 || std::memcmp(out[f].data(), in[f].data() + 4, out[f].size())) {
            std::printf("FAIL: frame %zu is not what went in (%zu bytes)\n", f, out[f].size());
            return 1;
        }
    // a frame of another size is none
    const size_t before = ts.size();
    w.frame(in[0].data(), 6000);
    if (ts.size() != before) {
        std::printf("FAIL: a short frame was put out\n");
        return 1;
    }
    std::printf("all checks passed\n");
    return 0;
}
