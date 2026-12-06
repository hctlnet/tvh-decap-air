// fm2wav: FM broadcast from an I/Q recording (unsigned 8 bit, 2.048 Msps)
// to a WAV file (48 kHz, 16 bit, stereo), with what the demodulator finds
// once a second and what RDS says when it changes:
//
//   fm2wav <in.cu8> [<out.wav> | - [<offset of the station in Hz>]]
//
// SPDX-License-Identifier: GPL-3.0-or-later
#include "../src/rx/fm.hpp"
#include "../src/rx/rds.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

using namespace tvhair::air;

int main(int argc, char** argv) {
    if (argc < 2 || argc > 4) {
        std::fprintf(stderr, "usage: %s <in.cu8> [<out.wav> | - [<offset in Hz>]]\n", argv[0]);
        return 2;
    }
    FILE* in = std::fopen(argv[1], "rb");
    if (!in) {
        std::perror(argv[1]);
        return 1;
    }
    FILE* out = nullptr;
    if (argc > 2 && std::strcmp(argv[2], "-") && !(out = std::fopen(argv[2], "wb"))) {
        std::perror(argv[2]);
        return 1;
    }
    FmDemod fm;
    if (argc > 3) fm.setOffset(std::atof(argv[3]));
    uint32_t bytes = 0;
    uint8_t header[44] = {0};
    if (out) std::fwrite(header, 1, sizeof(header), out);
    fm.setAudioCallback([&](const int16_t* pcm, size_t frames) {
        if (out) std::fwrite(pcm, 4, frames, out);
        bytes += static_cast<uint32_t>(4 * frames);
    });

    RdsDecoder rds;
    fm.setMpxCallback([&](const float* mpx, size_t n) { rds.feedMpx(mpx, n); });
    unsigned rds_changes = 0;
    // how often each group came (type * 2 + version), and the applications group 3A names
    unsigned group_count[32] = {0};
    std::vector<std::pair<unsigned, unsigned>> applications;
    rds.setGroupCallback([&](const uint16_t* g) {
        group_count[g[1] >> 11]++;
        if ((g[1] >> 11) == 6) {
            const std::pair<unsigned, unsigned> app(g[3], g[1] & 0x1F);
            if (std::find(applications.begin(), applications.end(), app) == applications.end()) applications.push_back(app);
        }
    });

    std::vector<uint8_t> buf(1 << 16);
    size_t n;
    uint64_t next = 2048000;
    int sec = 0;
    while ((n = std::fread(buf.data(), 1, buf.size(), in)) > 0) {
        fm.feedCu8(buf.data(), n);
        const FmDemod::Stats& st = fm.stats();
        if (rds.info().changes != rds_changes) {
            const RdsDecoder::Info& i = rds.info();
            rds_changes = i.changes;
            std::printf("       RDS at %.2f s: PI %04X  PTY %d  TP %d TA %d  PS \"%s\"  text \"%s\"", st.samples / 2048000.0,
                        i.pi & 0xFFFF, i.pty, i.tp, i.ta, i.ps.c_str(), i.text.c_str());
            if (!i.ptyn.empty()) std::printf("  PTYN \"%s\"", i.ptyn.c_str());
            if (!i.long_ps.empty()) std::printf("  long PS \"%s\"", i.long_ps.c_str());
            for (const auto& t : i.tags)
                std::printf("  RT+ %d=\"%s\"", t.type, t.start < i.text.size() ? i.text.substr(t.start, t.length_minus_1 + 1u).c_str() : "");
            std::printf("\n");
        }
        if (st.samples < next) continue;
        next += 2048000;
        std::printf("%3d s  %s  %s  SNR %5.1f dB  offset %6.0f Hz  pilot %4.2f kHz  deviation %5.1f kHz  level %2.0f %%\n", ++sec,
                    st.carrier ? "station" : "nothing", st.stereo ? "stereo" : "mono  ", st.snr_db, st.offset_hz, st.pilot_khz,
                    st.deviation_khz, 100 * st.level);
    }
    std::fclose(in);
    if (out) {
        auto le32 = [&](int at, uint32_t v) { for (int i = 0; i < 4; i++) header[at + i] = static_cast<uint8_t>(v >> (8 * i)); };
        auto le16 = [&](int at, uint16_t v) { header[at] = static_cast<uint8_t>(v); header[at + 1] = static_cast<uint8_t>(v >> 8); };
        std::memcpy(header, "RIFF", 4);
        le32(4, 36 + bytes);
        std::memcpy(header + 8, "WAVEfmt ", 8);
        le32(16, 16);
        le16(20, 1);
        le16(22, 2);
        le32(24, FmDemod::kAudioRate);
        le32(28, FmDemod::kAudioRate * 4);
        le16(32, 4);
        le16(34, 16);
        std::memcpy(header + 36, "data", 4);
        le32(40, bytes);
        std::fseek(out, 0, SEEK_SET);
        std::fwrite(header, 1, sizeof(header), out);
        std::fclose(out);
    }
    std::printf("audio: %.1f s; RDS: %s, %llu blocks (%llu put right, %llu wrong), %llu groups\n",
                bytes / 4.0 / FmDemod::kAudioRate, rds.stats().synced ? "synced" : "no sync",
                static_cast<unsigned long long>(rds.stats().blocks), static_cast<unsigned long long>(rds.stats().nearly),
                static_cast<unsigned long long>(rds.stats().block_errors), static_cast<unsigned long long>(rds.stats().groups));
    std::printf("groups:");
    for (int i = 0; i < 32; i++)
        if (group_count[i]) std::printf(" %d%c x %u", i / 2, i % 2 ? 'B' : 'A', group_count[i]);
    for (const auto& app : applications) std::printf("; application %04X in group %u%c", app.first, app.second / 2, app.second % 2 ? 'B' : 'A');
    std::printf("\n");
    return 0;
}
