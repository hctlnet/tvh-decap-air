// am2wav: AM broadcast from an I/Q recording (unsigned 8 bit, 2.048 Msps)
// to a WAV file (48 kHz, 16 bit, mono), with what the demodulator finds
// once a second:
//
//   am2wav <in.cu8> [<out.wav> | - [<offset of the station in Hz>]]
//
// SPDX-License-Identifier: GPL-3.0-or-later
#include "../src/rx/am.hpp"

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
    AmDemod am;
    if (argc > 3) am.setOffset(std::atof(argv[3]));
    uint32_t bytes = 0;
    uint8_t header[44] = {0};
    if (out) std::fwrite(header, 1, sizeof(header), out);
    am.setAudioCallback([&](const int16_t* pcm, size_t frames) {
        if (out) std::fwrite(pcm, 2, frames, out);
        bytes += static_cast<uint32_t>(2 * frames);
    });

    std::vector<uint8_t> buf(1 << 16);
    size_t n;
    uint64_t next = 2048000;
    int sec = 0, with = 0;
    while ((n = std::fread(buf.data(), 1, buf.size(), in)) > 0) {
        am.feedCu8(buf.data(), n);
        const AmDemod::Stats& st = am.stats();
        if (st.samples < next) continue;
        next += 2048000;
        with += st.carrier;
        std::printf("%3d s  %s  carrier %5.1f dB over the noise in 9 kHz  sidebands %5.1f dB  offset %5.0f Hz  level %4.1f %%\n", ++sec,
                    st.carrier ? "station" : "nothing", st.cnr_db, st.sideband_db, st.offset_hz, 100 * st.level);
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
        le16(22, 1);
        le32(24, AmDemod::kAudioRate);
        le32(28, AmDemod::kAudioRate * 2);
        le16(32, 2);
        le16(34, 16);
        std::memcpy(header + 36, "data", 4);
        le32(40, bytes);
        std::fseek(out, 0, SEEK_SET);
        std::fwrite(header, 1, sizeof(header), out);
        std::fclose(out);
    }
    std::printf("audio: %.1f s; a station in %d of %d seconds\n", bytes / 2.0 / AmDemod::kAudioRate, with, sec);
    return 0;
}
