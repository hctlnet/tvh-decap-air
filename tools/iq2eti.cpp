// iq2eti: DAB from the air, from an I/Q recording (unsigned 8 bit, 2.048
// Msps, as rtl_sdr writes it) to an ETI file (ETI-NI frames one after the
// other). With a reference ETI file (the ETI the signal was made of) each
// frame is compared with the frame of the reference that has its FIC:
// the FIC and the data of each subchannel, byte for byte.
//
//   iq2eti <in.cu8> [<out.eti> | - [<reference.eti>]]
//
// SPDX-License-Identifier: GPL-3.0-or-later
#include "../src/rx/receiver.hpp"

#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <string>
#include <unordered_map>
#include <vector>

using namespace tvhair::air;

namespace {

// the subchannel data of an ETI-NI frame, by SCID; and its FIC
struct EtiView {
    std::string fic;
    std::map<int, std::string> sub;
};

bool parseEti(const uint8_t* f, EtiView& v) {
    const int nst = f[5] & 0x7F;
    if (!(f[5] & 0x80)) return false;
    size_t pos = 8 + 4 * static_cast<size_t>(nst) + 4;
    v.fic.assign(reinterpret_cast<const char*>(f + pos), kFicBlockBytes);
    pos += kFicBlockBytes;
    for (int i = 0; i < nst; i++) {
        const uint8_t* s = f + 8 + 4 * i;
        const int scid = s[0] >> 2;
        const int stl = (s[2] & 3) << 8 | s[3];
        const size_t len = static_cast<size_t>(stl) * 8;
        if (pos + len > kEtiFrameSize) return false;
        v.sub[scid].assign(reinterpret_cast<const char*>(f + pos), len);
        pos += len;
    }
    return true;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2 || argc > 4) {
        std::fprintf(stderr, "usage: %s <in.cu8> [<out.eti> | - [<reference.eti>]]\n", argv[0]);
        return 2;
    }

    std::vector<EtiView> ref;
    std::unordered_map<std::string, size_t> by_fic;
    std::unordered_map<std::string, int> fic_count;
    long offset = -1;
    if (argc == 4) {
        std::ifstream in(argv[3], std::ios::binary);
        if (!in) {
            std::perror(argv[3]);
            return 1;
        }
        std::vector<uint8_t> f(kEtiFrameSize);
        while (in.read(reinterpret_cast<char*>(f.data()), kEtiFrameSize)) {
            EtiView v;
            if (parseEti(f.data(), v)) {
                by_fic.emplace(v.fic, ref.size());
                fic_count[v.fic]++;
                ref.push_back(std::move(v));
            }
        }
        std::fprintf(stderr, "reference: %zu ETI frames\n", ref.size());
    }

    FILE* out = nullptr;
    if (argc >= 3 && std::strcmp(argv[2], "-") != 0) {
        out = std::fopen(argv[2], "wb");
        if (!out) {
            std::perror(argv[2]);
            return 1;
        }
    }

    AirReceiver rx;
    uint64_t frames = 0, matched = 0, unmatched = 0, sub_equal = 0, sub_differ = 0;
    std::map<int, uint64_t> differ_by_scid;
    rx.setEtiCallback([&](const uint8_t* f, size_t len) {
        frames++;
        if (out) std::fwrite(f, 1, len, out);
        if (ref.empty()) return;
        EtiView v;
        if (!parseEti(f, v)) return;
        // the reference frame: found by the FIC once (one whose FIC is in
        // the reference only once), then frame by frame
        if (offset < 0) {
            auto it = by_fic.find(v.fic);
            if (it == by_fic.end() || fic_count[v.fic] != 1) {
                unmatched++;
                return;
            }
            offset = static_cast<long>(it->second) - static_cast<long>(frames - 1);
        }
        const long idx = static_cast<long>(frames - 1) + offset;
        if (idx < 0 || idx >= static_cast<long>(ref.size()) || ref[static_cast<size_t>(idx)].fic != v.fic) {
            unmatched++;
            return;
        }
        matched++;
        const EtiView& r = ref[static_cast<size_t>(idx)];
        for (const auto& kv : v.sub) {
            auto s = r.sub.find(kv.first);
            if (s != r.sub.end() && s->second == kv.second) {
                sub_equal++;
            } else {
                sub_differ++;
                differ_by_scid[kv.first]++;
            }
        }
    });

    FILE* in = std::fopen(argv[1], "rb");
    if (!in) {
        std::perror(argv[1]);
        return 1;
    }
    std::vector<uint8_t> buf(1 << 18);
    size_t n;
    while ((n = std::fread(buf.data(), 1, buf.size(), in)) > 0) rx.feedCu8(buf.data(), n);
    std::fclose(in);
    if (out) std::fclose(out);

    const AirReceiver::Stats st = rx.stats();
    std::printf("demodulator: %llu frames, %llu sync losses, cfo %.1f Hz, clock %.1f ppm, snr %.1f dB\n",
                (unsigned long long)st.ofdm.frames, (unsigned long long)st.ofdm.sync_losses, st.ofdm.cfo_hz,
                st.ofdm.clock_ppm, st.ofdm.snr_db);
    std::printf("FIC: FIBs %llu, CRC wrong %llu, BER %.2e\n", (unsigned long long)st.fic.fibs,
                (unsigned long long)st.fic.fib_errors,
                st.fic.bits ? double(st.fic.bit_errors) / double(st.fic.bits) : 0.0);
    std::printf("MSC: %d subchannels, code bits %llu, corrected %llu (BER %.2e); CIF count %d\n", st.subchannels,
                (unsigned long long)st.msc_bits, (unsigned long long)st.msc_bit_errors,
                st.msc_bits ? double(st.msc_bit_errors) / double(st.msc_bits) : 0.0, st.cif_count);
    for (const Subchannel& s : rx.subchannels())
        std::printf("  subch %2d  start %3d  size %3d  %3d kbit/s  %s\n", s.id, s.start, s.size, s.bitrate,
                    s.uep ? ("UEP " + std::to_string(s.level) + " (index " + std::to_string(s.uep_index) + ")").c_str()
                          : ("EEP " + std::to_string(s.level) + (s.option ? "B" : "A")).c_str());
    std::printf("ETI: %llu frames\n", (unsigned long long)frames);
    if (!ref.empty()) {
        std::printf("reference: %llu frames with its FIC, %llu without; subchannel data equal %llu, different %llu\n",
                    (unsigned long long)matched, (unsigned long long)unmatched, (unsigned long long)sub_equal,
                    (unsigned long long)sub_differ);
        for (const auto& kv : differ_by_scid)
            std::printf("  subch %d different in %llu frames\n", kv.first, (unsigned long long)kv.second);
    }
    return 0;
}
