// DAB from the air: the whole receiver, from I/Q samples to ETI-NI frames
// (EN 300 799). The OFDM demodulator and the FIC decoder, the organisation
// of the subchannels from FIG 0/1, and for each subchannel that is wanted
// the time deinterleaving, the depuncturing, the Viterbi decoder and the
// energy dispersal: each CIF becomes one ETI frame with the FIC and the
// logical frames of the subchannels.
//
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "fic.hpp"
#include "ofdm.hpp"

#include <array>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <set>
#include <vector>

namespace tvhair {
namespace air {

constexpr size_t kEtiFrameSize = 6144;

struct Subchannel {
    int id = -1;
    int start = 0;          // CU
    int size = 0;           // CU
    int bitrate = 0;        // kbit/s
    bool uep = false;       // short form: table index; long form: EEP option and level
    int uep_index = 0;
    int option = 0, level = 1;
    bool operator==(const Subchannel& o) const {
        return id == o.id && start == o.start && size == o.size && uep == o.uep && uep_index == o.uep_index &&
               option == o.option && level == o.level;
    }
};

class AirReceiver {
public:
    using EtiCallback = std::function<void(const uint8_t* frame, size_t len)>;

    struct Stats {
        OfdmDemod::Stats ofdm;
        FicDecoder::Stats fic;
        uint64_t eti_frames = 0;
        uint64_t msc_bits = 0;          // code bits of the subchannels decoded
        uint64_t msc_bit_errors = 0;    // of them the Viterbi decoder corrected
        int subchannels = 0;
        int cif_count = -1;             // of FIG 0/0
    };

    AirReceiver();
    // the demodulator calls back into this object: no copies of it
    AirReceiver(const AirReceiver&) = delete;
    AirReceiver& operator=(const AirReceiver&) = delete;

    void setEtiCallback(EtiCallback cb) { eti_cb_ = std::move(cb); }
    // the subchannels to decode; the others are zero in the ETI frames.
    // Without a call all of them.
    void setWanted(const std::set<int>& ids);
    void wantAll() {
        all_ = true;
        wanted_.clear();
    }
    // complex samples at 2.048 Msps (a signal made in the tests)
    void feed(const cf* x, size_t n) { demod_.feed(x, n); }
    void feedCu8(const uint8_t* iq, size_t bytes) { demod_.feedCu8(iq, bytes); }
    // samples were lost before the ones that come next, `samples` of them
    // (0 or less: not known). A short gap of a known length is CIFs that
    // were lost, as those of a fade; else the frames are found anew, and the
    // decoders start anew with them. No logical frame is put together from
    // CIFs before and after a gap as if they followed each other
    void lost(int64_t samples = -1) { demod_.lost(samples); }

    Stats stats() const;
    std::vector<Subchannel> subchannels() const;

private:
    struct Decoder {
        Subchannel sc;
        std::vector<std::pair<int, int>> groups;   // depuncturing
        int info_bits = 0;
        std::array<std::vector<int8_t>, 16> hist;  // the last 16 CIFs of it
        std::array<bool, 16> gone{};               // ... which of them were lost (their bits are 0: not known)
        uint64_t cifs = 0;                          // CIFs of it so far
        std::vector<uint8_t> frame;                // the logical frame, bytes
        bool valid = false;
    };

    void onFrame(const int8_t* fic, const int8_t* msc, int lost);
    void missing(int cifs);
    void restart();
    void parseFib(const uint8_t* fib, int block);
    void takeSubchannel(const Subchannel& sc);
    void expireSubchannels();
    void onCif(const int8_t* cif, const uint8_t* fic, int cif_count);
    void dropDecoders();
    void addDecoders();
    void decode(Decoder& d, const int8_t* cif);
    void buildEti(const uint8_t* fic, int cif_count);
    bool wanted(int id) const { return all_ || wanted_.count(id) != 0; }

    OfdmDemod demod_;
    FicDecoder fic_;
    EtiCallback eti_cb_;
    bool all_ = true;
    std::set<int> wanted_;
    std::map<int, Subchannel> subch_;          // by id, from FIG 0/1: none of them overlap
    std::map<int, uint64_t> heard_;            // the CIF each of them was named in last
    uint64_t last_fig01_ = 0;                  // the CIF FIG 0/1 named any subchannel in last
    std::map<int, Decoder> dec_;
    uint64_t cifs_ = 0;                        // CIFs since the start
    uint64_t last_change_ = 0;                 // CIF of the last change of the organisation
    int cif_count_ = -1;                       // FIG 0/0 of this frame, or -1
    int last_cif_count_ = -1;
    bool started_ = false;                     // ETI frames are put out
    struct DelayedFic {
        std::array<uint8_t, kFicBlockBytes> fic;
        int cif_count;
        bool missing;                          // the CIF was lost: no ETI frame of it
    };
    std::deque<DelayedFic> fic_delay_;         // the time interleaving delays the MSC by 15 CIFs
    std::vector<int8_t> mother_;
    std::vector<uint8_t> bits_, recoded_, eti_;
    std::vector<int8_t> deint_;
    uint64_t eti_frames_ = 0, msc_bits_ = 0, msc_bit_errors_ = 0;
};

}  // namespace air
}  // namespace tvhair
