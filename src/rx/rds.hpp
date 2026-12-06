// RDS (IEC 62106) from the multiplex of an FM station: the subcarrier at
// 57 kHz to its bits, the blocks of 26 bits with their check words to
// groups, and of the groups the programme identification, the name of the
// station (PS) and the radio text.
//
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "air_tables.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace tvhair {
namespace air {

// The shape of a bit on the subcarrier, t in seconds from its middle: two
// pulses of opposite sign half a bit apart, each of the spectrum the
// standard gives (a cosine up to 2.4 kHz)
double rdsBitShape(double t);

// the 10 check bits of the 16 bits of a block, without the offset word
unsigned rdsCheckword(unsigned data);
// the offset words of the blocks A, B, C, D and C'
extern const unsigned kRdsOffset[5];

// A text that comes in segments, each taken when it came the same twice (the
// name, the name of the programme type, the long name): Segs segments of
// Per bytes
template <size_t Segs, size_t Per> struct ConfirmedText {
    std::array<uint8_t, Segs * Per> bytes{};
    std::array<uint8_t, Segs> seen{};       // each segment: times seen the same (up to 255)

    void put(size_t seg, const uint8_t* c) {
        uint8_t* at = bytes.data() + seg * Per;
        if (seen[seg] && std::equal(c, c + Per, at)) {
            if (seen[seg] < 255) seen[seg]++;
        } else {
            std::copy(c, c + Per, at);
            seen[seg] = 1;
        }
    }
    // the first n segments came twice the same
    bool confirmed(size_t n = Segs) const {
        for (size_t s = 0; s < n; s++)
            if (seen[s] < 2) return false;
        return true;
    }
    void clear() {
        bytes.fill(0);
        seen.fill(0);
    }
    void forget() { seen.fill(0); }
};

class RdsDecoder {
public:
    static constexpr double kBitRate = 1187.5;

    struct Stats {
        bool synced = false;        // the blocks are found
        uint64_t blocks = 0;        // while synced
        uint64_t block_errors = 0;  // of them wrong
        uint64_t nearly = 0;        // of them with one wrong bit or two next to each other: nearly
                                    // right, and dropped like a wrong one (they are not put right)
        uint64_t groups = 0;        // groups of four right blocks
        uint64_t syncs = 0;         // times the blocks were found: the first time, and again after each loss
    };

    // a name (PS) read whole this many times in a row is one that stays
    static constexpr int kStaticPsReads = 3;

    // what the groups say. The texts are as sent (the RDS character set),
    // the name 8 characters; empty until they are known.
    struct Info {
        int pi = -1;                // programme identification, -1: not known
        int pty = -1;               // programme type
        bool tp = false, ta = false;
        // the name, each pair of its characters as it came twice the same:
        // after a change of the name it can have pairs of the one before
        std::string ps;
        // The name that stays: read whole (all four pairs, each come anew
        // since the reading before) kStaticPsReads times in a row the same,
        // with no other one between. A reading with pairs of the name before
        // a change is one, the ones after it are of the new name: such a mix
        // does not come three times. A station that sends its name in turns
        // (a dynamic PS: "ANTENNE", "BAYERN", "HITS", each for a reading or
        // two) has none, or the last one that stayed.
        std::string ps_static;
        std::string text;
        // the name of the programme type (group 10A), 8 characters
        std::string ptyn;
        // the long name of the station (group 15A): up to 32 bytes of UTF-8
        std::string long_ps;
        // RadioText Plus (the application 4BD7): what parts of the text are.
        // Of the text that is in `text`; none until they came for it.
        struct Tag {
            uint8_t type;           // content type (those of DL Plus)
            uint8_t start;          // in characters of the text
            uint8_t length_minus_1;
            bool operator==(const Tag& o) const { return type == o.type && start == o.start && length_minus_1 == o.length_minus_1; }
        };
        std::vector<Tag> tags;
        bool item_toggle = false, item_running = false;
        unsigned changes = 0;       // counts up with each change of the above
    };

    // each whole group: its four blocks of 16 bits
    using GroupCallback = std::function<void(const uint16_t* blocks)>;

    RdsDecoder();
    void setGroupCallback(GroupCallback cb) { group_cb_ = std::move(cb); }
    void reset();
    // the multiplex that comes next is not the one after what came (samples
    // were lost before the demodulator): the subcarrier, the bits and the
    // blocks are found anew - no group is put together of blocks from before
    // and after the gap. What the groups said, and the counts, stay
    void lost();

    // the multiplex at 256 kHz
    void feedMpx(const float* mpx, size_t n);
    // bits as they come out of the demodulator (for tests: the decoder alone)
    void feedBit(int bit);

    const Stats& stats() const { return stats_; }
    const Info& info() const { return info_; }

private:
    void symbol(cf value);
    void block(unsigned bits26);
    void group();
    // the groups that carry texts (version A of 0, 2, 10 and 15; 2 also B)
    void groupPs(unsigned b);
    void groupRt(unsigned b, int version);
    void groupPtyn(unsigned b);
    void groupLongPs(unsigned b);
    void groupRtPlus(unsigned b, int type, int version);

    GroupCallback group_cb_;
    Stats stats_;
    Info info_;

    // 57 kHz to 0 and 16 kHz: the low pass times the subcarrier, for each
    // of the 16 places a block of 16 samples of the multiplex can have in
    // the 256 samples the subcarrier repeats after
    std::vector<float> mix_re_, mix_im_;
    int mix_len_ = 0, mix_phase_ = 0;
    std::vector<float> in_;
    // at 16 kHz: the filter matched to the shape of a bit
    std::vector<float> shape_;
    std::vector<float> base_re_, base_im_;
    std::vector<cf> matched_;       // its last 64 values
    uint64_t matched_n_ = 0;
    double next_ = 0;               // when the next bit has its middle, in samples at 16 kHz
    double carrier_phase_ = 0, carrier_freq_ = 0;
    double energy_ = 0, energy_half_ = 0;
    int energy_n_ = 0;
    int last_bit_ = 0;

    // blocks
    uint32_t shift_ = 0;
    int bits_ = 0;                  // since the last block, synced
    int expected_ = 0;              // 0..3: A, B, C or C', D
    int bad_ = 0;                   // blocks in a row that could not be put right
    int last_ok_pos_ = 0;
    uint64_t bit_count_ = 0, last_ok_bit_ = 0;
    bool have_last_ok_ = false;
    uint16_t grp_[4] = {0, 0, 0, 0};
    bool grp_ok_[4] = {false, false, false, false};

    // texts being put together
    ConfirmedText<4, 2> ps_;                // the name: pairs of characters
    std::array<uint8_t, 8> ps_read_{};      // the name read whole: its pairs since the last whole reading
    unsigned ps_read_have_ = 0;             // which of them came (a bit each)
    std::string ps_last_;                   // the last whole reading ...
    int ps_last_n_ = 0;                     // ... and how many times in a row it came so
    int pi_new_ = -1, pi_seen_ = 0;
    std::array<uint8_t, 64> rt_new_{};
    uint16_t rt_have_ = 0;                  // segments
    int rt_flag_ = -1;
    ConfirmedText<2, 4> ptyn_;
    int ptyn_flag_ = -1;
    ConfirmedText<8, 4> lps_;
    int rtplus_group_ = -1;                 // the group RT+ is in: type * 2 + version, -1 not known
    uint64_t rtplus_last_ = ~0ULL;          // the bits of the last group of it
    bool text_changed_ = false;             // since the tags that are in info_
    bool text_pending_ = false;             // a new text is coming in: tags are of it, not of the one in info_
};

}  // namespace air
}  // namespace tvhair
