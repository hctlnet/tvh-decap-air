// RDS from the multiplex of an FM station.
//
// SPDX-License-Identifier: GPL-3.0-or-later
#include "rds.hpp"

#include "dsp.hpp"
#include "fm.hpp"

#include <algorithm>
#include <cmath>

namespace tvhair {
namespace air {

const unsigned kRdsOffset[5] = {0x0FC, 0x198, 0x168, 0x1B4, 0x350};

namespace {
constexpr double kTwoPi = 2 * M_PI;
constexpr double kBaseRate = 16000.0;                       // after the low pass
constexpr double kBitSamples = kBaseRate / RdsDecoder::kBitRate;
constexpr int kShapeTaps = 41;                              // three bits
// how far the frequency of the subcarrier is followed: radians a bit
constexpr double kMaxCarrierTurn = 0.1;
// g(x) = x^10 + x^8 + x^7 + x^5 + x^4 + x^3 + 1
constexpr unsigned kPoly = 0x5B9;
// the sync is given up after this many blocks in a row that cannot be put right
constexpr int kMaxBadBlocks = 20;

// the remainder of bits(x) x^10 by g(x)
unsigned remainder(uint32_t bits, int n) {
    unsigned reg = 0;
    for (int i = n - 1; i >= 0; i--) {
        reg = (reg << 1) | ((bits >> i) & 1u);
        if (reg & 0x400) reg ^= kPoly;
    }
    for (int i = 0; i < 10; i++) {
        reg <<= 1;
        if (reg & 0x400) reg ^= kPoly;
    }
    return reg & 0x3FF;
}

// The syndrome of a block (its 26 bits) is that of its offset word when the
// block is right; with bits wrong, that of the wrong bits is added. A block
// with the syndrome of one wrong bit or of two next to each other keeps the
// sync, but is not used: three wrong bits can have the same syndrome, and
// what was put right would be wrong then.
struct Syndromes {
    unsigned offset[5];
    uint32_t error[1024];
    Syndromes() {
        for (int o = 0; o < 5; o++) offset[o] = remainder(kRdsOffset[o], 26);
        std::fill(error, error + 1024, 0u);
        for (int i = 0; i < 26; i++) error[remainder(1u << i, 26)] = 1u << i;
        for (int i = 0; i < 25; i++) error[remainder(3u << i, 26)] = 3u << i;
    }
};
const Syndromes& syndromes() {
    static const Syndromes s;
    return s;
}

// one of the two pulses of a bit: the spectrum cos(pi f td / 4) up to 2 / td
double pulse(double t) {
    const double td = 1.0 / RdsDecoder::kBitRate;
    const double a = M_PI * td / 4, b = kTwoPi * t, band = 2 / td;
    auto part = [&](double w) { return std::fabs(w) < 1e-12 ? band : std::sin(w * band) / w; };
    return part(a - b) + part(a + b);
}
}  // namespace

double rdsBitShape(double t) {
    const double td = 1.0 / RdsDecoder::kBitRate;
    return pulse(t + td / 4) - pulse(t - td / 4);
}

unsigned rdsCheckword(unsigned data) {
    return remainder(data & 0xFFFF, 16);
}

RdsDecoder::RdsDecoder() : matched_(64) {
    // 57 kHz is 57/256 of the sample rate. RDS reaches 2.4 kHz to each side
    // of it; the audio of left - right comes up to 4 kHz near.
    const std::vector<float> h = designLowpass(480, 3200.0 / FmDemod::kMpxRate, 50);
    mix_len_ = static_cast<int>(h.size());
    mix_re_.resize(static_cast<size_t>(16 * mix_len_));
    mix_im_.resize(static_cast<size_t>(16 * mix_len_));
    for (int p = 0; p < 16; p++) {
        for (int k = 0; k < mix_len_; k++) {
            const double a = kTwoPi * 57.0 * ((16 * p + k) % 256) / 256.0;
            mix_re_[static_cast<size_t>(p * mix_len_ + k)] = static_cast<float>(2 * h[static_cast<size_t>(k)] * std::cos(a));
            mix_im_[static_cast<size_t>(p * mix_len_ + k)] = static_cast<float>(-2 * h[static_cast<size_t>(k)] * std::sin(a));
        }
    }
    shape_.resize(kShapeTaps);
    double energy = 0;
    for (int k = 0; k < kShapeTaps; k++) {
        shape_[static_cast<size_t>(k)] = static_cast<float>(rdsBitShape((k - kShapeTaps / 2) / kBaseRate));
        energy += shape_[static_cast<size_t>(k)] * shape_[static_cast<size_t>(k)];
    }
    for (float& v : shape_) v = static_cast<float>(v / energy);
    reset();
}

void RdsDecoder::reset() {
    stats_ = Stats{};
    info_ = Info{};
    in_.clear();
    base_re_.clear();
    base_im_.clear();
    mix_phase_ = 0;
    matched_n_ = 0;
    next_ = 16;
    carrier_phase_ = carrier_freq_ = 0;
    energy_ = energy_half_ = 0;
    energy_n_ = 0;
    last_bit_ = 0;
    shift_ = 0;
    bits_ = expected_ = bad_ = 0;
    bit_count_ = last_ok_bit_ = 0;
    have_last_ok_ = false;
    std::fill(grp_ok_, grp_ok_ + 4, false);
    ps_.clear();
    ps_read_have_ = 0;
    ps_last_.clear();
    ps_last_n_ = 0;
    pi_new_ = -1;
    pi_seen_ = 0;
    rt_new_.fill(' ');
    rt_have_ = 0;
    rt_flag_ = -1;
    ptyn_.clear();
    ptyn_flag_ = -1;
    lps_.clear();
    rtplus_group_ = -1;
    rtplus_last_ = ~0ULL;
    text_changed_ = text_pending_ = false;
}

void RdsDecoder::lost() {
    in_.clear();
    base_re_.clear();
    base_im_.clear();
    mix_phase_ = 0;
    matched_n_ = 0;
    next_ = 16;
    // (the frequency of the subcarrier stays: the pilot it is locked to did not move)
    carrier_phase_ = 0;
    energy_ = energy_half_ = 0;
    energy_n_ = 0;
    last_bit_ = 0;
    shift_ = 0;
    bits_ = expected_ = bad_ = 0;
    have_last_ok_ = false;
    stats_.synced = false;
    std::fill(grp_ok_, grp_ok_ + 4, false);
}

void RdsDecoder::feedMpx(const float* mpx, size_t n) {
    in_.insert(in_.end(), mpx, mpx + n);
    size_t pos = 0;
    for (; pos + static_cast<size_t>(mix_len_) <= in_.size(); pos += 16) {
        base_re_.push_back(dotProduct(in_.data() + pos, mix_re_.data() + static_cast<size_t>(mix_phase_ * mix_len_), mix_len_));
        base_im_.push_back(dotProduct(in_.data() + pos, mix_im_.data() + static_cast<size_t>(mix_phase_ * mix_len_), mix_len_));
        mix_phase_ = (mix_phase_ + 1) % 16;
    }
    in_.erase(in_.begin(), in_.begin() + static_cast<std::ptrdiff_t>(pos));

    // the filter matched to a bit, then the middle of each bit
    auto at = [&](double t) {
        const uint64_t i = static_cast<uint64_t>(t);
        const float f = static_cast<float>(t - static_cast<double>(i));
        return matched_[i & 63] * (1 - f) + matched_[(i + 1) & 63] * f;
    };
    size_t b = 0;
    for (; b + kShapeTaps <= base_re_.size(); b++) {
        matched_[matched_n_ & 63] =
            cf(dotProduct(base_re_.data() + b, shape_.data(), kShapeTaps), dotProduct(base_im_.data() + b, shape_.data(), kShapeTaps));
        matched_n_++;
        while (matched_n_ >= 32 && next_ + kBitSamples / 2 + 2 <= static_cast<double>(matched_n_)) {
            const cf y = at(next_), early = at(next_ - kBitSamples / 4), late = at(next_ + kBitSamples / 4);
            // the middle is where the magnitude is largest
            const double pe = std::norm(early), pl = std::norm(late);
            if (pe + pl > 0) next_ += 0.2 * (pl - pe) / (pl + pe);
            // half a bit off, bits that follow each other cancel or not: there
            // the magnitude is half as large in the mean. Found there, moved.
            energy_ += std::norm(y);
            energy_half_ += std::norm(at(next_ + kBitSamples / 2));
            if (++energy_n_ >= 64) {
                if (energy_half_ > 1.3 * energy_) next_ += kBitSamples / 2;
                energy_ = energy_half_ = 0;
                energy_n_ = 0;
            }
            symbol(y);
            next_ += kBitSamples;
        }
    }
    base_re_.erase(base_re_.begin(), base_re_.begin() + static_cast<std::ptrdiff_t>(b));
    base_im_.erase(base_im_.begin(), base_im_.begin() + static_cast<std::ptrdiff_t>(b));
}

// The value in the middle of a bit: the phase of the subcarrier is turned
// to where the bits are real (either way round: a bit is the change of the
// sign from the one before)
void RdsDecoder::symbol(cf value) {
    const cf s = value * cf(static_cast<float>(std::cos(carrier_phase_)), static_cast<float>(-std::sin(carrier_phase_)));
    const double p = std::norm(s);
    if (p > 0) {
        const double err = s.real() * s.imag() / p;
        // The frequency is held within what the subcarrier can be off (some
        // Hz, 0.03 a bit at 100 ppm): without RDS the error is noise, and a
        // frequency that wanders off would come to rest at pi a bit, where
        // every other symbol is turned over - all bits wrong, for good
        carrier_freq_ = std::max(-kMaxCarrierTurn, std::min(kMaxCarrierTurn, carrier_freq_ + 0.01 * err));
        carrier_phase_ += carrier_freq_ + 0.2 * err;
        if (carrier_phase_ > M_PI) carrier_phase_ -= kTwoPi;
        if (carrier_phase_ < -M_PI) carrier_phase_ += kTwoPi;
    }
    const int bit = s.real() > 0;
    feedBit(bit ^ last_bit_);
    last_bit_ = bit;
}

void RdsDecoder::feedBit(int bit) {
    const Syndromes& sy = syndromes();
    shift_ = ((shift_ << 1) | static_cast<uint32_t>(bit & 1)) & 0x3FFFFFF;
    bit_count_++;
    if (stats_.synced) {
        if (++bits_ == 26) {
            bits_ = 0;
            block(shift_);
        }
        return;
    }
    // not synced: two blocks with the syndrome of an offset word, as many
    // bits apart as their places in a group say
    const unsigned s = remainder(shift_, 26);
    for (int o = 0; o < 5; o++) {
        if (s != sy.offset[o]) continue;
        const int pos = o == 4 ? 2 : o;
        if (have_last_ok_) {
            const uint64_t dist = bit_count_ - last_ok_bit_;
            if (dist % 26 == 0 && dist <= 26 * 6 && (last_ok_pos_ + static_cast<int>(dist / 26)) % 4 == pos) {
                stats_.synced = true;
                stats_.syncs++;
                bits_ = 0;
                bad_ = 0;
                expected_ = (pos + 1) % 4;
                std::fill(grp_ok_, grp_ok_ + 4, false);
                grp_[pos] = static_cast<uint16_t>(shift_ >> 10);
                grp_ok_[pos] = true;
                if (pos == 3) group();
            }
        }
        have_last_ok_ = true;
        last_ok_bit_ = bit_count_;
        last_ok_pos_ = pos;
        break;
    }
}

void RdsDecoder::block(unsigned bits26) {
    const Syndromes& sy = syndromes();
    const unsigned s = remainder(bits26, 26);
    // the third block has the offset word C, or C' in groups of version B
    const int first = expected_ == 2 ? 2 : expected_, second = expected_ == 2 ? 4 : -1;
    const bool right = s == sy.offset[first] || (second >= 0 && s == sy.offset[second]);
    bool nearly = false;
    if (!right) {
        nearly = sy.error[s ^ sy.offset[first]] != 0 || (second >= 0 && sy.error[s ^ sy.offset[second]] != 0);
        if (nearly) stats_.nearly++;
    }
    stats_.blocks++;
    if (right || nearly) {
        bad_ = 0;
    } else {
        stats_.block_errors++;
        if (++bad_ >= kMaxBadBlocks) {
            stats_.synced = false;
            have_last_ok_ = false;
        }
    }
    if (expected_ == 0) std::fill(grp_ok_, grp_ok_ + 4, false);
    grp_[expected_] = static_cast<uint16_t>(bits26 >> 10);
    grp_ok_[expected_] = right;
    if (expected_ == 3) group();
    expected_ = (expected_ + 1) % 4;
}

void RdsDecoder::group() {
    if (!grp_ok_[0] || !grp_ok_[1] || !grp_ok_[2] || !grp_ok_[3]) return;
    stats_.groups++;
    if (group_cb_) group_cb_(grp_);

    // the programme identification: the same in two groups
    if (grp_[0] == pi_new_) {
        pi_seen_++;
    } else {
        pi_new_ = grp_[0];
        pi_seen_ = 1;
    }
    if (pi_seen_ < 2) return;
    if (info_.pi != pi_new_) {
        const unsigned changes = info_.changes;
        info_ = Info{};
        info_.pi = pi_new_;
        info_.changes = changes + 1;
        ps_.forget();
        ps_read_have_ = 0;
        ps_last_.clear();
        ps_last_n_ = 0;
        rt_have_ = 0;
        rt_flag_ = -1;
        ptyn_.forget();
        ptyn_flag_ = -1;
        lps_.forget();
        rtplus_group_ = -1;
        rtplus_last_ = ~0ULL;
        text_changed_ = text_pending_ = false;
    }

    const unsigned b = grp_[1];
    const int type = static_cast<int>(b >> 12), version = (b >> 11) & 1;
    const bool tp = (b >> 10) & 1;
    const int pty = (b >> 5) & 0x1F;
    if (tp != info_.tp || pty != info_.pty) {
        info_.tp = tp;
        info_.pty = pty;
        info_.changes++;
    }
    if (type == 0) groupPs(b);
    else if (type == 2) groupRt(b, version);
    else if (type == 3 && version == 0) {
        // an application and the group it is in: RadioText Plus is 4BD7
        if (grp_[3] == 0x4BD7) rtplus_group_ = static_cast<int>(b & 0x1F);
    } else if (type == 10 && version == 0) groupPtyn(b);
    else if (type == 15 && version == 0) groupLongPs(b);
    groupRtPlus(b, type, version);
}

namespace {
// a character of a text: a control code (but the end, CR) is a space
uint8_t textChar(uint8_t c) {
    return c == 0x0D || c >= 0x20 ? c : static_cast<uint8_t>(' ');
}
}  // namespace

// the name, two of its eight characters in a group: each pair is taken
// when it came the same twice; and the name read whole, for the one that
// stays
void RdsDecoder::groupPs(unsigned b) {
    const bool ta = (b >> 4) & 1;
    if (ta != info_.ta) {
        info_.ta = ta;
        info_.changes++;
    }
    const size_t seg = b & 3;
    const uint8_t c[2] = {textChar(static_cast<uint8_t>(grp_[3] >> 8)), textChar(static_cast<uint8_t>(grp_[3] & 0xFF))};
    ps_.put(seg, c);
    if (ps_.confirmed()) {
        const std::string ps(ps_.bytes.begin(), ps_.bytes.end());
        if (ps != info_.ps) {
            info_.ps = ps;
            info_.changes++;
        }
    }
    // A reading is whole when each pair came since the one before (a pair
    // that comes again before is taken anew): no pair of it is older than
    // the reading before. Only a reading across a change of the name can
    // have pairs of both.
    std::copy(c, c + 2, ps_read_.begin() + static_cast<std::ptrdiff_t>(2 * seg));
    ps_read_have_ |= 1u << seg;
    if (ps_read_have_ != 0xF) return;
    ps_read_have_ = 0;
    const std::string whole(ps_read_.begin(), ps_read_.end());
    if (whole != ps_last_) {
        ps_last_ = whole;
        ps_last_n_ = 1;
    } else if (ps_last_n_ < kStaticPsReads) {
        ps_last_n_++;
    }
    if (ps_last_n_ == kStaticPsReads && whole != info_.ps_static) {
        info_.ps_static = whole;
        info_.changes++;
    }
}

// the radio text: 64 characters, four in a group (version B: 32, two),
// ended by a carriage return; a new one changes the flag
void RdsDecoder::groupRt(unsigned b, int version) {
    const int flag = (b >> 4) & 1;
    const size_t seg = b & 15;
    if (flag != rt_flag_) {
        rt_flag_ = flag;
        rt_have_ = 0;
        rt_new_.fill(' ');
        text_pending_ = true;
    }
    if (version == 0) {
        rt_new_[4 * seg] = textChar(static_cast<uint8_t>(grp_[2] >> 8));
        rt_new_[4 * seg + 1] = textChar(static_cast<uint8_t>(grp_[2] & 0xFF));
        rt_new_[4 * seg + 2] = textChar(static_cast<uint8_t>(grp_[3] >> 8));
        rt_new_[4 * seg + 3] = textChar(static_cast<uint8_t>(grp_[3] & 0xFF));
    } else {
        rt_new_[2 * seg] = textChar(static_cast<uint8_t>(grp_[3] >> 8));
        rt_new_[2 * seg + 1] = textChar(static_cast<uint8_t>(grp_[3] & 0xFF));
    }
    rt_have_ = static_cast<uint16_t>(rt_have_ | (1u << seg));
    // whole when all groups up to the one with the end have come
    const size_t per = version == 0 ? 4 : 2, len = 16 * per;
    size_t end = len;
    for (size_t i = 0; i < len; i++) {
        if (rt_new_[i] == 0x0D && (rt_have_ >> (i / per)) & 1u) {
            end = i;
            break;
        }
    }
    const size_t segs = end == len ? 16 : end / per + 1;
    const unsigned mask = segs >= 16 ? 0xFFFFu : (1u << segs) - 1;
    if ((rt_have_ & mask) == mask) {
        std::string t(rt_new_.begin(), rt_new_.begin() + static_cast<std::ptrdiff_t>(end));
        while (!t.empty() && t.back() == ' ') t.pop_back();
        text_pending_ = false;
        if (t != info_.text) {
            info_.text = t;
            // the tags were of the text before
            info_.tags.clear();
            text_changed_ = true;
            info_.changes++;
        }
    }
}

// the name of the programme type: 8 characters, four in a group; each
// half is taken when it came the same twice
void RdsDecoder::groupPtyn(unsigned b) {
    const int flag = (b >> 4) & 1;
    const size_t seg = b & 1;
    if (flag != ptyn_flag_) {
        ptyn_flag_ = flag;
        ptyn_.forget();
    }
    const uint8_t c[4] = {textChar(static_cast<uint8_t>(grp_[2] >> 8)), textChar(static_cast<uint8_t>(grp_[2] & 0xFF)),
                          textChar(static_cast<uint8_t>(grp_[3] >> 8)), textChar(static_cast<uint8_t>(grp_[3] & 0xFF))};
    ptyn_.put(seg, c);
    if (ptyn_.confirmed()) {
        const std::string name(ptyn_.bytes.begin(), ptyn_.bytes.end());
        if (name != info_.ptyn) {
            info_.ptyn = name;
            info_.changes++;
        }
    }
}

// the long name: up to 32 bytes of UTF-8, four in a group, ended by a
// carriage return when it is shorter; each group twice the same
void RdsDecoder::groupLongPs(unsigned b) {
    const size_t seg = b & 7;
    const uint8_t c[4] = {static_cast<uint8_t>(grp_[2] >> 8), static_cast<uint8_t>(grp_[2] & 0xFF),
                          static_cast<uint8_t>(grp_[3] >> 8), static_cast<uint8_t>(grp_[3] & 0xFF)};
    lps_.put(seg, c);
    size_t end = 32;
    for (size_t i = 0; i < 32; i++) {
        if (lps_.bytes[i] == 0x0D && lps_.seen[i / 4]) {
            end = i;
            break;
        }
    }
    if (!lps_.confirmed(end == 32 ? 8 : end / 4 + 1)) return;
    std::string name(lps_.bytes.begin(), lps_.bytes.begin() + static_cast<std::ptrdiff_t>(end));
    while (!name.empty() && (name.back() == ' ' || name.back() == 0)) name.pop_back();
    // UTF-8, and nothing below a space: else it is not a name
    bool ok = !name.empty();
    for (size_t i = 0; ok && i < name.size();) {
        const uint8_t ch = static_cast<uint8_t>(name[i]);
        const size_t n = ch < 0x80 ? 1 : (ch >> 5) == 6 ? 2 : (ch >> 4) == 14 ? 3 : (ch >> 3) == 30 ? 4 : 0;
        ok = n != 0 && ch >= 0x20 && i + n <= name.size();
        for (size_t k = 1; ok && k < n; k++) ok = (static_cast<uint8_t>(name[i + k]) & 0xC0) == 0x80;
        i += n;
    }
    if (ok && name != info_.long_ps) {
        info_.long_ps = name;
        info_.changes++;
    }
}

void RdsDecoder::groupRtPlus(unsigned b, int type, int version) {
    // RadioText Plus, in the group its application said: two tags (content
    // type, start and length - 1 in the text) and the item bits; taken when
    // a group came twice the same
    if (rtplus_group_ >= 0 && static_cast<int>(type * 2 + version) == rtplus_group_) {
        const uint64_t key = (static_cast<uint64_t>(b & 0x1F) << 32) | (static_cast<uint64_t>(grp_[2]) << 16) | grp_[3];
        const bool twice = key == rtplus_last_;
        rtplus_last_ = key;
        if (twice && !text_pending_) {
            std::vector<Info::Tag> tags;
            const uint8_t t1 = static_cast<uint8_t>(((b & 7) << 3) | (grp_[2] >> 13));
            const uint8_t s1 = (grp_[2] >> 7) & 0x3F, l1 = (grp_[2] >> 1) & 0x3F;
            const uint8_t t2 = static_cast<uint8_t>(((grp_[2] & 1) << 5) | (grp_[3] >> 11));
            const uint8_t s2 = (grp_[3] >> 5) & 0x3F, l2 = grp_[3] & 0x1F;
            if (t1) tags.push_back({t1, s1, l1});
            if (t2) tags.push_back({t2, s2, l2});
            const bool toggle = (b >> 4) & 1, running = (b >> 3) & 1;
            if (tags != info_.tags || toggle != info_.item_toggle || running != info_.item_running || text_changed_) {
                info_.tags = tags;
                info_.item_toggle = toggle;
                info_.item_running = running;
                text_changed_ = false;
                info_.changes++;
            }
        }
    }
}

}  // namespace air
}  // namespace tvhair
