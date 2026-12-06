// DAB from the air: the whole receiver, from I/Q samples to ETI-NI frames.
//
// SPDX-License-Identifier: GPL-3.0-or-later
#include "receiver.hpp"

#include "coding.hpp"
#include "../util/crc_utils.hpp"

#include <algorithm>
#include <cstring>

namespace tvhair {
namespace air {

namespace {
// clause 12: bit i of a logical frame goes out in the CIF this many CIFs
// later
const int kDelay[16] = {0, 8, 4, 12, 2, 10, 6, 14, 1, 9, 5, 13, 3, 11, 7, 15};
// the ETI frames start once the organisation of the subchannels has not
// changed for this many CIFs (FIG 0/1 of all of them heard)
constexpr uint64_t kSettleCifs = 25;
// A subchannel FIG 0/1 has not named for this many CIFs (5 s) while it named
// others is gone: FIG 0/1 comes again well within a second. Counted against
// the others, a signal that is lost for a while takes nothing away.
constexpr uint64_t kExpireCifs = 208;
// what an ETI frame has beside the logical frames: FSYNC and FC, EOH, the
// FIC, EOF and TIST; and each subchannel its STC
constexpr size_t kEtiOverhead = 8 + 4 + kFicBlockBytes + 4 + 4;
constexpr size_t kEtiStc = 4;
}  // namespace

AirReceiver::AirReceiver() : eti_(kEtiFrameSize) {
    demod_.setFrameCallback([this](const int8_t* fic, const int8_t* msc, int lost) { onFrame(fic, msc, lost); });
}

void AirReceiver::setWanted(const std::set<int>& ids) {
    all_ = false;
    wanted_ = ids;
}

AirReceiver::Stats AirReceiver::stats() const {
    Stats s;
    s.ofdm = demod_.stats();
    s.fic = fic_.stats();
    s.eti_frames = eti_frames_;
    s.msc_bits = msc_bits_;
    s.msc_bit_errors = msc_bit_errors_;
    s.subchannels = static_cast<int>(subch_.size());
    s.cif_count = last_cif_count_;
    return s;
}

std::vector<Subchannel> AirReceiver::subchannels() const {
    std::vector<Subchannel> v;
    for (const auto& kv : subch_) v.push_back(kv.second);
    return v;
}

void AirReceiver::onFrame(const int8_t* fic, const int8_t* msc, int lost) {
    // Frames the demodulator could not take (a fade) or that were in
    // samples lost before it: the logical frames are spread over 16 CIFs,
    // so what is before the gap and what is after it would be put together
    // into frames of neither. A short gap is CIFs of which nothing is known
    // (the decoders take them as erased bits, and give no logical frame
    // that has too many of them: decode()), a long one or one after the
    // sync was lost is a new start.
    if (lost > 0 && lost * kCifsPerFrame < 16)
        missing(lost * kCifsPerFrame);
    else if (lost != 0)
        restart();
    uint8_t fibs[kCifsPerFrame][kFicBlockBytes];
    cif_count_ = -1;
    for (int b = 0; b < kCifsPerFrame; b++) {
        bool ok[kFibsPerBlock];
        fic_.decodeBlock(fic + b * kFicBlockBits, fibs[b], ok);
        for (int f = 0; f < kFibsPerBlock; f++)
            if (ok[f]) parseFib(fibs[b] + f * kFibBytes, b);
    }
    expireSubchannels();
    // the CIF count of the first CIF of this frame: from FIG 0/0, else on
    // from the frame before
    int base = cif_count_;
    if (base < 0 && last_cif_count_ >= 0) base = (last_cif_count_ + 1 + kCifsPerFrame * std::max(lost, 0)) % 5000;
    dropDecoders();
    for (int c = 0; c < kCifsPerFrame; c++) {
        const int cnt = base >= 0 ? (base + c) % 5000 : -1;
        onCif(msc + static_cast<size_t>(c) * kCifBits, fibs[c], cnt);
        if (cnt >= 0) last_cif_count_ = cnt;
    }
    addDecoders();
}

void AirReceiver::parseFib(const uint8_t* fib, int block) {
    int pos = 0;
    while (pos < 30) {
        const uint8_t h = fib[pos];
        if (h == 0xFF) break;   // end marker, padding after it
        const int type = h >> 5, len = h & 0x1F;
        if (pos + 1 + len > 30) break;
        const uint8_t* d = fib + pos + 1;
        pos += 1 + len;
        if (type != 0 || len < 1) continue;
        const int cn = d[0] >> 7, oe = (d[0] >> 6) & 1, ext = d[0] & 0x1F;
        const uint8_t* p = d + 1;
        const int n = len - 1;
        if (oe) continue;
        if (ext == 0 && n >= 4) {
            // FIG 0/0: EId, change flags, AL flag, CIF count (high mod 20, low mod 250)
            const int high = p[2] & 0x1F, low = p[3];
            if (high < 20 && low < 250) cif_count_ = ((high * 250 + low) - block + 5000) % 5000;
        } else if (ext == 1 && !cn) {
            // FIG 0/1: the subchannels of the current configuration
            int i = 0;
            while (i + 3 <= n) {
                Subchannel sc;
                sc.id = p[i] >> 2;
                sc.start = ((p[i] & 3) << 8) | p[i + 1];
                if (!(p[i + 2] & 0x80)) {
                    // short form: table switch, table index
                    sc.uep = true;
                    sc.uep_index = p[i + 2] & 0x3F;
                    UepGeometry g;
                    if ((p[i + 2] & 0x40) || !uepGeometry(sc.uep_index, g)) {
                        i += 3;
                        continue;
                    }
                    sc.size = g.size;
                    sc.level = g.level;
                    sc.bitrate = g.bitrate;
                    i += 3;
                } else {
                    if (i + 4 > n) break;
                    // long form: option, protection level, size
                    sc.option = (p[i + 2] >> 4) & 7;
                    sc.level = ((p[i + 2] >> 2) & 3) + 1;
                    sc.size = ((p[i + 2] & 3) << 8) | p[i + 3];
                    EepGeometry g;
                    i += 4;
                    if (!eepGeometry(sc.option, sc.level, sc.size, g)) continue;
                    sc.bitrate = g.bitrate;
                }
                if (sc.start + sc.size > kCifCus) continue;
                takeSubchannel(sc);
            }
        }
    }
}

// A subchannel of FIG 0/1. What FIG 0/1 says last of the CUs counts: one of
// another id on any of them goes at once - the multiplex was organised anew,
// or the one there came from an information block that passed its CRC with
// errors and goes with the next FIG 0/1 of those that are there. So no two
// overlap, and all of them are in the CUs of a CIF: an ETI frame has room
// for them.
void AirReceiver::takeSubchannel(const Subchannel& sc) {
    heard_[sc.id] = cifs_;
    last_fig01_ = cifs_;
    auto it = subch_.find(sc.id);
    if (it != subch_.end() && it->second == sc) return;
    for (auto o = subch_.begin(); o != subch_.end();) {
        const Subchannel& t = o->second;
        if (o->first != sc.id && t.start < sc.start + sc.size && sc.start < t.start + t.size) {
            heard_.erase(o->first);
            o = subch_.erase(o);
        } else {
            ++o;
        }
    }
    subch_[sc.id] = sc;
    last_change_ = cifs_;
}

// what FIG 0/1 no longer names: its decoder goes with it (dropDecoders)
void AirReceiver::expireSubchannels() {
    for (auto it = subch_.begin(); it != subch_.end();) {
        auto h = heard_.find(it->first);
        if (h == heard_.end() || last_fig01_ - h->second > kExpireCifs) {
            if (h != heard_.end()) heard_.erase(h);
            it = subch_.erase(it);
            last_change_ = cifs_;
        } else {
            ++it;
        }
    }
}

// CIFs that were lost, before the frame that comes now
void AirReceiver::missing(int cifs) {
    for (int c = 0; c < cifs; c++) onCif(nullptr, nullptr, -1);
}

// the decoders start anew, and the ETI frames when they have their logical frames again
void AirReceiver::restart() {
    for (auto& kv : dec_) {
        kv.second.cifs = 0;
        kv.second.valid = false;
    }
    fic_delay_.clear();
    started_ = false;
}

// A decoder for each subchannel that is wanted, made anew when it changed.
// Those that are not to go on are dropped before the CIFs of a frame, new
// ones are made after them: the demodulator is told the symbols they need,
// and has them from the next frame on.
void AirReceiver::dropDecoders() {
    for (auto it = dec_.begin(); it != dec_.end();) {
        auto s = subch_.find(it->first);
        if (s == subch_.end() || !(s->second == it->second.sc) || !wanted(it->first))
            it = dec_.erase(it);
        else
            ++it;
    }
}

void AirReceiver::addDecoders() {
    for (const auto& kv : subch_) {
        if (!wanted(kv.first) || dec_.count(kv.first)) continue;
        Decoder d;
        d.sc = kv.second;
        if (d.sc.uep) {
            UepGeometry g;
            uepGeometry(d.sc.uep_index, g);
            for (int i = 0; i < 4; i++)
                if (g.l[i] > 0) d.groups.emplace_back(4 * g.l[i], g.pi[i]);
        } else {
            EepGeometry g;
            eepGeometry(d.sc.option, d.sc.level, d.sc.size, g);
            if (g.l1 > 0) d.groups.emplace_back(4 * g.l1, g.pi1);
            if (g.l2 > 0) d.groups.emplace_back(4 * g.l2, g.pi2);
        }
        d.info_bits = d.sc.bitrate * 24;
        for (auto& h : d.hist) h.assign(static_cast<size_t>(d.sc.size) * kCuBits, 0);
        d.frame.assign(static_cast<size_t>(d.info_bits / 8), 0);
        dec_.emplace(kv.first, std::move(d));
    }

    // a CIF is 18 symbols, the subchannel some of them
    OfdmDemod::Symbols needed{};
    const int per_cif = kMscSymbols / kCifsPerFrame;
    for (const auto& kv : dec_) {
        const Subchannel& sc = kv.second.sc;
        const int first = sc.start * kCuBits / kBitsPerSymbol;
        const int last = ((sc.start + sc.size) * kCuBits - 1) / kBitsPerSymbol;
        for (int c = 0; c < kCifsPerFrame; c++)
            for (int l = first; l <= last; l++) needed[static_cast<size_t>(1 + kFicSymbols + c * per_cif + l)] = true;
    }
    demod_.setNeeded(needed);
}

// cif: the soft bits of the CIF, nullptr for one that was lost
void AirReceiver::onCif(const int8_t* cif, const uint8_t* fic, int cif_count) {
    cifs_++;

    for (auto& kv : dec_) decode(kv.second, cif);

    // the FIC waits for the logical frames of its CIF: 15 CIFs (a CIF that
    // was lost has none, and no ETI frame)
    DelayedFic df;
    df.missing = fic == nullptr;
    if (fic) std::memcpy(df.fic.data(), fic, kFicBlockBytes);
    df.cif_count = cif_count;
    fic_delay_.push_back(df);
    if (fic_delay_.size() > 15) {
        const DelayedFic& f = fic_delay_.front();
        if (!f.missing) buildEti(f.fic.data(), f.cif_count);
        fic_delay_.pop_front();
    }
}

void AirReceiver::decode(Decoder& d, const int8_t* cif) {
    const size_t n = static_cast<size_t>(d.sc.size) * kCuBits;
    const size_t slot = d.cifs % 16;
    if (cif)
        std::memcpy(d.hist[slot].data(), cif + static_cast<size_t>(d.sc.start) * kCuBits, n);
    else
        std::fill(d.hist[slot].begin(), d.hist[slot].end(), 0);
    d.gone[slot] = cif == nullptr;
    d.cifs++;
    if (d.cifs < 16) return;

    // A logical frame has a sixteenth of its bits in each of 16 CIFs: with e
    // of them lost, the bits that are left are a code of the rate of the
    // subchannel times 16 / (16 - e). Up to 4/5, the weakest code a
    // subchannel may have (EEP 4-B), the frame is decoded; beyond that
    // nothing can put it right, and what a decoder made of it would go out
    // as audio. It is no frame then: its place in the ETI frame is empty,
    // as that of a subchannel that is not decoded.
    int e = 0;
    for (bool g : d.gone) e += g;
    if (e > 0 && static_cast<uint64_t>(d.info_bits) * 16 * 5 > static_cast<uint64_t>(n) * static_cast<uint64_t>(16 - e) * 4) {
        d.valid = false;
        return;
    }

    // logical frame m = this CIF - 15: its bit i came in CIF m + kDelay[i % 16]
    const uint64_t m = d.cifs - 16;
    deint_.resize(n);
    const int8_t* row[16];
    for (int r = 0; r < 16; r++) row[r] = d.hist[(m + static_cast<uint64_t>(kDelay[r])) % 16].data();
    for (size_t i = 0; i < n; i += 16)     // n is a multiple of 64
        for (size_t r = 0; r < 16; r++) deint_[i + r] = row[r][i + r];

    mother_.resize(static_cast<size_t>(4 * (d.info_bits + 6)));
    bits_.resize(static_cast<size_t>(d.info_bits));
    depuncture(deint_.data(), d.groups, mother_.data());
    viterbiDecode(mother_.data(), d.info_bits, bits_.data());

    recoded_.resize(mother_.size());
    countCorrected(mother_.data(), bits_.data(), d.info_bits, recoded_.data(), msc_bits_, msc_bit_errors_);

    energyDispersal(bits_.data(), bits_.size());
    const uint8_t* b = bits_.data();
    for (size_t i = 0; i < d.frame.size(); i++, b += 8)     // the bits are a multiple of 8
        d.frame[i] = static_cast<uint8_t>(b[0] << 7 | b[1] << 6 | b[2] << 5 | b[3] << 4 | b[4] << 3 | b[5] << 2 | b[6] << 1 | b[7]);
    d.valid = true;
}

void AirReceiver::buildEti(const uint8_t* fic, int cif_count) {
    // (nothing takes them: a probe)
    if (!eti_cb_) return;
    if (!started_) {
        if (subch_.empty() || cifs_ - last_change_ < kSettleCifs) return;
        for (const auto& kv : dec_)
            if (!kv.second.valid) return;
        started_ = true;
    }

    std::vector<const Subchannel*> all;
    for (const auto& kv : subch_) all.push_back(&kv.second);
    std::sort(all.begin(), all.end(), [](const Subchannel* a, const Subchannel* b) { return a->start < b->start; });
    // The subchannels in the order of their start. Those of FIG 0/1 fit
    // into the frame (takeSubchannel: they do not overlap, so they are 864
    // CUs at most); the bound is kept all the same, as what holds the frame
    // in its buffer whatever a later change makes of the list
    std::vector<const Subchannel*> list;
    size_t size = kEtiOverhead;
    for (const Subchannel* s : all) {
        const size_t need = kEtiStc + static_cast<size_t>(s->bitrate) * 3;
        if (size + need > kEtiFrameSize) continue;
        size += need;
        list.push_back(s);
    }
    const int nst = static_cast<int>(list.size());
    int stl_sum = 0;
    for (const Subchannel* s : list) stl_sum += s->bitrate * 3 / 8;
    const int fl = nst + 1 + kFicBlockBytes / 4 + 2 * stl_sum;   // words of 32 bits: STC, EOH, MST

    uint8_t* f = eti_.data();
    std::fill(eti_.begin(), eti_.end(), 0x55);
    const int fct = cif_count >= 0 ? cif_count % 250 : static_cast<int>(eti_frames_ % 250);
    const int fp = cif_count >= 0 ? cif_count % 8 : static_cast<int>(eti_frames_ % 8);
    f[0] = 0xFF;   // ERR: no error
    if (eti_frames_ & 1) {
        f[1] = 0xF8; f[2] = 0xC5; f[3] = 0x49;
    } else {
        f[1] = 0x07; f[2] = 0x3A; f[3] = 0xB6;
    }
    f[4] = static_cast<uint8_t>(fct);
    f[5] = static_cast<uint8_t>(0x80 | nst);   // FICF: a FIC
    f[6] = static_cast<uint8_t>(fp << 5 | 1 << 3 | (fl >> 8));   // MID 1: mode I
    f[7] = static_cast<uint8_t>(fl & 0xFF);
    size_t pos = 8;
    for (const Subchannel* s : list) {
        const int tpl = s->uep ? (0x10 | (s->level - 1)) : (0x20 | (s->option << 2) | (s->level - 1));
        const int stl = s->bitrate * 3 / 8;
        f[pos++] = static_cast<uint8_t>(s->id << 2 | (s->start >> 8));
        f[pos++] = static_cast<uint8_t>(s->start & 0xFF);
        f[pos++] = static_cast<uint8_t>(tpl << 2 | (stl >> 8));
        f[pos++] = static_cast<uint8_t>(stl & 0xFF);
    }
    f[pos++] = 0;   // MNSC
    f[pos++] = 0;
    const uint16_t hcrc = crc16_ccitt_xor(f + 4, pos - 4);
    f[pos++] = static_cast<uint8_t>(hcrc >> 8);
    f[pos++] = static_cast<uint8_t>(hcrc & 0xFF);

    const size_t mst = pos;
    std::memcpy(f + pos, fic, kFicBlockBytes);
    pos += kFicBlockBytes;
    for (const Subchannel* s : list) {
        const size_t len = static_cast<size_t>(s->bitrate * 3);
        auto it = dec_.find(s->id);
        if (it != dec_.end() && it->second.valid)
            std::memcpy(f + pos, it->second.frame.data(), len);
        else
            std::memset(f + pos, 0, len);
        pos += len;
    }
    const uint16_t dcrc = crc16_ccitt_xor(f + mst, pos - mst);
    f[pos++] = static_cast<uint8_t>(dcrc >> 8);
    f[pos++] = static_cast<uint8_t>(dcrc & 0xFF);
    f[pos++] = 0xFF;   // RFU
    f[pos++] = 0xFF;
    std::memset(f + pos, 0xFF, 4);   // TIST: none
    eti_frames_++;
    eti_cb_(f, kEtiFrameSize);
}

}  // namespace air
}  // namespace tvhair
