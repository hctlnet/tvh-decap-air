// The stations in a window of the spectrum
//
// SPDX-License-Identifier: GPL-3.0-or-later
#include "radio_scan.hpp"

#include "spectrum.hpp"

#include <algorithm>
#include <cmath>

namespace tvhair {
namespace air {

namespace {
constexpr uint64_t kRate = 2048000;
constexpr uint64_t kPeriod = 2 * kRate;                 // bytes of a second
constexpr uint64_t kSurveyAt = kPeriod / 4;             // a quarter of a second into it
constexpr size_t kSurveyBytes = 64 * 2 * kSpectrumBins;    // 64 spectra: 64 ms
constexpr int kBins = kSpectrumBins;

// What it takes to be a find is less than what a receiver needs: a find
// that is no station costs a second and a half of one receiver, a station
// that is no find is lost.
//
// The noise is the median of the kHz of the spectrum where it is taken.
// The spectrum is the mean of 64 (kSurveyBytes): the power of noise in a
// kHz is then about the same in each, its median 0.02 dB under its mean
// (of a single spectrum it would be 1.6 dB, ln 2). The thresholds are over
// that median; they were set with 1.6 dB more on it.
//
// FM: the 120 kHz around the frequency hold 7.6 dB more than as much noise,
// and more than the same around the raster frequencies next to it (a
// station is wider than the raster: it shows at its neighbours too).
constexpr int kFmReach = 840, kFmHalf = 60, kFmNoise = 900, kFmApart = 150;
constexpr double kFmOver = 7.6;
// AM: a carrier 11.6 dB over the noise of a kHz 3 to 20 kHz beside it, and
// the strongest within 4 kHz (a carrier shows in the kHz next to its own,
// and stations are 5 kHz apart or more: with a raster of 1 kHz every
// carrier is found where it is, whatever raster the band has); not in the
// middle of the window, where the converter of the radio has a carrier of
// its own (its DC offset).
constexpr int kAmReach = 880, kAmNear = 3, kAmFar = 20, kAmApart = 4;
constexpr double kAmOver = 11.6;

// The spectrum cannot tell which of the frequencies of a narrow raster a
// station is at: with 50 kHz the strongest find may be the one next to it.
// The receiver can: it follows the carrier and says how far off it is. A
// receiver that has a signal as good as a station's (the 30 dB of audio the
// receiver itself asks for), but that far off, makes the frequency of the
// raster next to where the carrier is the next find.
constexpr double kFmSnrDb = 30.0, kFmNeighbourHz = 75000.0;
// a receiver is looked at twice before it tells: a station is there both
// times (the automatic gain of a radio may still be settling at the first)
constexpr uint64_t kFmLook = kPeriod, kFmTell = kPeriod * 3 / 2;
constexpr uint64_t kAmLook = kPeriod * 3 / 2, kAmTell = kPeriod * 2;

double meanDb(const float* db, int from, int to) {
    double sum = 0;
    for (int i = from; i <= to; i++) sum += std::pow(10.0, db[i + kBins / 2] / 10.0);
    return 10 * std::log10(sum / (to - from + 1) + 1e-15);
}

double medianDb(const float* db, int from, int to, int from2, int to2) {
    std::vector<float> v;
    for (int i = from; i <= to; i++) v.push_back(db[i + kBins / 2]);
    for (int i = from2; i <= to2; i++) v.push_back(db[i + kBins / 2]);
    if (v.empty()) return 0;
    std::nth_element(v.begin(), v.begin() + static_cast<long>(v.size() / 2), v.end());
    return v[v.size() / 2];
}
} // namespace

RadioScan::RadioScan(Kind kind, uint64_t centre_hz, uint32_t raster_hz)
    : kind_(kind), centre_(centre_hz), raster_(raster_hz ? raster_hz : (kind == Kind::Fm ? 100000 : 9000)) {
    spec_iq_.reserve(kSurveyBytes);
}

void RadioScan::feedCu8(const uint8_t* iq, size_t bytes) {
    bytes &= ~static_cast<size_t>(1);
    if (!iq || bytes == 0) return;
    for (auto& t : tries_) {
        if (t.fm) t.fm->feedCu8(iq, bytes);
        if (t.am) t.am->feedCu8(iq, bytes);
        t.fed += bytes;
    }
    // which have told (what they found goes into the stations), then they go
    for (auto& t : tries_) t.done = decided(t);
    tries_.erase(std::remove_if(tries_.begin(), tries_.end(), [](const Try& t) { return t.done; }), tries_.end());
    collect(iq, bytes);
    start();
}

// the samples of a spectrum: the 64 ms after the first quarter of each second
void RadioScan::collect(const uint8_t* iq, size_t bytes) {
    while (bytes > 0 && surveys_ < kSurveys) {
        size_t n;
        if (period_at_ < kSurveyAt) {
            n = static_cast<size_t>(std::min<uint64_t>(bytes, kSurveyAt - period_at_));
        } else if (period_at_ < kSurveyAt + kSurveyBytes) {
            n = static_cast<size_t>(std::min<uint64_t>(bytes, kSurveyAt + kSurveyBytes - period_at_));
            spec_iq_.insert(spec_iq_.end(), iq, iq + n);
        } else {
            n = static_cast<size_t>(std::min<uint64_t>(bytes, kPeriod - period_at_));
        }
        period_at_ += n;
        iq += n;
        bytes -= n;
        if (period_at_ == kSurveyAt + kSurveyBytes) {
            survey();
            spec_iq_.clear();
            surveys_++;
        }
        if (period_at_ == kPeriod) period_at_ = 0;
    }
}

void RadioScan::survey() {
    float db[kBins];
    if (iqSpectrum(spec_iq_.data(), spec_iq_.size(), db) <= 0) return;

    const bool fm = kind_ == Kind::Fm;
    const int reach = fm ? kFmReach : kAmReach;
    const int64_t first = static_cast<int64_t>((centre_ - static_cast<uint64_t>(reach) * 1000 + raster_ - 1) / raster_);
    const int64_t last = static_cast<int64_t>((centre_ + static_cast<uint64_t>(reach) * 1000) / raster_);
    const double fm_floor = fm ? medianDb(db, -kFmNoise, kFmNoise, 0, -1) : 0;

    std::vector<Find> finds;
    for (int64_t k = first; k <= last; k++) {
        const uint64_t hz = static_cast<uint64_t>(k) * raster_;
        const int o = static_cast<int>(std::lround((static_cast<double>(hz) - static_cast<double>(centre_)) / 1000.0));
        double over;
        if (fm) {
            over = meanDb(db, o - kFmHalf, o + kFmHalf) - fm_floor;
            if (over <= kFmOver) continue;
        } else {
            if (std::abs(o) < kAmNear) continue;
            const double floor = medianDb(db, o - kAmFar, o - kAmNear, o + kAmNear, o + kAmFar);
            const double peak = std::max({db[o - 1 + kBins / 2], db[o + kBins / 2], db[o + 1 + kBins / 2]});
            if (peak - floor <= kAmOver) continue;
            // (the carrier may be between this kHz and the next; which of
            // them it is nearer to, its own power tells)
            over = db[o + kBins / 2] - floor;
        }
        finds.push_back({static_cast<uint32_t>(hz), over});
    }
    const long long apart = (fm ? kFmApart : kAmApart) * 1000LL;
    for (const Find& f : finds) {
        // the strongest of what is next to it on the raster
        bool strongest = true;
        for (const Find& g : finds)
            if (g.hz != f.hz && std::llabs(static_cast<long long>(g.hz) - static_cast<long long>(f.hz)) <= apart &&
                (g.power > f.power || (g.power == f.power && g.hz < f.hz)))
                strongest = false;
        if (!strongest) continue;
        if (!seen_.insert(f.hz).second) continue;
        queue_.push_back(f);
    }
    std::sort(queue_.begin(), queue_.end(), [](const Find& a, const Find& b) { return a.power < b.power; });
}

// receivers for the strongest finds that wait, as many as may run
void RadioScan::start() {
    while (!queue_.empty() && tries_.size() < kMaxTries) {
        const Find f = queue_.back();
        queue_.pop_back();
        Try t;
        t.hz = f.hz;
        const double offset = static_cast<double>(f.hz) - static_cast<double>(centre_);
        if (kind_ == Kind::Fm) {
            t.fm = std::make_unique<FmDemod>();
            t.fm->setOffset(offset);
        } else {
            t.am = std::make_unique<AmDemod>();
            t.am->setOffset(offset);
        }
        tries_.push_back(std::move(t));
    }
}

// whether the receiver has told (it is done with then): a station, when one
// was there at both looks
bool RadioScan::decided(Try& t) {
    const bool fm = t.fm != nullptr;
    const bool there = fm ? t.fm->stats().carrier : t.am->stats().carrier;
    if (!t.looked && t.fed >= (fm ? kFmLook : kAmLook)) {
        t.looked = true;
        t.was_there = there;
    }
    if (t.fed < (fm ? kFmTell : kAmTell)) return false;
    if (there && t.was_there) {
        Station s;
        s.frequency_hz = t.hz;
        s.stereo = fm && t.fm->stats().stereo;
        s.snr_db = fm ? t.fm->stats().snr_db : t.am->stats().cnr_db;
        stations_.insert(std::upper_bound(stations_.begin(), stations_.end(), s,
                                          [](const Station& a, const Station& b) { return a.frequency_hz < b.frequency_hz; }),
                         s);
    } else if (fm) {
        const FmDemod::Stats& st = t.fm->stats();
        const double off = st.offset_hz;
        if (st.snr_db >= kFmSnrDb && std::fabs(off) > raster_ / 2.0 && std::fabs(off) <= kFmNeighbourHz) {
            const uint32_t hz = static_cast<uint32_t>(std::llround((t.hz + off) / raster_)) * raster_;
            // (the strongest find: its receiver starts next)
            if (hz != t.hz && seen_.insert(hz).second) queue_.push_back({hz, 1e9});
        }
    }
    return true;
}

} // namespace air
} // namespace tvhair
