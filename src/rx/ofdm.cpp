// DAB from the air: the OFDM demodulator of transmission mode I.
//
// SPDX-License-Identifier: GPL-3.0-or-later
#include "ofdm.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#if defined(__SSE2__)
#include <emmintrin.h>
#endif

namespace tvhair {
namespace air {

namespace {
// The FFT window starts this far into the guard interval: an impulse
// response that comes a little early still stays out of the previous
// symbol. The phase ramp it gives the carriers is the same in every
// symbol and drops out of the differential demodulation.
constexpr int kBackoff = 32;
// how far the integer frequency offset is searched, in carriers (kHz)
constexpr int kIntSearch = 35;
// below this peak / mean of the impulse response there is no DAB signal.
// In noise alone the largest of the 2048 values is about 8 to 15 times the
// mean; a signal 5 dB under the noise gives some hundred.
constexpr double kMinPrsQuality = 40.0;
// the phase reference found at a carrier shift must stand out this much
// over the mean of the other shifts
constexpr double kMinShiftRatio = 4.0;
// a receiver clock is off by less than this (samples per frame: 200 ppm)
constexpr double kMaxDrift = 40.0;
}  // namespace

OfdmDemod::OfdmDemod()
    : fft_(false), ifft_(true), shift_(kTu), sym_(kTu), prev_(kTu), rot_(kCarriers), bin_(kCarriers),
      dre_(kCarriers), dim_(kCarriers), soft_(static_cast<size_t>(kFicBits + kMscBits)) {
    const std::vector<int>& fi = frequencyInterleaver();
    for (int n = 0; n < kCarriers; n++) bin_[static_cast<size_t>(n)] = (fi[static_cast<size_t>(n)] + kTu) % kTu;
    setNeeded(Symbols{});
}

void OfdmDemod::setNeeded(const Symbols& needed) {
    Symbols n = needed;
    n[0] = false;
    for (int l = 1; l <= kFicSymbols; l++) n[static_cast<size_t>(l)] = true;
    if (n == needed_ && fft_needed_[0]) return;
    needed_ = n;
    // differential: the bits of a symbol are its carriers against those of
    // the symbol before
    for (int l = 0; l < kSymbols; l++)
        fft_needed_[static_cast<size_t>(l)] = l == 0 || n[static_cast<size_t>(l)] || (l + 1 < kSymbols && n[static_cast<size_t>(l + 1)]);
    std::fill(soft_.begin(), soft_.end(), 0);
}

void OfdmDemod::lost(int64_t samples) {
    // A gap of a known length, short, while the frames are followed: they
    // go on in their raster behind it (a frame is kFrame samples and the
    // drift of the clock after the one before, lost samples or not). What
    // is buffered is of before the gap and has no whole frame: it goes with
    // the gap, and the next frame is the first one that starts in the
    // samples to come. It is put out with the number of frames between it
    // and the last one, which a receiver fills (AirReceiver::missing)
    if (synced_ && settled_ && samples > 0 && samples <= kKeepFrames * static_cast<int64_t>(kFrame)) {
        const double frame = kFrame + drift_;
        const int64_t end = static_cast<int64_t>(fill_) + samples;      // the first sample to come, as an index of buf_
        int64_t next = static_cast<int64_t>(start_);
        if (next < end) next += std::llround(std::ceil(static_cast<double>(end - next) / frame) * frame);
        dropped_ += static_cast<uint64_t>(end);
        fill_ = 0;
        start_ = static_cast<size_t>(std::max<int64_t>(0, next - end));
        return;
    }
    // else what is buffered is of before the gap, and no frame goes on into
    // what comes: the frames are found anew
    dropped_ += fill_;
    fill_ = 0;
    start_ = 0;
    if (synced_) stats_.sync_losses++;
    synced_ = settled_ = false;
    stats_.synced = false;
    bad_frames_ = 0;
    // (the next frame put out is a first one: the decoders start anew)
    last_out_ = -1;
}

// room for n more samples behind the fill_ there are
void OfdmDemod::room(size_t n) {
    if (fill_ + n > buf_.size()) buf_.resize(std::max(2 * buf_.size(), fill_ + n + static_cast<size_t>(kFrame)));
}

void OfdmDemod::feed(const cf* x, size_t n) {
    room(n);
    std::copy(x, x + n, buf_.begin() + static_cast<std::ptrdiff_t>(fill_));
    fill_ += n;
    stats_.samples += n;
    process();
}

void OfdmDemod::feedCu8(const uint8_t* iq, size_t bytes) {
    const float* levels = cu8Levels();
    const size_t n = bytes / 2;
    room(n);
    float* out = reinterpret_cast<float*>(buf_.data() + fill_);
    for (size_t i = 0; i < 2 * n; i++) out[i] = levels[iq[i]];
    fill_ += n;
    stats_.samples += n;
    process();
}

long OfdmDemod::findNull(size_t from, size_t span) const {
    // the window of the length of the null symbol with the least power
    const size_t w = kTnull;
    double sum = 0, total = 0;
    for (size_t i = 0; i < w; i++) sum += std::norm(buf_[from + i]);
    double best = sum;
    size_t at = from;
    for (size_t i = from; i + w < from + span + w; i++) {
        total += std::norm(buf_[i]);
        if (sum < best) {
            best = sum;
            at = i;
        }
        sum += std::norm(buf_[i + w]) - std::norm(buf_[i]);
    }
    const double mean = total / static_cast<double>(span);
    if (mean <= 0 || best / w > 0.5 * mean) return -1;
    return static_cast<long>(at);
}

void OfdmDemod::process() {
    for (;;) {
        if (!synced_) {
            if (fill_ < start_ + 2 * static_cast<size_t>(kFrame)) break;
            const long at = findNull(start_, kFrame);
            if (at < 0) {
                start_ += kFrame;
            } else {
                start_ = static_cast<size_t>(at);
                synced_ = true;
                settled_ = false;
                bad_frames_ = 0;
            }
        } else {
            // the frame and a little more: the timing may move it on
            if (fill_ < start_ + kFrame + kTs) break;
            int err = 0;
            // (the error of the first frame is where the null symbol was
            // found, not a drift: that is learnt from the frames after it)
            const bool was_settled = settled_;
            if (!demodFrame(start_, err)) {
                if (++bad_frames_ >= 4) {
                    synced_ = false;
                    stats_.synced = false;
                    stats_.sync_losses++;
                    // the frequency is looked for anew (what was followed may
                    // have been wrong: that is one way to lose the frames).
                    // The drift of the clock stays, as after samples that
                    // were lost: it is of the stick, a fade does not change it
                    cfo_int_ = cfo_frac_ = 0;
                }
                start_ += kFrame;
            } else {
                bad_frames_ = 0;
                // follow the timing: the error of this frame wholly, and the
                // drift from frame to frame (a clock off by some ppm) learnt
                // from the errors that are left
                if (was_settled) drift_ = std::max(-kMaxDrift, std::min(kMaxDrift, drift_ + 0.25 * err));
                const long step = err + std::lround(drift_);
                start_ = static_cast<size_t>(static_cast<long>(start_) + kFrame + step);
                stats_.clock_ppm = drift_ / kFrame * 1e6;
            }
        }
        // drop what lies before the next frame
        if (start_ > static_cast<size_t>(2 * kFrame)) {
            const size_t drop = start_ - kTs;
            std::memmove(static_cast<void*>(buf_.data()), buf_.data() + drop, (fill_ - drop) * sizeof(cf));
            dropped_ += drop;
            fill_ -= drop;
            start_ -= drop;
        }
    }
}

bool OfdmDemod::demodFrame(size_t s, int& timing_error) {
    const cf* x = buf_.data() + s;

    // the fraction of a carrier spacing the frequency is off: from the
    // correlation of each guard interval with the end of its symbol
    double corr_re = 0, corr_im = 0;
    for (int l = 0; l < kSymbols; l++) {
        const float* a = reinterpret_cast<const float*>(x + kTnull + l * kTs);
        const float* b = a + 2 * kTu;
        float re = 0, im = 0;
        int n = 0;
#if defined(__SSE2__)
        // two samples at a time: the sums of a.re b.re and a.im b.im, and of
        // a.re b.im and a.im b.re
        __m128 same = _mm_setzero_ps(), cross = _mm_setzero_ps();
        for (; n + 4 <= 2 * kGuard; n += 4) {
            const __m128 va = _mm_loadu_ps(a + n), vb = _mm_loadu_ps(b + n);
            same = _mm_add_ps(same, _mm_mul_ps(va, vb));
            cross = _mm_add_ps(cross, _mm_mul_ps(va, _mm_shuffle_ps(vb, vb, _MM_SHUFFLE(2, 3, 0, 1))));
        }
        float s[4], c[4];
        _mm_storeu_ps(s, same);
        _mm_storeu_ps(c, cross);
        re = s[0] + s[1] + s[2] + s[3];
        im = c[1] + c[3] - c[0] - c[2];
#endif
        for (; n < 2 * kGuard; n += 2) {
            re += a[n] * b[n] + a[n + 1] * b[n + 1];
            im += a[n + 1] * b[n] - a[n] * b[n + 1];
        }
        corr_re += re;
        corr_im += im;
    }
    // It is known only within half a carrier spacing (+-500 Hz). Once the
    // whole carriers are found the offset is followed from frame to frame:
    // one that moves over that edge (a stick that warms up) makes the
    // fraction jump by a spacing, which goes to the whole carriers instead
    const double spacing = kSampleRate / kTu;
    const double int_before = cfo_int_;
    cfo_frac_ = -std::atan2(corr_im, corr_re) / (2 * M_PI) * spacing;
    if (settled_) {
        if (cfo_frac_ - good_frac_ > spacing / 2) cfo_int_ -= spacing;
        else if (cfo_frac_ - good_frac_ < -spacing / 2) cfo_int_ += spacing;
    }
    const double cfo = cfo_int_ + cfo_frac_;

    // noise from the null symbol, signal from the symbols
    double pnull = 0, psig = 0;
    for (int n = 200; n < kTnull - 200; n++) pnull += std::norm(x[n]);
    pnull /= (kTnull - 400);
    for (int n = kTnull; n < kFrame; n += 7) psig += std::norm(x[n]);
    psig /= (kFrame - kTnull) / 7.0;

    // The frequency offset is taken from each symbol that is used, with a
    // phase that starts anew in each of them: against a phase that runs on
    // through the frame, each symbol is turned by the same angle more than
    // the one before (the offset over the length of a symbol). In the
    // differential demodulation that is one turn of all carriers, taken
    // back with the one of the clock below; the reference symbol is used by
    // its magnitudes and from carrier to carrier only.
    const double w = -2 * M_PI * cfo / kSampleRate;
    {
        const double c = std::cos(w), s = std::sin(w);
        double re = 1, im = 0;
        for (int n = 0; n < kTu; n++) {
            shift_[static_cast<size_t>(n)] = cf(static_cast<float>(re), static_cast<float>(im));
            const double t = re * c - im * s;
            im = re * s + im * c;
            re = t;
        }
    }

    const std::vector<cf>& prs = phaseReference();
    auto window = [&](int l, std::vector<cf>& out) {
        const float* p = reinterpret_cast<const float*>(x + kTnull + l * kTs + kGuard - kBackoff);
        const float* r = reinterpret_cast<const float*>(shift_.data());
        float* o = reinterpret_cast<float*>(out.data());
        for (int n = 0; n < 2 * kTu; n += 2) {
            o[n] = p[n] * r[n] - p[n + 1] * r[n + 1];
            o[n + 1] = p[n] * r[n + 1] + p[n + 1] * r[n];
        }
        fft_.run(out.data());
    };

    // the phase reference symbol
    window(0, prev_);

    // a frequency offset of whole carriers: the phase reference correlated
    // differentially (from carrier to carrier, so the timing does not count)
    // at each shift
    if (!settled_) {
        int best_m = 0;
        double best = -1, sum = 0;
        for (int m = -kIntSearch; m <= kIntSearch; m++) {
            cf acc(0, 0);
            for (int k = -768; k < 768; k++) {
                const cf p = prs[(k + kTu) % kTu] * std::conj(prs[(k + 1 + kTu) % kTu]);
                const cf y = prev_[(k + m + kTu) % kTu] * std::conj(prev_[(k + m + 1 + kTu) % kTu]);
                acc += y * std::conj(p);
            }
            sum += std::abs(acc);
            if (std::abs(acc) > best) {
                best = std::abs(acc);
                best_m = m;
            }
        }
        // no shift stands out: no phase reference here (noise)
        if (best < kMinShiftRatio * (sum - best) / (2 * kIntSearch)) return false;
        if (best_m != 0) {
            // the next frame is taken with it
            cfo_int_ += best_m * (kSampleRate / kTu);
            timing_error = 0;
            return true;
        }
    }

    // the timing: the impulse response of the channel from the phase
    // reference; its peak lies at kBackoff when the frame is where assumed
    for (int b = 0; b < kTu; b++) sym_[b] = prev_[b] * std::conj(prs[b]);
    ifft_.run(sym_.data());
    int peak = 0;
    double pk = 0, mean = 0;
    for (int b = 0; b < kTu; b++) {
        const double a = std::norm(sym_[b]);
        mean += a;
        if (a > pk) {
            pk = a;
            peak = b;
        }
    }
    mean /= kTu;
    const double quality = mean > 0 ? pk / mean : 0;
    stats_.prs_quality = quality;
    if (quality < kMinPrsQuality) {
        // (no phase reference: nor is the fraction one to follow)
        cfo_int_ = int_before;
        return false;
    }
    good_frac_ = cfo_frac_;
    if (peak > kTu / 2) peak -= kTu;
    timing_error = peak - kBackoff;
    stats_.timing_error = timing_error;
    if (!settled_) {
        // first frame: take the timing, put out from the next one on
        settled_ = true;
        return true;
    }

    if (!stats_.synced) stats_.syncs++;
    stats_.synced = true;
    stats_.cfo_hz = cfo;
    stats_.snr_db = pnull > 0 && psig > pnull ? 10 * std::log10((psig - pnull) / pnull) : 0;

    // the data symbols: differential QPSK against the symbol before, the
    // frequency interleaving taken back. A clock that is off moves each
    // symbol a little against the window: a receiver that takes more
    // samples than the frames have (drift_ > 0) has its window earlier
    // into each symbol than into the one before, by drift per symbol, and
    // a window that is d samples early turns carrier k by -2 pi k d / kTu
    // (the phase reference has its peak at +d then, see the timing above).
    // From symbol to symbol that is -turn k, which is taken back. The turn
    // of the frequency offset over a symbol, see above, is the same for
    // all carriers.
    const std::vector<int>& fi = frequencyInterleaver();
    const double turn = 2 * M_PI * (drift_ * kTs / kFrame) / kTu;
    const double offset_turn = w * kTs;
    {
        // carrier k is turned by offset_turn + turn k: from carrier to
        // carrier by the same step, up from 0 and down from 0
        const double c = std::cos(turn), s = std::sin(turn);
        double up_re = std::cos(offset_turn), up_im = std::sin(offset_turn);
        double down_re = up_re, down_im = up_im;
        std::vector<cf>& by_carrier = sym_;     // free here; index k + kCarriers / 2
        for (int k = 1; k <= kCarriers / 2; k++) {
            double t = up_re * c - up_im * s;   // times e^(j turn)
            up_im = up_im * c + up_re * s;
            up_re = t;
            t = down_re * c + down_im * s;      // times e^(-j turn)
            down_im = down_im * c - down_re * s;
            down_re = t;
            by_carrier[static_cast<size_t>(kCarriers / 2 + k)] = cf(static_cast<float>(up_re), static_cast<float>(up_im));
            by_carrier[static_cast<size_t>(kCarriers / 2 - k)] = cf(static_cast<float>(down_re), static_cast<float>(down_im));
        }
        for (int n = 0; n < kCarriers; n++)
            rot_[static_cast<size_t>(n)] = by_carrier[static_cast<size_t>(kCarriers / 2 + fi[static_cast<size_t>(n)])];
    }
    const int* bin = bin_.data();
    float* dre = dre_.data();
    float* dim = dim_.data();
    const float* rot = reinterpret_cast<const float*>(rot_.data());
    for (int l = 1; l < kSymbols; l++) {
        if (!fft_needed_[static_cast<size_t>(l)]) continue;
        window(l, sym_);
        if (needed_[static_cast<size_t>(l)]) {
            // prev_ is the symbol before: it was needed for this one
            const float* a = reinterpret_cast<const float*>(sym_.data());
            const float* b = reinterpret_cast<const float*>(prev_.data());
            float amp = 0;
            for (int n = 0; n < kCarriers; n++) {
                const int k = 2 * bin[n];
                const float re = a[k] * b[k] + a[k + 1] * b[k + 1];
                const float im = a[k + 1] * b[k] - a[k] * b[k + 1];
                dre[n] = re;
                dim[n] = im;
                amp += std::fabs(re) + std::fabs(im);
            }
            amp /= 2 * kCarriers;
            const float scale = amp > 0 ? 64.0f / amp : 0.0f;
            int8_t* out = soft_.data() + static_cast<size_t>(l - 1) * kBitsPerSymbol;
            for (int n = 0; n < kCarriers; n++) {
                const float re = (dre[n] * rot[2 * n] - dim[n] * rot[2 * n + 1]) * scale;
                const float im = (dre[n] * rot[2 * n + 1] + dim[n] * rot[2 * n]) * scale;
                const float cre = std::max(-127.0f, std::min(127.0f, re));
                const float cim = std::max(-127.0f, std::min(127.0f, im));
                out[n] = static_cast<int8_t>(static_cast<int>(cre + (cre < 0 ? -0.5f : 0.5f)));
                out[n + kCarriers] = static_cast<int8_t>(static_cast<int>(cim + (cim < 0 ? -0.5f : 0.5f)));
            }
        }
        std::swap(prev_, sym_);
    }
    stats_.frames++;
    // the frames between this one and the one put out before (frames are
    // kFrame samples apart, give or take the drift of the clock)
    const int64_t at = static_cast<int64_t>(dropped_ + s);
    const int lost = last_out_ < 0 ? -1
                                   : static_cast<int>(std::max<int64_t>(
                                         0, std::llround(static_cast<double>(at - last_out_) / kFrame) - 1));
    last_out_ = at;
    if (cb_) cb_(soft_.data(), soft_.data() + kFicBits, lost);
    return true;
}

}  // namespace air
}  // namespace tvhair
