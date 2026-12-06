// The building blocks of the receivers
//
// SPDX-License-Identifier: GPL-3.0-or-later
#include "dsp.hpp"

#include <algorithm>
#include <cmath>

#if defined(__SSE2__)
#include <emmintrin.h>
#endif

namespace tvhair {
namespace air {

namespace {
constexpr double kTwoPi = 2 * M_PI;

// zeroth order modified Bessel function of the first kind
double bessel0(double x) {
    double sum = 1, term = 1;
    for (int k = 1; k < 40; k++) {
        term *= (x / (2 * k)) * (x / (2 * k));
        sum += term;
    }
    return sum;
}
}  // namespace

Fft::Fft(bool inverse) : wr_(kTu), wi_(kTu), rev_(kTu), re_(kTu), im_(kTu) {
    const double sign = inverse ? 1.0 : -1.0;
    for (int h = 1; h < kTu; h <<= 1) {
        for (int j = 0; j < h; j++) {
            const double a = sign * 2 * M_PI * j / (2 * h);
            wr_[static_cast<size_t>(h + j)] = static_cast<float>(std::cos(a));
            wi_[static_cast<size_t>(h + j)] = static_cast<float>(std::sin(a));
        }
    }
    int bits = 0;
    while ((1 << bits) < kTu) bits++;
    for (int i = 0; i < kTu; i++) {
        int r = 0;
        for (int b = 0; b < bits; b++)
            if (i & (1 << b)) r |= 1 << (bits - 1 - b);
        rev_[i] = r;
    }
}

void Fft::run(cf* x) {
    float* re = re_.data();
    float* im = im_.data();
    float* io = reinterpret_cast<float*>(x);
    for (int i = 0; i < kTu; i++) {
        const int r = rev_[static_cast<size_t>(i)];
        re[r] = io[2 * i];
        im[r] = io[2 * i + 1];
    }
    for (int h = 1; h < kTu; h <<= 1) {
        const float* wr = wr_.data() + h;
        const float* wi = wi_.data() + h;
        for (int i = 0; i < kTu; i += 2 * h) {
            float* ar = re + i;
            float* ai = im + i;
            float* br = ar + h;
            float* bi = ai + h;
            int j = 0;
#if defined(__SSE2__)
            for (; j + 4 <= h; j += 4) {
                const __m128 vwr = _mm_loadu_ps(wr + j), vwi = _mm_loadu_ps(wi + j);
                const __m128 vbr = _mm_loadu_ps(br + j), vbi = _mm_loadu_ps(bi + j);
                const __m128 var = _mm_loadu_ps(ar + j), vai = _mm_loadu_ps(ai + j);
                const __m128 tr = _mm_sub_ps(_mm_mul_ps(vbr, vwr), _mm_mul_ps(vbi, vwi));
                const __m128 ti = _mm_add_ps(_mm_mul_ps(vbr, vwi), _mm_mul_ps(vbi, vwr));
                _mm_storeu_ps(br + j, _mm_sub_ps(var, tr));
                _mm_storeu_ps(bi + j, _mm_sub_ps(vai, ti));
                _mm_storeu_ps(ar + j, _mm_add_ps(var, tr));
                _mm_storeu_ps(ai + j, _mm_add_ps(vai, ti));
            }
#endif
            for (; j < h; j++) {
                const float tr = br[j] * wr[j] - bi[j] * wi[j];
                const float ti = br[j] * wi[j] + bi[j] * wr[j];
                br[j] = ar[j] - tr;
                bi[j] = ai[j] - ti;
                ar[j] += tr;
                ai[j] += ti;
            }
        }
    }
    for (int i = 0; i < kTu; i++) {
        io[2 * i] = re[i];
        io[2 * i + 1] = im[i];
    }
}

std::vector<float> designLowpass(int taps, double cutoff, double atten_db, double gain) {
    const double beta = atten_db > 50 ? 0.1102 * (atten_db - 8.7)
                        : atten_db > 21 ? 0.5842 * std::pow(atten_db - 21, 0.4) + 0.07886 * (atten_db - 21) : 0.0;
    std::vector<double> h(static_cast<size_t>(taps));
    const double mid = (taps - 1) / 2.0;
    double sum = 0;
    for (int i = 0; i < taps; i++) {
        const double t = i - mid;
        const double sinc = t == 0 ? 2 * cutoff : std::sin(kTwoPi * cutoff * t) / (M_PI * t);
        const double r = mid > 0 ? t / mid : 0;
        h[static_cast<size_t>(i)] = sinc * bessel0(beta * std::sqrt(std::max(0.0, 1 - r * r))) / bessel0(beta);
        sum += h[static_cast<size_t>(i)];
    }
    std::vector<float> out(static_cast<size_t>(taps));
    for (int i = 0; i < taps; i++) out[static_cast<size_t>(i)] = static_cast<float>(h[static_cast<size_t>(i)] * gain / sum);
    return out;
}

float dotProduct(const float* a, const float* b, int n) {
    int i = 0;
    float sum = 0;
#if defined(__SSE2__)
    __m128 acc = _mm_setzero_ps();
    for (; i + 4 <= n; i += 4) acc = _mm_add_ps(acc, _mm_mul_ps(_mm_loadu_ps(a + i), _mm_loadu_ps(b + i)));
    float v[4];
    _mm_storeu_ps(v, acc);
    sum = v[0] + v[1] + v[2] + v[3];
#endif
    for (; i < n; i++) sum += a[i] * b[i];
    return sum;
}

float fastAtan2(float y, float x) {
    // the angle in the first half quarter from a polynomial of the smaller
    // by the larger of |x| and |y|, then into its place
    const float ax = std::fabs(x), ay = std::fabs(y);
    const float hi = std::max(ax, ay), lo = std::min(ax, ay);
    if (hi == 0) return 0;
    const float a = lo / hi, s = a * a;
    float r = (((((-0.0117212f * s + 0.05265332f) * s - 0.11643287f) * s + 0.19354346f) * s - 0.33262347f) * s + 0.99997726f) * a;
    if (ay > ax) r = static_cast<float>(M_PI_2) - r;
    if (x < 0) r = static_cast<float>(M_PI) - r;
    return y < 0 ? -r : r;
}

cf firComplex(const float* x, const float* h2, int n2) {
    float re = 0, im = 0;
    int i = 0;
#if defined(__SSE2__)
    __m128 acc = _mm_setzero_ps();
    for (; i + 4 <= n2; i += 4) acc = _mm_add_ps(acc, _mm_mul_ps(_mm_loadu_ps(x + i), _mm_loadu_ps(h2 + i)));
    float v[4];
    _mm_storeu_ps(v, acc);
    re = v[0] + v[2];
    im = v[1] + v[3];
#endif
    for (; i < n2; i += 2) {
        re += x[i] * h2[i];
        im += x[i + 1] * h2[i + 1];
    }
    return cf(re, im);
}

std::vector<float> firTwice(const std::vector<float>& h) {
    std::vector<float> out(2 * h.size());
    for (size_t i = 0; i < h.size(); i++) out[2 * i] = out[2 * i + 1] = h[i];
    return out;
}

void firDecimate(std::vector<float>& in, const std::vector<float>& taps2, int decimate, std::vector<float>& out) {
    const size_t n2 = taps2.size(), step = static_cast<size_t>(2 * decimate);
    size_t pos = 0;
    out.reserve(out.size() + 2 * (in.size() / step + 1));
    for (; pos + n2 <= in.size(); pos += step) {
        const cf y = firComplex(in.data() + pos, taps2.data(), static_cast<int>(n2));
        out.push_back(y.real());
        out.push_back(y.imag());
    }
    in.erase(in.begin(), in.begin() + static_cast<std::ptrdiff_t>(pos));
}

double firDecimate(std::vector<float>& in, const std::vector<float>& taps2, int decimate, std::vector<cf>& out) {
    const size_t n2 = taps2.size(), step = static_cast<size_t>(2 * decimate);
    size_t pos = 0;
    double power = 0;
    for (; pos + n2 <= in.size(); pos += step) {
        const cf y = firComplex(in.data() + pos, taps2.data(), static_cast<int>(n2));
        out.push_back(y);
        power += std::norm(y);
    }
    in.erase(in.begin(), in.begin() + static_cast<std::ptrdiff_t>(pos));
    return power;
}

std::vector<float> polyphase(const std::vector<float>& h, int phases) {
    const int per_phase = static_cast<int>(h.size()) / phases;
    std::vector<float> out(static_cast<size_t>(phases * per_phase));
    for (int p = 0; p < phases; p++)
        for (int k = 0; k < per_phase; k++)
            out[static_cast<size_t>(p * per_phase + k)] = h[static_cast<size_t>(phases * (per_phase - 1 - k) + p)];
    return out;
}

void Mixer::setOffset(double hz, double rate) {
    const double w = -2 * M_PI * hz / rate;
    turns_ = hz != 0;
    step_re_ = std::cos(w);
    step_im_ = std::sin(w);
    restart();
}

void Mixer::cu8(const uint8_t* iq, size_t n, float* out) {
    const float* levels = cu8Levels();
    if (!turns_) {
        for (size_t i = 0; i < 2 * n; i++) out[i] = levels[iq[i]];
        return;
    }
    double re = re_, im = im_;
    for (size_t i = 0; i < n; i++) {
        const float a = levels[iq[2 * i]], b = levels[iq[2 * i + 1]];
        out[2 * i] = static_cast<float>(a * re - b * im);
        out[2 * i + 1] = static_cast<float>(a * im + b * re);
        const double t = re * step_re_ - im * step_im_;
        im = re * step_im_ + im * step_re_;
        re = t;
    }
    // the length of the phasor kept at 1
    const double norm = 1.0 / std::sqrt(re * re + im * im);
    re_ = re * norm;
    im_ = im * norm;
}

const float* cu8Levels() {
    static const struct Levels {
        float v[256];
        Levels() {
            for (int i = 0; i < 256; i++) v[i] = (static_cast<float>(i) - 127.5f) / 128.0f;
        }
    } levels;
    return levels.v;
}

std::vector<float> hannWindow(int n) {
    std::vector<float> w(static_cast<size_t>(n));
    for (int i = 0; i < n; i++) w[static_cast<size_t>(i)] = static_cast<float>(0.5 - 0.5 * std::cos(2 * M_PI * i / n));
    return w;
}

}  // namespace air
}  // namespace tvhair
