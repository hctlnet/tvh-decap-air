// The spectrum of I/Q samples
//
// SPDX-License-Identifier: GPL-3.0-or-later
#include "spectrum.hpp"

#include "air_tables.hpp"
#include "dsp.hpp"

#include <cmath>
#include <vector>

namespace tvhair {
namespace air {

int iqSpectrum(const uint8_t* iq, size_t bytes, float* db) {
    constexpr int n = kSpectrumBins;
    if (!iq || !db || bytes < 2 * static_cast<size_t>(n)) return -1;
    // (one of its own: the probes of several radios take spectra at the same time)
    Fft fft(false);
    std::vector<cf> x(n);
    std::vector<double> sum(n, 0.0);
    const std::vector<float> window = hannWindow(n);
    const float* levels = cu8Levels();
    double wsum = 0;
    for (int i = 0; i < n; i++) wsum += window[static_cast<size_t>(i)] * window[static_cast<size_t>(i)];
    int spectra = 0;
    for (size_t at = 0; at + 2 * static_cast<size_t>(n) <= bytes; at += 2 * static_cast<size_t>(n), spectra++) {
        for (int i = 0; i < n; i++) {
            const float w = window[static_cast<size_t>(i)];
            x[static_cast<size_t>(i)] = cf(levels[iq[at + 2 * static_cast<size_t>(i)]] * w, levels[iq[at + 2 * static_cast<size_t>(i) + 1]] * w);
        }
        fft.run(x.data());
        for (int i = 0; i < n; i++) sum[static_cast<size_t>(i)] += std::norm(x[static_cast<size_t>(i)]);
    }
    // a tone of full scale comes to 0 dB; the lowest frequency first
    for (int i = 0; i < n; i++) {
        const double p = sum[static_cast<size_t>((i + n / 2) % n)] / (spectra * wsum * n);
        db[i] = static_cast<float>(10 * std::log10(p + 1e-15));
    }
    return spectra;
}

} // namespace air
} // namespace tvhair
