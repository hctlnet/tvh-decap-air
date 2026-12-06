// The spectrum of I/Q samples
//
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstddef>
#include <cstdint>

namespace tvhair {
namespace air {

constexpr int kSpectrumBins = 2048;

// Unsigned 8-bit I/Q pairs at 2.048 Msps into kSpectrumBins values: the
// power in each kHz from 1024 kHz below the middle of the samples to 1023
// kHz above it, in dB (of full scale in that kHz), averaged over all the
// samples given (at least 2048). Returns the number of spectra averaged,
// -1 for too few samples.
int iqSpectrum(const uint8_t* iq, size_t bytes, float* db);

} // namespace air
} // namespace tvhair
