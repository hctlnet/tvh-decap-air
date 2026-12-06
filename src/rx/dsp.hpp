// The building blocks of the receivers: the FFT, low passes and the ways
// they are used to take fewer or more samples, the angle of a sample, the
// levels of unsigned 8-bit samples and their turn to the middle of a
// station, the Hann window
//
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "air_tables.hpp"

#include <cstdint>
#include <vector>

namespace tvhair {
namespace air {

// Complex FFT of kTu points, radix 2, in place. It works in buffers of its
// own, the real and the imaginary parts apart, on which four butterflies
// are done at once where the processor has SSE2: run() changes the object,
// and an object is for one thread.
class Fft {
public:
    explicit Fft(bool inverse = false);
    void run(cf* x);

private:
    std::vector<float> wr_, wi_;    // the twiddles of the stage of half length h at h .. 2h - 1
    std::vector<int> rev_;
    std::vector<float> re_, im_;
};

// A low pass of `taps` coefficients (Kaiser window for `atten_db` in the
// stop band), the cutoff as a part of the sample rate, the sum of the
// coefficients `gain`
std::vector<float> designLowpass(int taps, double cutoff, double atten_db, double gain = 1.0);

// sum of a[i] * b[i]
float dotProduct(const float* a, const float* b, int n);

// the angle of (x, y), to 0.00002 rad
float fastAtan2(float y, float x);

// A low pass over complex samples (real and imaginary in turn) from x on:
// h2 is the low pass with each coefficient twice (firTwice), n2 twice their
// number, a multiple of 4
cf firComplex(const float* x, const float* h2, int n2);
std::vector<float> firTwice(const std::vector<float>& h);

// Of `decimate` complex samples one, through the low pass taps2 (firTwice):
// what `in` has of whole steps is taken from it (the samples that wait for
// more stay), the new samples are put behind those of `out` - real and
// imaginary in turn, or as complex numbers, then with the sum of their
// powers returned
void firDecimate(std::vector<float>& in, const std::vector<float>& taps2, int decimate, std::vector<float>& out);
double firDecimate(std::vector<float>& in, const std::vector<float>& taps2, int decimate, std::vector<cf>& out);

// A low pass h that makes `phases` samples of one (it is designed at
// `phases` times the rate): its coefficients by the phase they are used
// in, each phase in the order of the samples - phase p from p * (taps of a
// phase) on
std::vector<float> polyphase(const std::vector<float>& h, int phases);

// The samples of a stick turned so that a station `hz` from the middle of
// the window comes to the middle: each sample times a phasor that goes
// round -hz times a second (kept at the length 1). At 0 Hz the samples as
// they are.
class Mixer {
public:
    // where the station is, at this sample rate; the phase starts anew
    void setOffset(double hz, double rate);
    // the phase starts anew: the samples that come are not the ones after
    // those that came
    void restart() {
        re_ = 1;
        im_ = 0;
    }
    // n samples (unsigned 8-bit I/Q pairs) to 2 n floats at out
    void cu8(const uint8_t* iq, size_t n, float* out);

private:
    bool turns_ = false;
    double re_ = 1, im_ = 0, step_re_ = 1, step_im_ = 0;
};

// The value of each unsigned 8-bit sample of a stick (127.5 is 0, full
// scale 1): 256 of them
const float* cu8Levels();

// The Hann window of n points (0 at the first)
std::vector<float> hannWindow(int n);

}  // namespace air
}  // namespace tvhair
