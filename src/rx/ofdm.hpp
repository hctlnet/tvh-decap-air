// DAB from the air: the OFDM demodulator of transmission mode I. From the
// complex samples at 2.048 Msps to the soft bits of each transmission frame
// (EN 300 401 clause 14, taken back).
//
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "air_tables.hpp"
#include "coding.hpp"
#include "dsp.hpp"

#include <array>
#include <cstdint>
#include <functional>
#include <vector>

namespace tvhair {
namespace air {

class OfdmDemod {
public:
    // One transmission frame (96 ms): the soft bits of the FIC (kFicBits,
    // 4 FIC blocks) and of the MSC (kMscBits, 4 CIFs), each in the order of
    // the bits after the frequency interleaving was undone. The bits of the
    // symbols that are not needed are 0. lost: the frames since the one
    // put out before that could not be taken (no phase reference, the sync
    // lost and found again); -1 for the first one
    using FrameCallback = std::function<void(const int8_t* fic, const int8_t* msc, int lost)>;

    struct Stats {
        bool synced = false;
        double cfo_hz = 0;          // the frequency offset corrected
        double snr_db = 0;          // from the power of the null symbol
        double prs_quality = 0;     // peak / mean of the impulse response of the phase reference
        int timing_error = 0;       // samples, last frame
        double clock_ppm = 0;       // the clock of the receiver against the transmitter's
        uint64_t frames = 0;        // frames put out
        uint64_t sync_losses = 0;
        uint64_t syncs = 0;         // times the frames were found: the first time, and again after each loss
        uint64_t samples = 0;
    };

    OfdmDemod();
    void setFrameCallback(FrameCallback cb) { cb_ = std::move(cb); }
    // Samples were lost before the ones that come next (the host says so),
    // `samples` of them - 0 or less: how many is not known. Up to
    // kKeepFrames frames of them, with the frames followed: the frames go
    // on in their raster, and the next one put out says how many were lost
    // before it. Else the frames are found anew (the next one put out is a
    // first one). The frequency and the drift of the clock stay
    void lost(int64_t samples);
    static constexpr int kKeepFrames = 3;

    // The symbols of the frame whose bits are needed (0 is the phase
    // reference, 1..3 the FIC, 4..75 the MSC: 18 for each CIF); the others
    // are not demodulated. The phase reference and the FIC always are; at
    // first nothing else is.
    using Symbols = std::array<bool, kSymbols>;
    void setNeeded(const Symbols& needed);

    void feed(const cf* x, size_t n);
    // unsigned 8-bit I/Q pairs (RTL-SDR)
    void feedCu8(const uint8_t* iq, size_t bytes);

    const Stats& stats() const { return stats_; }

private:
    void process();
    long findNull(size_t from, size_t span) const;
    // false: no phase reference found in the frame
    bool demodFrame(size_t start, int& timing_error);

    FrameCallback cb_;
    Fft fft_, ifft_;
    void room(size_t n);
    std::vector<cf> buf_;           // samples not yet used: the first fill_ of it
    size_t fill_ = 0;
    uint64_t dropped_ = 0;          // samples dropped from the start of buf_ so far
    int64_t last_out_ = -1;         // where the frame put out last was (in all the samples), -1 none
    size_t start_ = 0;              // index in buf_ of the next frame's null symbol
    bool synced_ = false;
    bool settled_ = false;          // timing and integer frequency found
    int bad_frames_ = 0;
    double cfo_int_ = 0;            // whole kHz
    double cfo_frac_ = 0;
    double good_frac_ = 0;          // the fraction of the last frame with a phase reference
    // the frames come this many samples later each than kFrame says: the
    // clock of the receiver is off (followed by the timing)
    double drift_ = 0;
    Symbols needed_{};              // the bits of the symbol are needed
    Symbols fft_needed_{};          // the symbol itself is: for its bits or those of the next
    std::vector<cf> shift_;         // takes the frequency offset from a symbol
    std::vector<cf> sym_, prev_, rot_;
    std::vector<int> bin_;          // the FFT bin of each carrier in the order of the interleaver
    std::vector<float> dre_, dim_;
    std::vector<int8_t> soft_;      // FIC and MSC soft bits of one frame
    Stats stats_;
};

}  // namespace air
}  // namespace tvhair
