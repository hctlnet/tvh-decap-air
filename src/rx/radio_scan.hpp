// The stations in a window of the spectrum
//
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "am.hpp"
#include "fm.hpp"

#include <cstdint>
#include <memory>
#include <set>
#include <vector>

namespace tvhair {
namespace air {

/**
 * What there is to receive in the 2 MHz a radio delivers, for FM or for AM
 * broadcast: the stations at the frequencies of a raster (100 or 50 kHz
 * for FM; 9, 10 or 5 kHz for AM, or 1 kHz for whatever raster a band has). A spectrum of the samples shows where something
 * is; a receiver at each such frequency tells a station from what only has
 * power there. A spectrum is taken five times, a second apart, because a
 * radio that was just tuned takes that long to settle; no more than some
 * receivers run at a time, the strongest finds first.
 */
class RadioScan {
public:
    enum class Kind { Fm, Am };

    struct Station {
        uint32_t frequency_hz = 0;
        bool stereo = false;        // FM: with a pilot
        double snr_db = 0;          // FM: of the audio; AM: the carrier over the noise in 9 kHz
    };

    RadioScan(Kind kind, uint64_t centre_hz, uint32_t raster_hz);

    // unsigned 8-bit I/Q pairs at 2.048 Msps, in pieces of any even size
    void feedCu8(const uint8_t* iq, size_t bytes);

    // found so far, the lowest frequency first
    const std::vector<Station>& stations() const { return stations_; }
    // nothing more will be found
    bool done() const { return surveys_ >= kSurveys && queue_.empty() && tries_.empty(); }

    static constexpr int kSurveys = 5;
    static constexpr size_t kMaxTries = 8;

private:
    struct Find {
        uint32_t hz;
        double power;       // dB over what is around it
    };
    struct Try {
        uint32_t hz = 0;
        uint64_t fed = 0;   // bytes
        bool looked = false, was_there = false;
        bool done = false;  // it told
        std::unique_ptr<FmDemod> fm;
        std::unique_ptr<AmDemod> am;
    };

    void collect(const uint8_t* iq, size_t bytes);
    void survey();
    void start();
    bool decided(Try& t);

    Kind kind_;
    uint64_t centre_;
    uint32_t raster_;
    uint64_t period_at_ = 0;            // bytes into the second
    std::vector<uint8_t> spec_iq_;
    int surveys_ = 0;
    std::set<uint32_t> seen_;           // frequencies that were finds of a spectrum
    std::vector<Find> queue_;           // not tried yet, the weakest first
    std::vector<Try> tries_;
    std::vector<Station> stations_;
};

} // namespace air
} // namespace tvhair
