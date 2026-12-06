// ETI frames in the packets of a PID (TS NI)
//
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>

namespace tvhair {

/**
 * A DAB ensemble as ETI(NI) frames in a transport stream, the way feeds
 * carry it ("TS NI"): each frame of 6144 bytes starts a payload unit in the
 * packets of one PID - a pointer field of 0, then the frame without its
 * four sync bytes (which frame of two it is, its frame count tells) - and
 * fills 34 packets, the last of them stuffed. What reads TS NI takes it
 * from there: libdvbdab does.
 */
class TsNiWriter {
public:
    using Output = std::function<void(const uint8_t* ts, size_t len)>;

    static constexpr size_t kFrameSize = 6144;
    static constexpr size_t kPackets = 34;

    explicit TsNiWriter(uint16_t pid) : pid_(pid) {}
    void setOutput(Output out) { out_ = std::move(out); }

    // one frame: its packets go out in one piece
    void frame(const uint8_t* eti, size_t len);

private:
    uint16_t pid_;
    uint8_t cc_ = 0;
    Output out_;
};

} // namespace tvhair
