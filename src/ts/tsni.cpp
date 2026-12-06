// ETI frames in the packets of a PID (TS NI)
//
// SPDX-License-Identifier: GPL-3.0-or-later
#include "tsni.hpp"

#include <cstring>

namespace tvhair {

void TsNiWriter::frame(const uint8_t* eti, size_t len) {
    if (!eti || len != kFrameSize || !out_) return;
    uint8_t ts[kPackets * 188];
    const uint8_t* at = eti + 4;        // after the sync
    size_t left = kFrameSize - 4;
    for (size_t k = 0; k < kPackets; k++) {
        uint8_t* p = ts + k * 188;
        size_t room = 184;
        p[0] = 0x47;
        p[1] = static_cast<uint8_t>((k == 0 ? 0x40 : 0) | (pid_ >> 8 & 0x1f));
        p[2] = static_cast<uint8_t>(pid_ & 0xff);
        p[3] = static_cast<uint8_t>(0x10 | (cc_++ & 0x0f));
        size_t pos = 4;
        if (k == 0) {
            p[pos++] = 0x00;            // the frame starts right here
            room--;
        }
        if (left < room) {
            // the last packet: an adaptation field of stuffing before the rest
            const size_t fill = room - left;        // at least 1: its length byte
            p[3] |= 0x20;
            p[pos++] = static_cast<uint8_t>(fill - 1);
            if (fill > 1) {
                p[pos++] = 0x00;
                std::memset(p + pos, 0xff, fill - 2);
                pos += fill - 2;
            }
            room = left;
        }
        std::memcpy(p + pos, at, room);
        at += room;
        left -= room;
    }
    out_(ts, sizeof(ts));
}

} // namespace tvhair
