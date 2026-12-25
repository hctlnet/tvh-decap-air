#include "ts_muxer.hpp"
#include "rds_uecp.hpp"
#include <algorithm>

namespace tvhair {

TsMuxer::TsMuxer() = default;

void TsMuxer::setStream(uint16_t tsid, const std::string& provider) {
    tsid_ = tsid;
    onid_ = tsid;   // (a station has neither: the stage says both are made up)
    provider_name_ = provider;
}

void TsMuxer::addService(const TsService& service) {
    services_.push_back(service);
    sid_to_index_[service.sid] = services_.size() - 1;
    cc_[service.pmt_pid] = 0;
    cc_[service.audio_pid] = 0;

    // The PAT and SDT that went out earlier do not list this service: a new
    // version makes receivers read them again
    if (last_psi_pts_ >= 0) {
        pat_version_ = (pat_version_ + 1) & 0x1F;
        sdt_version_ = (sdt_version_ + 1) & 0x1F;
    }
}

void TsMuxer::updateServiceLabel(uint16_t sid, const std::string& name) {
    auto it = sid_to_index_.find(sid);
    if (it != sid_to_index_.end() && services_[it->second].name != name) {
        services_[it->second].name = name;
        sdt_version_ = (sdt_version_ + 1) & 0x1F;
        last_sdt_pts_ = -1;     // due: with the next PAT
    }
}

// the part of a label that is on: its RadioText and the RT+ tags that are in it
void TsMuxer::showRadioTextPart(RadioText& rt, size_t part) {
    rt.part = part;
    rt.text = rt.parts[part].text;
    rt.fresh = true;
    rt.frame = uecpRadioTextFrame(rt.text, true);
    rt.plus_frame = uecpRtPlusFrame(rtPlusTags(rt.parts[part], rt.tags), rt.item_toggle, rt.item_running);
    rt.sent_pts = -1;
}

void TsMuxer::setRadioText(uint16_t sid, const std::string& text) {
    std::vector<RdsText> parts = rdsRadioTextParts(text);
    auto& rt = radio_text_[sid];
    bool same = parts.size() == rt.parts.size() && !rt.frame.empty();
    for (size_t i = 0; same && i < parts.size(); i++) same = parts[i].text == rt.parts[i].text;
    std::vector<uint8_t> label = uecpLabelFrame(text);
    if (same) {
        if (label != rt.label_frame) {   // (the same in the RDS character set, not as it is)
            rt.label_frame = std::move(label);
            rt.sent_pts = -1;
        }
        return;
    }
    rt.parts = std::move(parts);
    rt.label_frame = std::move(label);
    rt.tags.clear();  // the tags were about the old text
    rt.part_pts = -1;
    if (rt.parts.empty()) {
        // no text: an empty RadioText
        rt.part = 0;
        rt.text.clear();
        rt.fresh = true;
        rt.frame = uecpRadioTextFrame(rt.text, true);
        rt.plus_frame.clear();
        rt.sent_pts = -1;
        return;
    }
    showRadioTextPart(rt, 0);
}

void TsMuxer::setRadioTextPlus(uint16_t sid, const std::string& text, const std::vector<std::array<uint8_t, 3>>& tags,
                               bool item_toggle, bool item_running) {
    auto it = radio_text_.find(sid);
    if (it == radio_text_.end()) return;
    RadioText& rt = it->second;
    std::vector<RdsText> parts = rdsRadioTextParts(text);
    bool same = parts.size() == rt.parts.size() && !parts.empty();
    for (size_t i = 0; same && i < parts.size(); i++) same = parts[i].text == rt.parts[i].text;
    if (!same) return;  // not the text that is on
    rt.tags = tags;
    rt.item_toggle = item_toggle;
    rt.item_running = item_running;
    std::vector<RtPlusTag> own = rtPlusTags(rt.parts[rt.part], tags);
    // The tags were withdrawn while the text stays. Receivers would show the
    // ones they have until the next text; an empty tag tells them to stop
    if (own.empty() && !rt.plus_frame.empty()) own.push_back({});
    std::vector<uint8_t> frame = uecpRtPlusFrame(own, item_toggle, item_running);
    if (frame == rt.plus_frame) return;
    rt.plus_frame = std::move(frame);
    rt.sent_pts = -1;
}

void TsMuxer::setProgrammeType(uint16_t sid, int pty, const std::string& ptyn) {
    std::vector<uint8_t> frames = uecpProgrammeTypeFrames(pty, ptyn);
    auto& rt = radio_text_[sid];
    if (frames == rt.type_frames) return;
    rt.type_frames = std::move(frames);
    rt.sent_pts = -1;
}

void TsMuxer::outputRadioTexts(int64_t pts) {
    for (auto& [sid, rt] : radio_text_) {
        // a long label: its next part when this one was on long enough
        if (rt.parts.size() > 1 && rt.part_pts >= 0 && pts - rt.part_pts >= RADIO_TEXT_PART_PTS) {
            showRadioTextPart(rt, (rt.part + 1) % rt.parts.size());
            rt.part_pts = -1;
        }
        if (rt.sent_pts >= 0 && pts - rt.sent_pts < RADIO_TEXT_REPEAT_PTS) continue;
        auto it = sid_to_index_.find(sid);
        if (it == sid_to_index_.end() || !services_[it->second].rds_pid) continue;
        if (rt.part_pts < 0) rt.part_pts = pts;
        // stamped with the time of its own audio (the services of an ensemble
        // need not be on one time line); when to send goes by the tick
        auto own = last_audio_pts_.find(sid);
        std::vector<uint8_t> frames = rt.frame;
        frames.insert(frames.end(), rt.plus_frame.begin(), rt.plus_frame.end());
        frames.insert(frames.end(), rt.label_frame.begin(), rt.label_frame.end());
        frames.insert(frames.end(), rt.type_frames.begin(), rt.type_frames.end());
        if (frames.empty()) continue;
        outputPes(services_[it->second].rds_pid, frames.data(), frames.size(),
                  own != last_audio_pts_.end() ? own->second : pts, false, 0, 0xBD);
        rt.sent_pts = pts;
        if (rt.fresh) {
            // from now on it is a repetition of the same text
            rt.fresh = false;
            rt.frame = uecpRadioTextFrame(rt.text, false);
        }
    }
}

void TsMuxer::writePacket(const uint8_t* packet) {
    if (output_) {
        output_(packet, TS_MUXER_PACKET_SIZE);
    }
}

void TsMuxer::outputSection(uint16_t pid, const std::vector<uint8_t>& section) {
    if (section.empty()) return;

    size_t offset = 0;
    bool first = true;

    while (offset < section.size()) {
        uint8_t packet[TS_MUXER_PACKET_SIZE];
        std::fill(packet, packet + TS_MUXER_PACKET_SIZE, 0xFF);

        // TS header
        packet[0] = 0x47;  // Sync byte
        packet[1] = (first ? 0x40 : 0x00) | ((pid >> 8) & 0x1F);
        packet[2] = pid & 0xFF;

        uint8_t& cc = cc_[pid];

        packet[3] = 0x10 | (cc & 0x0F);  // Payload only, no adaptation
        size_t payload_start = 4;
        if (first) {
            packet[4] = 0x00;  // Pointer field
            payload_start = 5;
        }
        cc = (cc + 1) & 0x0F;

        if (first) first = false;

        size_t payload_len = TS_MUXER_PACKET_SIZE - payload_start;
        size_t to_copy = std::min(payload_len, section.size() - offset);
        std::copy(section.data() + offset, section.data() + offset + to_copy, packet + payload_start);
        offset += to_copy;

        writePacket(packet);
    }
}

void TsMuxer::outputPat() {
    outputSection(PID_PAT, buildPatSection(tsid_, pat_version_, services_));
}

void TsMuxer::outputPmt(const TsService& service) {
    outputSection(service.pmt_pid, buildPmtSection(service));
}

// The services that have a name; none, no SDT: a name that is not known
// yet is not sent as some other one
void TsMuxer::outputSdt() {
    std::vector<TsService> named;
    for (const auto& s : services_)
        if (!s.name.empty()) named.push_back(s);
    if (named.empty()) return;
    for (const auto& section : buildSdtSections(tsid_, onid_, sdt_version_, named, provider_name_)) {
        outputSection(PID_SDT, section);
    }
}

void TsMuxer::outputPes(uint16_t pid, const uint8_t* data, size_t len, int64_t pts, bool insert_pcr, int64_t pcr,
                        uint8_t stream_id) {
    // PES packet length (6 bytes header + 5 PTS + data)
    // 0 = unbounded for large packets
    size_t pes_len = 3 + 5 + len;  // flags(2) + header_len(1) + PTS(5) + data
    if (pes_len > 0xFFFF) pes_len = 0;

    // PTS (33 bits in 5 bytes with markers)
    // Format: '0010' + PTS[32:30] + '1' + PTS[29:15] + '1' + PTS[14:0] + '1'
    int64_t pts33 = pts & 0x1FFFFFFFFLL;

    const uint8_t header[] = {
        0x00, 0x00, 0x01,                       // PES start code prefix
        stream_id,                              // 0xC0 = audio stream 0, 0xBD = private stream 1
        static_cast<uint8_t>(pes_len >> 8), static_cast<uint8_t>(pes_len),
        0x80,   // '10' + scrambling(2) + priority(1) + alignment(1) + copyright(1) + original(1)
        0x80,   // PTS_DTS_flags(2)=10 + other flags
        0x05,   // PES_header_data_length = 5 (PTS only)
        static_cast<uint8_t>(0x21 | ((pts33 >> 29) & 0x0E)),
        static_cast<uint8_t>(pts33 >> 22),
        static_cast<uint8_t>(0x01 | ((pts33 >> 14) & 0xFE)),
        static_cast<uint8_t>(pts33 >> 7),
        static_cast<uint8_t>(0x01 | ((pts33 << 1) & 0xFE)),
    };

    // Build PES packet: header and audio data, in a buffer of its final size
    std::vector<uint8_t> pes(sizeof(header) + len);
    std::copy(header, header + sizeof(header), pes.begin());
    std::copy(data, data + len, pes.begin() + sizeof(header));

    // Packetize into TS packets
    size_t offset = 0;
    bool first = true;

    while (offset < pes.size()) {
        uint8_t packet[TS_MUXER_PACKET_SIZE];
        std::fill(packet, packet + TS_MUXER_PACKET_SIZE, 0xFF);

        packet[0] = 0x47;
        packet[1] = (first ? 0x40 : 0x00) | ((pid >> 8) & 0x1F);
        packet[2] = pid & 0xFF;

        uint8_t& cc = cc_[pid];
        size_t remaining = pes.size() - offset;

        if (first && insert_pcr) {
            // First packet with adaptation field containing PCR
            // Adaptation field: length(1) + flags(1) + PCR(6) = 8 bytes;
            // a PES shorter than the rest of the packet is stuffed in it
            // (0xFF after the PCR), not after the PES (ISO/IEC 13818-1
            // 2.4.3.5): the payload is the PES, at the end of the packet
            const size_t room = TS_MUXER_PACKET_SIZE - 12;
            const size_t stuff = remaining < room ? room - remaining : 0;
            packet[3] = 0x30 | (cc & 0x0F);  // adaptation + payload
            packet[4] = static_cast<uint8_t>(7 + stuff);  // adaptation_field_length
            packet[5] = 0x10;  // PCR_flag = 1

            // PCR (in 27 MHz units): base (33 bits, 90 kHz) + 6 reserved +
            // extension (9 bits, 0-299); pcr = base * 300 + extension
            int64_t pcr_base = (pcr / 300) & 0x1FFFFFFFFLL;
            uint16_t pcr_ext = static_cast<uint16_t>(pcr % 300);

            packet[6] = (pcr_base >> 25) & 0xFF;
            packet[7] = (pcr_base >> 17) & 0xFF;
            packet[8] = (pcr_base >> 9) & 0xFF;
            packet[9] = (pcr_base >> 1) & 0xFF;
            packet[10] = ((pcr_base & 1) << 7) | 0x7E | ((pcr_ext >> 8) & 0x01);
            packet[11] = pcr_ext & 0xFF;

            size_t payload_start = 12 + stuff;   // (the stuffing is 0xFF already)
            size_t payload_len = TS_MUXER_PACKET_SIZE - payload_start;
            size_t to_copy = std::min(remaining, payload_len);
            std::copy(pes.data() + offset, pes.data() + offset + to_copy, packet + payload_start);
            offset += to_copy;
        } else if (remaining < TS_MUXER_PACKET_SIZE - 4) {
            // Need stuffing - use adaptation field
            size_t stuff_needed = (TS_MUXER_PACKET_SIZE - 4) - remaining;

            if (stuff_needed == 1) {
                // Just adaptation_field_length = 0
                packet[3] = 0x30 | (cc & 0x0F);
                packet[4] = 0x00;
                std::copy(pes.data() + offset, pes.data() + offset + remaining, packet + 5);
            } else {
                packet[3] = 0x30 | (cc & 0x0F);
                packet[4] = static_cast<uint8_t>(stuff_needed - 1);
                packet[5] = 0x00;  // flags
                if (stuff_needed > 2) {
                    std::fill(packet + 6, packet + 6 + stuff_needed - 2, 0xFF);
                }
                std::copy(pes.data() + offset, pes.data() + offset + remaining, packet + 4 + stuff_needed);
            }
            offset = pes.size();
        } else {
            // Full payload, no adaptation
            packet[3] = 0x10 | (cc & 0x0F);
            std::copy(pes.data() + offset, pes.data() + offset + TS_MUXER_PACKET_SIZE - 4, packet + 4);
            offset += TS_MUXER_PACKET_SIZE - 4;
        }

        cc = (cc + 1) & 0x0F;
        first = false;
        writePacket(packet);
    }
}

void TsMuxer::flushAudioBuffer(uint16_t sid) {
    auto it = sid_to_index_.find(sid);
    if (it == sid_to_index_.end()) return;

    const auto& svc = services_[it->second];
    uint16_t audio_pid = svc.audio_pid;
    auto& buf = audio_buffers_[sid];

    if (buf.data.empty()) return;

    // The PCR of a service is on its own time line (its PCR PID is its audio
    // PID), ahead of the PTS by a fixed time: what a decoder that goes by
    // the PCR has as buffer. Every PES has one.
    int64_t pcr = (buf.first_pts > PCR_LEAD_PTS ? buf.first_pts - PCR_LEAD_PTS : 0) * 300;

    outputPes(audio_pid, buf.data.data(), buf.data.size(), buf.first_pts, true, pcr);
    last_audio_pts_[sid] = buf.last_pts;

    buf.data.clear();
}

void TsMuxer::feedAudioFrame(uint16_t sid, const uint8_t* data, size_t len, int64_t pts) {
    auto it = sid_to_index_.find(sid);
    if (it == sid_to_index_.end() || len == 0) return;

    tick(pts);

    // Buffer audio frames for PES aggregation (reduces overhead like FFmpeg)
    auto& buf = audio_buffers_[sid];

    // The time from one frame to the next: the smallest seen (lost frames
    // only make it longer)
    int64_t& step = frame_step_[sid];
    if (buf.last_pts >= 0 && pts > buf.last_pts && (step == 0 || pts - buf.last_pts < step)) {
        step = pts - buf.last_pts;
    }

    // A PES has the PTS of its first frame only, a receiver counts on from
    // it: frames that do not follow each other (lost ones between them, a
    // time line that starts anew) do not go into one PES
    if (!buf.data.empty() && (pts <= buf.last_pts || (step > 0 && pts - buf.last_pts > step + step / 8))) {
        flushAudioBuffer(sid);
    }

    // Store first PTS for this buffer
    if (buf.data.empty()) {
        buf.first_pts = pts;
    }

    // Append frame to buffer
    buf.data.insert(buf.data.end(), data, data + len);
    buf.last_pts = pts;

    // A PES goes out when it is long enough in bytes or in time: by bytes
    // alone a service of 16 kbit/s got one a second, and with it its PCR
    // and the first sound after tuning to it
    if (buf.data.size() >= PES_TARGET_SIZE || pts + step - buf.first_pts >= PES_TARGET_PTS) {
        flushAudioBuffer(sid);
    }
}

void TsMuxer::tick(int64_t pts) {
    outputRadioTexts(pts);

    // PAT and PMT every PSI_INTERVAL_PTS (230 ms), the SDT with them every
    // SDT_INTERVAL_PTS (667 ms): well within what DVB asks (500 ms and 2 s)
    // Track maximum PTS seen to handle multi-service streams where each service has different PTS
    if (pts > last_psi_pts_) {
        bool output_psi = (last_psi_pts_ < 0) || (pts - last_psi_pts_ >= PSI_INTERVAL_PTS);
        if (output_psi) {
            last_psi_pts_ = pts;
            outputPat();
            for (const auto& s : services_) {
                outputPmt(s);
            }

            if (last_sdt_pts_ < 0 || pts - last_sdt_pts_ >= SDT_INTERVAL_PTS) {
                last_sdt_pts_ = pts;
                outputSdt();
            }
        }
    }
}

} // namespace tvhair
