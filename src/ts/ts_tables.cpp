// The PSI/SI sections of the TS that goes out (ISO/IEC 13818-1, EN 300 468)

#include "ts_tables.hpp"
#include "../util/crc_utils.hpp"
#include <algorithm>

namespace tvhair {

/* A text of the SDT service descriptor (length byte + text). The labels are
 * UTF-8: with a non-ASCII character the text starts with 0x15, the DVB
 * character table selector for UTF-8 (EN 300 468 annex A) - without it
 * receivers read the bytes as ISO 6937 / ISO 8859-1 and show mojibake */
static void appendDvbString(std::vector<uint8_t>& section, const std::string& text)
{
    bool ascii = std::all_of(text.begin(), text.end(),
                             [](char c) { return static_cast<unsigned char>(c) < 0x80; });
    size_t n = std::min<size_t>(text.size(), ascii ? 255 : 254);
    while (!ascii && n > 0 && n < text.size() &&
           (static_cast<unsigned char>(text[n]) & 0xC0) == 0x80) {
        n--;   // do not cut a character
    }
    section.push_back(static_cast<uint8_t>(n + (ascii ? 0 : 1)));
    if (!ascii) section.push_back(0x15);
    for (size_t i = 0; i < n; i++) section.push_back(static_cast<uint8_t>(text[i]));
}

std::vector<uint8_t> buildPatSection(uint16_t tsid, uint8_t version, const std::vector<TsService>& services) {
    std::vector<uint8_t> section;
    section.reserve(64);  // PAT: ~12 bytes header + 4 bytes/service + 4 bytes CRC

    // table_id = 0x00 (PAT)
    section.push_back(0x00);

    // section_syntax_indicator(1) + '0'(1) + reserved(2) + section_length(12)
    size_t len_pos = section.size();
    section.push_back(0x00);
    section.push_back(0x00);

    // transport_stream_id
    section.push_back((tsid >> 8) & 0xFF);
    section.push_back(tsid & 0xFF);

    // reserved(2) + version_number(5) + current_next_indicator(1)
    section.push_back(0xC1 | ((version & 0x1F) << 1));

    // section_number
    section.push_back(0x00);

    // last_section_number
    section.push_back(0x00);

    // Program entries
    for (const auto& svc : services) {
        section.push_back((svc.sid >> 8) & 0xFF);
        section.push_back(svc.sid & 0xFF);
        section.push_back(0xE0 | ((svc.pmt_pid >> 8) & 0x1F));
        section.push_back(svc.pmt_pid & 0xFF);
    }

    // Calculate and set section_length (includes CRC)
    size_t section_length = section.size() - 3 + 4;
    section[len_pos] = 0xB0 | ((section_length >> 8) & 0x0F);
    section[len_pos + 1] = section_length & 0xFF;

    // CRC32
    uint32_t crc = dvb_crc32(section.data(), section.size());
    section.push_back((crc >> 24) & 0xFF);
    section.push_back((crc >> 16) & 0xFF);
    section.push_back((crc >> 8) & 0xFF);
    section.push_back(crc & 0xFF);

    return section;
}

std::vector<uint8_t> buildPmtSection(const TsService& service) {
    uint8_t version = service.pmt_version;
    std::vector<uint8_t> section;
    section.reserve(32);  // PMT: fixed ~21 bytes + 4 bytes CRC

    // table_id = 0x02 (PMT)
    section.push_back(0x02);

    size_t len_pos = section.size();
    section.push_back(0x00);
    section.push_back(0x00);

    // program_number (service_id)
    section.push_back((service.sid >> 8) & 0xFF);
    section.push_back(service.sid & 0xFF);

    // reserved(2) + version_number(5) + current_next_indicator(1)
    section.push_back(0xC1 | ((version & 0x1F) << 1));

    // section_number
    section.push_back(0x00);

    // last_section_number
    section.push_back(0x00);

    // reserved(3) + PCR_PID(13) - use audio PID for PCR
    section.push_back(0xE0 | ((service.audio_pid >> 8) & 0x1F));
    section.push_back(service.audio_pid & 0xFF);

    // reserved(4) + program_info_length(12) = 0
    section.push_back(0xF0);
    section.push_back(0x00);

    // Elementary stream entry
    uint8_t stream_type = service.dabplus ? STREAM_TYPE_AAC_ADTS : STREAM_TYPE_MPEG_AUDIO;
    section.push_back(stream_type);

    // reserved(3) + elementary_PID(13)
    section.push_back(0xE0 | ((service.audio_pid >> 8) & 0x1F));
    section.push_back(service.audio_pid & 0xFF);

    // The descriptors of the audio: the profile of AAC audio, when it is
    // known (AAC_descriptor, EN 300 468 annex H): profile_and_level, and with
    // an AAC_type the flags (AAC_type follows, no SAOC-DE) and that type
    std::vector<uint8_t> es_info;
    if (service.dabplus && service.aac_profile) {
        es_info.push_back(0x7C);
        es_info.push_back(service.aac_type ? 0x03 : 0x01);
        es_info.push_back(service.aac_profile);
        if (service.aac_type) {
            es_info.push_back(0x80);
            es_info.push_back(service.aac_type);
        }
    }
    // reserved(4) + ES_info_length(12)
    section.push_back(0xF0);
    section.push_back(static_cast<uint8_t>(es_info.size()));
    section.insert(section.end(), es_info.begin(), es_info.end());

    // its dynamic label as RDS: stream type 0x89 with an ancillary_data_descriptor
    // (EN 300 468: tag 0x6B, ancillary_data_identifier bit 6 = RDS via UECP coding)
    if (service.rds_pid) {
        section.push_back(0x89);
        section.push_back(0xE0 | ((service.rds_pid >> 8) & 0x1F));
        section.push_back(service.rds_pid & 0xFF);
        section.push_back(0xF0);
        section.push_back(0x03);
        section.push_back(0x6B);
        section.push_back(0x01);
        section.push_back(0x40);
    }

    // Section length
    size_t section_length = section.size() - 3 + 4;
    section[len_pos] = 0xB0 | ((section_length >> 8) & 0x0F);
    section[len_pos + 1] = section_length & 0xFF;

    // CRC32
    uint32_t crc = dvb_crc32(section.data(), section.size());
    section.push_back((crc >> 24) & 0xFF);
    section.push_back((crc >> 16) & 0xFF);
    section.push_back((crc >> 8) & 0xFF);
    section.push_back(crc & 0xFF);

    return section;
}

std::vector<std::vector<uint8_t>> buildSdtSections(uint16_t tsid, uint16_t onid, uint8_t version,
                                                   const std::vector<TsService>& services,
                                                   const std::string& default_provider) {
    // The entry of each service
    std::vector<std::vector<uint8_t>> entries;
    for (const auto& svc : services) {
        std::vector<uint8_t> e;
        e.push_back((svc.sid >> 8) & 0xFF);
        e.push_back(svc.sid & 0xFF);

        // reserved(6) + EIT_schedule_flag(1) + EIT_present_following_flag(1): no EIT
        e.push_back(0xFC);

        // running_status(3) + free_CA_mode(1) + descriptors_loop_length(12)
        size_t desc_len_pos = e.size();
        e.push_back(0x00);
        e.push_back(0x00);
        size_t desc_start = e.size();

        // Service descriptor (0x48)
        e.push_back(0x48);
        size_t desc_size_pos = e.size();
        e.push_back(0x00);

        // service_type = 0x02 (radio)
        e.push_back(0x02);

        // provider_name
        std::string provider = svc.provider.empty() ? default_provider : svc.provider;
        appendDvbString(e, provider);

        // service_name
        appendDvbString(e, svc.name);

        // Fill descriptor length
        e[desc_size_pos] = static_cast<uint8_t>(e.size() - desc_size_pos - 1);

        // Fill descriptors_loop_length with running_status=4 (running)
        size_t desc_len = e.size() - desc_start;
        e[desc_len_pos] = 0x80 | ((desc_len >> 8) & 0x0F);  // running=4, free_CA=0
        e[desc_len_pos + 1] = desc_len & 0xFF;
        entries.push_back(std::move(e));
    }

    // Into sections of 1024 bytes at most (11 bytes before the entries, the CRC after them)
    constexpr size_t MAX_ENTRIES_BYTES = 1024 - 11 - 4;
    std::vector<std::vector<uint8_t>> bodies(1);
    for (const auto& e : entries) {
        if (!bodies.back().empty() && bodies.back().size() + e.size() > MAX_ENTRIES_BYTES) {
            bodies.emplace_back();
        }
        bodies.back().insert(bodies.back().end(), e.begin(), e.end());
    }

    std::vector<std::vector<uint8_t>> sections;
    for (size_t n = 0; n < bodies.size(); n++) {
        std::vector<uint8_t> section;
        section.reserve(11 + bodies[n].size() + 4);

        // table_id = 0x42 (SDT actual)
        section.push_back(0x42);

        size_t section_length = 8 + bodies[n].size() + 4;
        section.push_back(0xF0 | ((section_length >> 8) & 0x0F));
        section.push_back(section_length & 0xFF);

        // transport_stream_id
        section.push_back((tsid >> 8) & 0xFF);
        section.push_back(tsid & 0xFF);

        // reserved(2) + version_number(5) + current_next_indicator(1)
        section.push_back(0xC1 | ((version & 0x1F) << 1));

        // section_number, last_section_number
        section.push_back(static_cast<uint8_t>(n));
        section.push_back(static_cast<uint8_t>(bodies.size() - 1));

        // original_network_id
        section.push_back((onid >> 8) & 0xFF);
        section.push_back(onid & 0xFF);

        // reserved_future_use
        section.push_back(0xFF);

        section.insert(section.end(), bodies[n].begin(), bodies[n].end());

        // CRC32
        uint32_t crc = dvb_crc32(section.data(), section.size());
        section.push_back((crc >> 24) & 0xFF);
        section.push_back((crc >> 16) & 0xFF);
        section.push_back((crc >> 8) & 0xFF);
        section.push_back(crc & 0xFF);

        sections.push_back(std::move(section));
    }
    return sections;
}

} // namespace tvhair
