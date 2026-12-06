#pragma once
/**
 * @file ts_tables.hpp
 * @brief The PSI/SI sections of the TS that goes out
 *
 * Each function gives whole sections with their CRC, to be cut into TS
 * packets by the muxer. They keep no state: what a section says is all in
 * the arguments.
 *
 * References:
 *   ISO/IEC 13818-1 - MPEG-2 Systems (PAT, PMT)
 *   ETSI EN 300 468 - DVB SI (SDT)
 */

#include <cstdint>
#include <cstddef>
#include <string>
#include <vector>

namespace tvhair {

/// @name TS Constants (ISO/IEC 13818-1)
/// @{
inline constexpr size_t TS_MUXER_PACKET_SIZE = 188;  ///< TS packet size in bytes
inline constexpr uint16_t PID_PAT = 0x0000;          ///< PAT always on PID 0
inline constexpr uint16_t PID_SDT = 0x0011;          ///< SDT/BAT PID
/// @}

/// @name Stream Types (ISO/IEC 13818-1 Table 2-36)
/// @{
inline constexpr uint8_t STREAM_TYPE_AAC_ADTS = 0x0F;   ///< AAC in ADTS (ISO/IEC 13818-7)
inline constexpr uint8_t STREAM_TYPE_MPEG_AUDIO = 0x04; ///< MPEG audio (ISO/IEC 13818-3), Layer II
/// @}

/// profile_and_level of AAC-LC of up to two channels and 48 kHz (what the
/// encoder puts out), for the AAC_descriptor: AAC profile, level 2
inline constexpr uint8_t AAC_PROFILE_LC_L2 = 0x29;

/**
 * @brief Service configuration for TS muxing
 *
 * Defines a single program/service within the transport stream.
 * Each service has its own PMT, audio PID, and metadata.
 */
struct TsService {
    uint16_t sid;           ///< Service ID (program_number in PAT/PMT)
    uint16_t pmt_pid;       ///< PID for this service's PMT
    uint16_t audio_pid;     ///< PID for audio elementary stream
    uint16_t rds_pid{0};    ///< PID for its dynamic label as RDS RadioText (UECP), 0 = none
    std::string name;       ///< Service name (SDT service_name descriptor)
    std::string provider;   ///< Provider name (SDT service_provider descriptor)
    bool dabplus;           ///< true: AAC-LC in ADTS, false: MPEG audio (Layer II)
    int sample_rate{48000}; ///< Audio sample rate in Hz
    int bitrate{0};         ///< Audio bitrate in kbps
    uint8_t aac_profile{0}; ///< profile_and_level of its AAC audio, for a DVB AAC_descriptor; 0 = not known
    uint8_t aac_type{0};    ///< AAC_type of that descriptor; 0 = not said
    uint8_t pmt_version{0}; ///< Version of its PMT
};

/// The PAT: every service with the PID of its PMT
std::vector<uint8_t> buildPatSection(uint16_t tsid, uint8_t version, const std::vector<TsService>& services);

/// The PMT of a service, in its pmt_version: its audio (which carries the
/// PCR; for AAC with its profile, when it is known) and, with an rds_pid,
/// its RadioText
std::vector<uint8_t> buildPmtSection(const TsService& service);

/// The SDT (actual), in as many sections of at most 1024 bytes as the
/// services need. A service without a provider gets default_provider.
std::vector<std::vector<uint8_t>> buildSdtSections(uint16_t tsid, uint16_t onid, uint8_t version,
                                                   const std::vector<TsService>& services,
                                                   const std::string& default_provider);

} // namespace tvhair
