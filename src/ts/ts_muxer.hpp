#pragma once
/**
 * @file ts_muxer.hpp
 * @brief FFmpeg-free MPEG-TS muxer for the radio services of FM and AM
 *
 * Implements MPEG-TS multiplexing with the PSI/SI tables a radio service needs:
 * - PAT (Program Association Table) - program to PMT PID mapping
 * - PMT (Program Map Table) - elementary stream configuration per service
 * - SDT (Service Description Table) - service names and metadata
 * - PES audio packets with PCR for stream synchronization
 * - the RDS data of a service (UECP in PES of private stream 1)
 *
 * References:
 *   ISO/IEC 13818-1 - MPEG-2 Systems (TS packet structure, PES)
 *   ETSI EN 300 468 - DVB SI (SDT)
 */

#include <array>
#include <cstdint>
#include <cstddef>
#include <string>
#include <vector>
#include <map>
#include <functional>
#include "ts_tables.hpp"
#include "rds_uecp.hpp"

namespace tvhair {

/**
 * @brief Callback for TS packet output
 * @param data Pointer to 188-byte aligned TS packet(s)
 * @param len  Total length in bytes (multiple of 188)
 */
using TsCallback = std::function<void(const uint8_t* data, size_t len)>;

/**
 * @brief FFmpeg-free MPEG-TS muxer for the radio services of FM and AM
 *
 * Generates MPEG-TS output with PAT, PMT and SDT, the audio of the services
 * and their RDS data.
 *
 * @par Usage
 * @code
 *   TsMuxer muxer;
 *   muxer.setOutput([](const uint8_t* data, size_t len) {
 *       write(fd, data, len);
 *   });
 *   muxer.setStream(9840, "FM");
 *   muxer.addService({.sid=1, .pmt_pid=0x100, .audio_pid=0x101, ...});
 *   muxer.feedAudioFrame(1, adts_data, len, pts);
 * @endcode
 *
 * @par Thread Safety
 * Not thread-safe. All methods must be called from the same thread.
 */
class TsMuxer {
public:
    TsMuxer();

    /// @name Configuration
    /// @{

    /// Set output callback for TS packets
    void setOutput(TsCallback callback) { output_ = std::move(callback); }

    /**
     * @brief What the stream is: before the first service is added
     * @param tsid Transport stream ID (PAT, SDT), and the original network ID too
     * @param provider The provider of its services in the SDT ("FM", "AM")
     */
    void setStream(uint16_t tsid, const std::string& provider);

    /**
     * @brief Add a service to the multiplex
     * @param service Service configuration
     *
     * A service without a name ("") is in the PAT and has its PMT, but is
     * not in the SDT until it is named (updateServiceLabel); with no service
     * named no SDT goes out at all.
     */
    void addService(const TsService& service);

    /// @}

    /// @name Audio Input
    /// @{

    /**
     * @brief Feed audio frame by service ID
     * @param sid  Service ID
     * @param data Audio data (AAC in ADTS, or MPEG audio frames)
     * @param len  Data length in bytes
     * @param pts  Presentation timestamp in 90kHz units
     */
    void feedAudioFrame(uint16_t sid, const uint8_t* data, size_t len, int64_t pts);

    /**
     * @brief The time line of the output reached pts, with no audio frame
     *        put out (one not wanted): PAT, PMT and SDT go out on time
     * @param pts Presentation timestamp in 90kHz units (real time)
     */
    void tick(int64_t pts);

    /// @}

    /// @name Metadata Updates
    /// @{

    /**
     * @brief The dynamic label of a service, put out as RDS RadioText on its
     *        rds_pid (on a change and then every few seconds); "" = none
     * @param sid  Service ID
     * @param text The label (UTF-8)
     */
    void setRadioText(uint16_t sid, const std::string& text);

    /**
     * @brief The DL Plus tags of the dynamic label that was set last
     * @param sid   Service ID
     * @param text  The label the tags are about (as given to setRadioText)
     * @param tags  Each {content type, start marker, length marker}, in characters of the label
     * @param item_toggle, item_running  The two bits of the DL Plus command
     *
     * They go out as RadioText Plus (RT+) with the RadioText: the tags that
     * are still in it after its cut to 64 characters.
     */
    void setRadioTextPlus(uint16_t sid, const std::string& text, const std::vector<std::array<uint8_t, 3>>& tags,
                          bool item_toggle, bool item_running);

    /**
     * @brief The programme type of a service as RDS has it, and its name:
     *        with the RadioText on its rds_pid
     * @param sid  Service ID
     * @param pty  0..31; -1 = not known
     * @param ptyn 8 characters of the RDS character set; "" = none
     */
    void setProgrammeType(uint16_t sid, int pty, const std::string& ptyn);

    /**
     * @brief Update service label: another name is a new version of the
     *        SDT, which goes out with the next PAT
     * @param sid  Service ID
     * @param name New service name
     */
    void updateServiceLabel(uint16_t sid, const std::string& name);

    /// @}

private:
    // Build and output PSI tables
    void outputPat();
    void outputPmt(const TsService& service);
    void outputSdt();

    // Output a section as TS packets
    void outputSection(uint16_t pid, const std::vector<uint8_t>& section);

    // Output PES packet with optional PCR (stream_id 0xC0: audio, 0xBD: private stream 1)
    void outputPes(uint16_t pid, const uint8_t* data, size_t len, int64_t pts, bool insert_pcr, int64_t pcr,
                   uint8_t stream_id = 0xC0);

    // The RadioText of the services that have one: due ones out at pts
    void outputRadioTexts(int64_t pts);

    // Write single TS packet
    void writePacket(const uint8_t* packet);

    // Callbacks and state
    TsCallback output_;

    // Ensemble info
    uint16_t tsid_{0x0001};
    uint16_t onid_{0x0001};
    std::string provider_name_;

    // Services
    std::vector<TsService> services_;
    std::map<uint16_t, size_t> sid_to_index_;

    // Continuity counters per PID
    std::map<uint16_t, uint8_t> cc_;

    // PSI version numbers
    uint8_t pat_version_{0};
    uint8_t sdt_version_{0};

    // RadioText per service: the UECP frame of its text, when it went out last
    struct RadioText {
        std::vector<RdsText> parts;  // the label as RadioTexts: one, or several for a long one
        size_t part{0};              // the one that is on
        int64_t part_pts{-1};        // since when (-1: not sent yet)
        std::string text;            // the part that is on, in the RDS character set
        bool fresh{false};           // not sent yet: its first frame changes the A/B flag
        std::vector<uint8_t> frame;
        std::vector<uint8_t> plus_frame;  // its RT+ tags, when it has some
        std::vector<uint8_t> label_frame; // the whole label, for receivers that know that
        std::vector<uint8_t> type_frames; // the programme type and its name
        // the DL Plus tags of the label ({content type, start, length - 1} in its characters)
        std::vector<std::array<uint8_t, 3>> tags;
        bool item_toggle{false}, item_running{false};
        int64_t sent_pts{-1};        // -1 = due
    };
    std::map<uint16_t, RadioText> radio_text_;
    static constexpr int64_t RADIO_TEXT_REPEAT_PTS = 3 * 90000;  // again after 3 s
    static constexpr int64_t RADIO_TEXT_PART_PTS = 6 * 90000;    // a part of a long label is on for 6 s
    void showRadioTextPart(RadioText& rt, size_t part);

    // Audio frame buffering for PES aggregation (reduces overhead, improves playback)
    struct AudioBuffer {
        std::vector<uint8_t> data;
        int64_t first_pts{0};
        int64_t last_pts{-1};   // of the last frame fed (also after a flush), -1 = none
    };
    std::map<uint16_t, int64_t> frame_step_;      // per service: PTS from one frame to the next
    std::map<uint16_t, int64_t> last_audio_pts_;  // per service: PTS of the last frame put out
    static constexpr int64_t PES_TARGET_PTS = 5400;   // a PES of 60 ms at least (and a PCR within 100 ms)
    static constexpr int64_t PCR_LEAD_PTS = 36000;    // the PCR is 400 ms before the PTS
    std::map<uint16_t, AudioBuffer> audio_buffers_;
    static constexpr size_t PES_TARGET_SIZE = 1400;  // Target ~1400 bytes per PES (FFmpeg uses ~1355)

    void flushAudioBuffer(uint16_t sid);

    // Time-based PSI output (PAT/PMT every 230ms, SDT every ~667ms)
    int64_t last_psi_pts_{-1};  // Last PTS when PSI was output (-1 = not yet)
    static constexpr int64_t PSI_INTERVAL_PTS = 20700;  // 230ms in 90kHz PTS units
    static constexpr int64_t SDT_INTERVAL_PTS = 60000;  // ~667ms in 90kHz PTS units
    int64_t last_sdt_pts_{-1};
};

} // namespace tvhair
