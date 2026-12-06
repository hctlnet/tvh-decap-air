#pragma once
// Callback-based logging system (as in libdvbdab)
// Allows integration with external logging systems (e.g., tvheadend)

#include <cstdarg>

namespace tvhair {

// Log levels (matching typical logging frameworks)
enum class LogLevel {
    ERROR = 0,
    WARN  = 1,
    INFO  = 2,
    DEBUG = 3,
    TRACE = 4
};

// Log callback signature: level, tag, message
using LogCallback = void(*)(LogLevel level, const char* tag, const char* message);

// Set the log callback (nullptr = use default stderr output)
void set_log_callback(LogCallback callback);

// Internal logging function (use macros below)
void log_message(LogLevel level, const char* tag, const char* fmt, ...);

// Check if a level would be logged (for expensive debug computations)
bool should_log(LogLevel level);

} // namespace tvhair

// C API for setting callback (for use from C code or tvheadend)
extern "C" {
    typedef void(*tvhair_log_callback_t)(int level, const char* tag, const char* message);
    void tvhair_set_log_callback(tvhair_log_callback_t callback);
}

// Logging macros - use these in code
// Tag is typically the component name (e.g., "DABPLUS", "PAD", "MUXER")

#define LOG_ERROR(tag, msg) \
    do { if (tvhair::should_log(tvhair::LogLevel::ERROR)) { \
        std::ostringstream _oss; _oss << msg; \
        tvhair::log_message(tvhair::LogLevel::ERROR, #tag, "%s", _oss.str().c_str()); \
    }} while(0)

#define LOG_WARN(tag, msg) \
    do { if (tvhair::should_log(tvhair::LogLevel::WARN)) { \
        std::ostringstream _oss; _oss << msg; \
        tvhair::log_message(tvhair::LogLevel::WARN, #tag, "%s", _oss.str().c_str()); \
    }} while(0)

#define LOG_INFO(tag, msg) \
    do { if (tvhair::should_log(tvhair::LogLevel::INFO)) { \
        std::ostringstream _oss; _oss << msg; \
        tvhair::log_message(tvhair::LogLevel::INFO, #tag, "%s", _oss.str().c_str()); \
    }} while(0)

#define LOG_DEBUG(tag, msg) \
    do { if (tvhair::should_log(tvhair::LogLevel::DEBUG)) { \
        std::ostringstream _oss; _oss << msg; \
        tvhair::log_message(tvhair::LogLevel::DEBUG, #tag, "%s", _oss.str().c_str()); \
    }} while(0)

#define LOG_TRACE(tag, msg) \
    do { if (tvhair::should_log(tvhair::LogLevel::TRACE)) { \
        std::ostringstream _oss; _oss << msg; \
        tvhair::log_message(tvhair::LogLevel::TRACE, #tag, "%s", _oss.str().c_str()); \
    }} while(0)

// Include sstream for the macros
#include <sstream>
