// Callback-based logging implementation (as in libdvbdab)

#include "logging.h"
#include <cstdio>
#include <cstdarg>
#include <atomic>

namespace tvhair {

// Global state
static LogCallback g_callback = nullptr;
// what is formatted at all: information and above, and what is for
// debugging. Who takes the lines (the callback: a host) decides what of them
// is shown
static constexpr LogLevel kLevel = LogLevel::DEBUG;

// Level names for default output
static const char* level_names[] = {
    "ERROR", "WARN", "INFO", "DEBUG", "TRACE"
};

void set_log_callback(LogCallback callback) {
    g_callback = callback;
}

bool should_log(LogLevel level) {
    return static_cast<int>(level) <= static_cast<int>(kLevel);
}

void log_message(LogLevel level, const char* tag, const char* fmt, ...) {
    // Early exit if level is filtered
    if (!should_log(level)) return;

    // Format the message
    char buffer[1024];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);

    if (g_callback) {
        // Use external callback
        g_callback(level, tag, buffer);
    } else {
        // Default: stderr output
        int lvl = static_cast<int>(level);
        if (lvl >= 0 && lvl <= 4) {
            fprintf(stderr, "[%s] [%s] %s\n", level_names[lvl], tag, buffer);
        } else {
            fprintf(stderr, "[?] [%s] %s\n", tag, buffer);
        }
    }
}

} // namespace tvhair

// C API implementation
extern "C" {

// Adapter to convert C callback to C++ callback
static tvhair_log_callback_t g_c_callback = nullptr;

static void c_callback_adapter(tvhair::LogLevel level, const char* tag, const char* message) {
    if (g_c_callback) {
        g_c_callback(static_cast<int>(level), tag, message);
    }
}

void tvhair_set_log_callback(tvhair_log_callback_t callback) {
    g_c_callback = callback;
    if (callback) {
        tvhair::set_log_callback(c_callback_adapter);
    } else {
        tvhair::set_log_callback(nullptr);
    }
}

} // extern "C"
