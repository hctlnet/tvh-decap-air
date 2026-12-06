#pragma once
// The character set of RDS (IEC 62106, annex E)

#include <cstdint>
#include <cstddef>
#include <string>

namespace tvhair {

// A text in the RDS character set (IEC 62106, annex E: the G0 code table) to
// UTF-8, each byte one character: a byte that is no character there (a
// control code, 0x7F, 0xFF) becomes a space
std::string rdsToUtf8(const uint8_t* data, size_t len);

// UTF-8 to the RDS character set (IEC 62106, annex E: the G0 code table); a
// character that set does not have becomes '?'
std::string utf8ToRds(const std::string& utf8);

} // namespace tvhair
