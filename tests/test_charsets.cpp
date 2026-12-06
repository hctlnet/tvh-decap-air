// The texts of RDS: the bytes of the RDS character set (the G0 code table)
// to UTF-8 and back are the same bytes, one character each - the tags of
// RadioText Plus count the characters - and the characters where the table
// differs from the one of DAB labels are those of RDS.
//
// SPDX-License-Identifier: GPL-3.0-or-later
#include "../src/ts/charsets.hpp"

#include <cstdio>
#include <string>
#include <vector>

using namespace tvhair;

static int failures = 0;
#define CHECK(c, ...)                         \
    do {                                      \
        if (!(c)) {                           \
            std::printf("FAIL: " __VA_ARGS__); \
            std::printf("\n");                \
            failures++;                       \
        }                                     \
    } while (0)

// the characters of a UTF-8 text
static size_t characters(const std::string& s) {
    size_t n = 0;
    for (unsigned char c : s) n += (c & 0xC0) != 0x80;
    return n;
}

static std::string utf8Of(uint8_t b) {
    return rdsToUtf8(&b, 1);
}

int main() {
    // every character of the table there and back
    std::vector<uint8_t> all;
    for (int b = 0x20; b <= 0xFE; b++)
        if (b != 0x7F) all.push_back(static_cast<uint8_t>(b));
    const std::string utf8 = rdsToUtf8(all.data(), all.size());
    CHECK(characters(utf8) == all.size(), "%zu bytes are %zu characters", all.size(), characters(utf8));
    const std::string back = utf8ToRds(utf8);
    CHECK(back == std::string(all.begin(), all.end()), "the bytes 0x20 to 0xFE are not the same after UTF-8 and back");

    // where RDS has other characters than DAB labels
    CHECK(utf8Of(0x7C) == "|", "0x7C is not |");
    CHECK(utf8Of(0x24) == "¤", "0x24 is not the currency sign");
    CHECK(utf8Of(0x5E) == "―", "0x5E is not the horizontal bar");
    CHECK(utf8Of(0xB2) == "²", "0xB2 is not superscript two");
    CHECK(utf8Of(0xBF) == "§", "0xBF is not the section sign");
    CHECK(utf8Of(0xAB) == "$", "0xAB is not the dollar sign");
    // ... and the same where they are the same
    CHECK(utf8Of(0x91) == "ä" && utf8Of(0x97) == "ö" && utf8Of(0x99) == "ü" && utf8Of(0x8D) == "ß",
          "the umlauts and sharp s are not those of RDS");
    // no character: a space, so the characters stay where they are
    const uint8_t none[] = {'A', 0x0D, 0x7F, 0xFF, 'B'};
    CHECK(rdsToUtf8(none, sizeof(none)) == "A   B", "a control code, 0x7F and 0xFF are not spaces");

    const uint8_t acdc[] = {'A', 'C', 0x7C, 'D', 'C'};
    std::printf("RDS %zu characters there and back; \"AC|DC\" is \"%s\"\n", all.size(), rdsToUtf8(acdc, sizeof(acdc)).c_str());
    if (failures) {
        std::printf("%d checks failed\n", failures);
        return 1;
    }
    std::printf("all checks passed\n");
    return 0;
}
