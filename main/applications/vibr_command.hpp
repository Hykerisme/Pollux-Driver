#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

enum class VibrParseResult
{
    ok,
    not_command,
    empty,
    odd_length,
    too_long,
};

inline VibrParseResult parse_vibr_command(const char *line, size_t length,
                                          uint8_t *samples, size_t capacity, size_t &sample_count)
{
    constexpr char kPrefix[] = "vibr:";
    constexpr size_t kPrefixLength = sizeof(kPrefix) - 1;
    sample_count = 0;
    if (length < kPrefixLength || memcmp(line, kPrefix, kPrefixLength) != 0)
        return VibrParseResult::not_command;

    const size_t payload_length = length - kPrefixLength;
    if (payload_length == 0)
        return VibrParseResult::empty;
    if (payload_length & 1U)
        return VibrParseResult::odd_length;
    const size_t count = payload_length / 2;
    if (count > capacity)
        return VibrParseResult::too_long;

    const auto nibble = [](char c) -> int {
        if (c >= '0' && c <= '9')
            return c - '0';
        if (c >= 'a' && c <= 'f')
            return c - 'a' + 10;
        if (c >= 'A' && c <= 'F')
            return c - 'A' + 10;
        return -1;
    };

    for (size_t i = 0; i < count; ++i)
    {
        const int high = nibble(line[kPrefixLength + i * 2]);
        const int low = nibble(line[kPrefixLength + i * 2 + 1]);
        uint8_t value = (high < 0 || low < 0)
                            ? 0
                            : static_cast<uint8_t>((high << 4) | low);
        if (value == 0x80)
            value = 0x81;
        samples[i] = value;
    }
    sample_count = count;
    return VibrParseResult::ok;
}
