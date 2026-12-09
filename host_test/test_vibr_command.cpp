#include "../main/applications/vibr_command.hpp"

#include <cassert>
#include <cstdio>

static void check_valid_samples()
{
    const char line[] = "vibr:007f8180";
    uint8_t samples[4] = {};
    size_t count = 0;
    assert(parse_vibr_command(line, sizeof(line) - 1, samples, 4, count) == VibrParseResult::ok);
    assert(count == 4);
    assert(samples[0] == 0x00);
    assert(samples[1] == 0x7F);
    assert(samples[2] == 0x81);
    assert(samples[3] == 0x81);
}

static void check_invalid_pairs_become_silence()
{
    const char line[] = "vibr:G1?F";
    uint8_t samples[2] = {0x7F, 0x7F};
    size_t count = 0;
    assert(parse_vibr_command(line, sizeof(line) - 1, samples, 2, count) == VibrParseResult::ok);
    assert(count == 2 && samples[0] == 0 && samples[1] == 0);
}

static void check_malformed_lengths()
{
    uint8_t samples[2] = {};
    size_t count = 0;
    const char empty[] = "vibr:";
    const char odd[] = "vibr:ABC";
    const char too_long[] = "vibr:0000";
    const char other[] = "other:00";
    assert(parse_vibr_command(empty, sizeof(empty) - 1, samples, 2, count) == VibrParseResult::empty);
    assert(parse_vibr_command(odd, sizeof(odd) - 1, samples, 2, count) == VibrParseResult::odd_length);
    assert(parse_vibr_command(too_long, sizeof(too_long) - 1, samples, 1, count) == VibrParseResult::too_long);
    assert(parse_vibr_command(other, sizeof(other) - 1, samples, 2, count) == VibrParseResult::not_command);
}

int main()
{
    check_valid_samples();
    check_invalid_pairs_become_silence();
    check_malformed_lengths();
    std::puts("Vibr command parser tests passed");
}
