// SPDX-License-Identifier: AGPL-3.0-only
// TELEDIA message codec. Lossless. Pinned by test/test_teledia_codec.
//
// Message (version 6; 5 adds the adaptive k bit, 6 has 12 series instead of 5; both older ones are still read):
// one bit stream, LSB first; "varint" = LEB128 in 8-bit groups, zz = zigzag.
//   version(4 bits)=6  nDays(4)
//   per day: dayNum(16, local days since 1970)  tz(8, signed, quarter hours local - UTC)
//            present(12 (5 before version 6): bit s = series s+1 is in the message)  flags(2: bit0 temperature from an I2C sensor, bit1 chip)
//     per present series, in type order (1 = temperature 0.1 C, 2 = INA ch1 current 0.1 mA, 3 = ChUtil 0.1 %,
//                                        4 = own TX airtime 0.01 % of the interval, 5 = INA ch1 voltage mV,
//                                        6/7 = INA ch2/ch3 current 0.1 mA, 8/9 = INA ch2/ch3 voltage mV,
//                                        10/11/12 = INA ch1/ch2/ch3 energy in the interval, mWh):
//       interval(varint, min: the gcd of the sample distances)
//       mode(8): bits0-1 predictor (0 previous, 1 line through the last two, 2 mean of three, 3 mean of two),
//                bit2 runs of missing slots, bit3 step != 1, bit4 whole day (first sample at 00:00, last in the last
//                slot: no first minute / last slot), bits5-7 Rice k
//       (version >= 5) adaptive(1): k follows the running mean of the coded values (LOCO-I), then reset(2): 4/8/16/32
//       not whole day: firstMinute(varint)  lastSlot(varint, slots after the first)
//       runs: count(varint), then per run: samples since the previous run(varint), missing slots(varint)
//       firstValue(zz varint)  [step(varint)]: every value is firstValue + step * n (the sensor's real resolution,
//       e.g. 0.4 mA on the INA3221: found as the gcd, so nothing is lost)
//       count-1 Rice codes of zz(n - prediction): z >> k zeros, a one, the k low bits; 24 zeros = escape + z in 32 bits
//   zero bits to the byte, then crc16 (CCITT-FALSE, little endian) of everything before it
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace nexus
{
namespace teledia
{
namespace codec
{
constexpr int MIN_PER_DAY = 1440;
constexpr int32_t MISSING = INT32_MIN;
constexpr uint8_t VERSION = 6;
constexpr int MAX_DAYS = 15;
constexpr uint8_t TYPE_TEMP = 1, TYPE_INA = 2, TYPE_CHUTIL = 3, TYPE_AIRTX = 4, TYPE_VOLT = 5, TYPE_INA2 = 6,
                  TYPE_INA3 = 7, TYPE_VOLT2 = 8, TYPE_VOLT3 = 9, TYPE_MWH1 = 10, TYPE_MWH2 = 11, TYPE_MWH3 = 12;
constexpr int NSERIES = 12; // series index = type - 1

struct DayIn {
    int32_t dayNum;
    int16_t tzMin;
    uint8_t flags;
    const int32_t *series[NSERIES]; // [MIN_PER_DAY] or null; MISSING where not sampled
    uint16_t interval[NSERIES];     // nominal intervals (minutes)
};

/// Encode `n` days (days without samples are skipped). Returns the length, 0 if it does not fit in `cap`.
size_t encode(const DayIn *days, int n, uint8_t *out, size_t cap);

/// For each day in a message: set series[type - 1] to the arrays to fill (left null: that series is skipped).
typedef void (*DayLookup)(void *ctx, int32_t dayNum, int16_t tzMin, uint8_t flags, int32_t *series[NSERIES]);
/// Decode a whole message (CRC checked). Values land in the arrays the lookup returns.
bool decode(const uint8_t *in, size_t len, DayLookup lookup, void *ctx);

uint32_t crc32(const uint8_t *p, size_t n);
uint16_t crc16(const uint8_t *p, size_t n);
} // namespace codec
} // namespace teledia
} // namespace nexus
