// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Jennifer Sanchez
//
// External QSPI flash layout: a raw 1 MB OxiOTA partition first, then the
// /ext and /secondary LittleFS partitions. Pure, so native tests cover it.

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace nexus::extlayout
{
constexpr uint32_t KB = 1024;
constexpr uint32_t MB = 1024 * KB;
constexpr uint32_t ALIGN = 4 * KB; // erase block
constexpr uint32_t OTA_BYTES = 1 * MB;

struct Layout {
    uint32_t otaBytes; // at 0
    uint32_t extBytes; // at otaBytes
    uint32_t secBytes; // at otaBytes + extBytes
};

/// 2 MB: 1M OxiOTA + 256K ext + 768K secondary. 8 MB: 1M + 512K + 6.5M.
/// Any other chip over 1 MB: 1M OxiOTA, then ext 1/4 and secondary 3/4 of the rest.
/// 1 MB or less: no room for OxiOTA, so ext 1/4 and secondary 3/4 of the chip.
constexpr Layout layoutFor(uint32_t capacity)
{
    if (capacity == 2 * MB)
        return {OTA_BYTES, 256 * KB, 768 * KB};
    if (capacity == 8 * MB)
        return {OTA_BYTES, 512 * KB, 6 * MB + 512 * KB};
    const uint32_t ota = capacity > OTA_BYTES ? OTA_BYTES : 0;
    const uint32_t rest = (capacity - ota) / ALIGN * ALIGN;
    const uint32_t ext = rest / 4 / ALIGN * ALIGN;
    return {ota, ext, rest - ext};
}

/// OxiOTA header, 16 bytes little-endian at the start of the partition:
///   0..5  "OxiOTA"   6..7 zero   8..11 version u32   12..15 image length u32
constexpr size_t OTA_HEADER_LEN = 16;
constexpr char OTA_MAGIC[6] = {'O', 'x', 'i', 'O', 'T', 'A'};

enum class OtaHeader : uint8_t { Valid, Blank, Other };

inline void encodeOtaHeader(uint32_t version, uint32_t length, uint8_t out[OTA_HEADER_LEN])
{
    memcpy(out, OTA_MAGIC, sizeof(OTA_MAGIC));
    out[6] = out[7] = 0;
    for (int i = 0; i < 4; i++) {
        out[8 + i] = (uint8_t)(version >> (8 * i));
        out[12 + i] = (uint8_t)(length >> (8 * i));
    }
}

inline OtaHeader parseOtaHeader(const uint8_t in[OTA_HEADER_LEN], uint32_t *version, uint32_t *length)
{
    bool blank = true;
    for (size_t i = 0; i < OTA_HEADER_LEN; i++)
        blank = blank && in[i] == 0xFF;
    if (blank)
        return OtaHeader::Blank;
    if (memcmp(in, OTA_MAGIC, sizeof(OTA_MAGIC)) != 0 || in[6] != 0 || in[7] != 0)
        return OtaHeader::Other;
    uint32_t v = 0, l = 0;
    for (int i = 0; i < 4; i++) {
        v |= (uint32_t)in[8 + i] << (8 * i);
        l |= (uint32_t)in[12 + i] << (8 * i);
    }
    if (version)
        *version = v;
    if (length)
        *length = l;
    return OtaHeader::Valid;
}
} // namespace nexus::extlayout
