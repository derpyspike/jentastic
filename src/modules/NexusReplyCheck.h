// SPDX-License-Identifier: AGPL-3.0-only
//
// What a Nexus command checks before its reply claims success: arguments parsed whole (garbage is an error, never a
// silent 0) and the reason a packet was not sent. No hardware or globals, so native tests can drive it.
#pragma once

#include "mesh/MeshTypes.h"

#include <ctype.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

namespace meshtastic::nexus
{

/// s must be one number (base 0: 195 or 0xC3) in [min, max] and nothing else. out is untouched on failure.
inline bool parseNumber(const char *s, int32_t min, int32_t max, int32_t &out, int base = 10)
{
    if (!s || !(isdigit((unsigned char)*s) || *s == '-'))
        return false;
    char *end = nullptr;
    const long long v = strtoll(s, &end, base);
    while (*end == ' ')
        end++;
    if (end == s || *end != '\0' || v < min || v > max)
        return false;
    out = (int32_t)v;
    return true;
}

/// Two numbers in [min, max] separated by spaces and nothing else.
inline bool parseTwoNumbers(const char *s, int32_t min, int32_t max, int32_t &a, int32_t &b)
{
    char first[12];
    const size_t len = s ? strcspn(s, " ") : 0;
    if (len == 0 || len >= sizeof(first) || s[len] == '\0')
        return false;
    memcpy(first, s, len);
    first[len] = '\0';
    const char *second = s + len;
    while (*second == ' ')
        second++;
    int32_t x, y;
    if (!parseNumber(first, min, max, x) || !parseNumber(second, min, max, y))
        return false;
    a = x;
    b = y;
    return true;
}

/// Hex digits only (0x, ! and * prefixes allowed), at most maxDigits of them.
inline bool parseHex(const char *s, unsigned maxDigits, uint64_t &out)
{
    if (!s)
        return false;
    if (*s == '!' || *s == '*')
        s++;
    else if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X'))
        s += 2;
    const size_t digits = strspn(s, "0123456789abcdefABCDEF");
    if (digits == 0 || digits > maxDigits || s[digits + strspn(s + digits, " ")] != '\0')
        return false;
    out = strtoull(s, nullptr, 16);
    return true;
}

inline bool parseOnOff(const char *s, bool &out)
{
    if (s && (strcasecmp(s, "ON") == 0 || strcmp(s, "1") == 0))
        out = true;
    else if (s && (strcasecmp(s, "OFF") == 0 || strcmp(s, "0") == 0))
        out = false;
    else
        return false;
    return true;
}

/// "lat,lon" in degrees, to 1e-7 degree integers. False outside the globe or with anything left over.
inline bool parseLatLon(const char *s, int32_t &latI, int32_t &lonI)
{
    if (!s)
        return false;
    char *end = nullptr;
    const double lat = strtod(s, &end);
    if (end == s || *end != ',')
        return false;
    const char *lonStr = end + 1;
    const double lon = strtod(lonStr, &end);
    while (*end == ' ')
        end++;
    if (end == lonStr || *end != '\0' || !(lat >= -90 && lat <= 90) || !(lon >= -180 && lon <= 180))
        return false;
    latI = (int32_t)lround(lat * 1e7);
    lonI = (int32_t)lround(lon * 1e7);
    return true;
}

/// A channel key is 1 byte (a built-in key, or 0 for none), AES-128 or AES-256. Other lengths are a mistyped key.
inline bool isChannelKeyLength(size_t bytes)
{
    return bytes == 1 || bytes == 16 || bytes == 32;
}

/// Why sendToMesh() did not send, or nullptr if the packet is on its way. Router returns Routing_Error values through the
/// same int, and two collide with ERRNO_*: 33 is NO_INTERFACES or NOT_AUTHORIZED, 34 is DISABLED or PKI_FAILED. radioDown
/// (why the radio can't send: TX off, transparent mode, JenWAN, no radio; nullptr when it can) tells them apart.
inline const char *sendFailure(int err, bool outputBlocked, const char *radioDown, bool toUs)
{
    if (outputBlocked)
        return "blocked by OUTDROP";
    if (err == ERRNO_OK || (err == ERRNO_SHOULD_RELEASE && toUs))
        return nullptr;
    if (radioDown)
        return radioDown;
    switch (err) {
    case meshtastic_Routing_Error_NOT_AUTHORIZED: // == ERRNO_NO_INTERFACES, which radioDown covers
        return "this channel does not carry coordinates";
    case meshtastic_Routing_Error_PKI_FAILED: // == ERRNO_DISABLED, which radioDown covers
        return "encryption failed";
    case meshtastic_Routing_Error_DUTY_CYCLE_LIMIT:
        return "duty cycle limit reached";
    case meshtastic_Routing_Error_PKI_SEND_FAIL_PUBLIC_KEY:
        return "no public key for that node";
    case meshtastic_Routing_Error_TOO_LARGE:
        return "message too long";
    case meshtastic_Routing_Error_NO_CHANNEL:
        return "no such channel";
    default:
        return "radio refused it";
    }
}

} // namespace meshtastic::nexus
