// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Jennifer Sanchez
//
// RAM-only repeater-name table for the JenCore companion. A path only carries hashes of a repeater's
// public key, so this keeps the few bytes needed to name a path without taking a contact slot.
#pragma once

#include "JenCoreContacts.h"
#include "configuration.h"
#include "memory/MemClass.h"
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <strings.h>

#ifndef JENCORE_REPEATER_NAMES_MAX
#if defined(ARCH_NRF52)
// The 28 KB LittleFS and the small nRF52 heaps make a bigger table a poor trade; names are relearned after a reboot.
#define JENCORE_REPEATER_NAMES_MAX 48
#elif MESHTASTIC_MEM_CLASS <= MEM_CLASS_TINY
#define JENCORE_REPEATER_NAMES_MAX 32
#elif MESHTASTIC_MEM_CLASS == MEM_CLASS_SMALL
#define JENCORE_REPEATER_NAMES_MAX 64
#elif MESHTASTIC_MEM_CLASS == MEM_CLASS_MEDIUM
#define JENCORE_REPEATER_NAMES_MAX 128
#else
#define JENCORE_REPEATER_NAMES_MAX 256
#endif
#endif

#ifndef JENCORE_REPEATER_NAME_LEN
#if defined(ARCH_NRF52)
#define JENCORE_REPEATER_NAME_LEN 12
#else
#define JENCORE_REPEATER_NAME_LEN 32
#endif
#endif

/// A JenCore node heard over RF, known by the start of its key. Kept apart from contacts so a busy
/// mountain full of repeaters never takes a slot from someone the user writes to.
struct JenCoreRepeaterName {
    static constexpr size_t PREFIX_LEN = 3;
    static constexpr size_t NAME_LEN = JENCORE_REPEATER_NAME_LEN;
    static constexpr uint8_t HOPS_UNKNOWN = 0xFF;
    static constexpr uint8_t TYPE_REPEATER = 2;

    uint8_t prefix[PREFIX_LEN] = {};
    uint8_t type = 0;
    uint32_t nodeNum = 0;    // JenCoreContacts<1>::nodeNumForKey of the whole key; guards prefix collisions
    uint32_t heardAt = 0;    // Time::getUptimeSecs() + 1 when last heard
    uint32_t lastAdvert = 0; // signed advert timestamp last taken, to reject replays
    char name[NAME_LEN] = {};
    int8_t snrQuarter = 0;
    uint8_t hopsPlusOne = 0;
    uint16_t heard = 0; // recency stamp; 0 marks a free slot

    uint8_t hops() const { return hopsPlusOne ? hopsPlusOne - 1 : HOPS_UNKNOWN; }
    float snr() const { return snrQuarter / 4.0f; }
    bool heardThisBoot() const { return heardAt != 0; }
    uint32_t ageSecs(uint32_t uptimeSecs) const { return uptimeSecs + 1 > heardAt ? uptimeSecs + 1 - heardAt : 0; }

    void copyName(char out[NAME_LEN + 1]) const
    {
        memcpy(out, name, NAME_LEN);
        out[NAME_LEN] = 0;
    }
};
static_assert(sizeof(JenCoreRepeaterName) == 20 + JenCoreRepeaterName::NAME_LEN,
              "an entry is budgeted at 20 B plus its name");

struct JenCoreHeard {
    float snr = 0;
    uint8_t hops = JenCoreRepeaterName::HOPS_UNKNOWN;
    uint8_t type = JenCoreRepeaterName::TYPE_REPEATER;
    uint32_t uptimeSecs = 0;
    uint32_t advertTime = 0;
};

namespace JenCoreRepeaterLabel
{
/// The few bytes of a name worth keeping: trim blanks, skip control/markdown bytes and cut on a UTF-8 boundary.
/// out holds NAME_LEN + 1 bytes. Returns the length.
inline size_t make(const char *src, char *out)
{
    constexpr size_t cap = JenCoreRepeaterName::NAME_LEN;
    size_t len = 0;
    out[0] = 0;
    if (!src)
        return 0;
    for (const uint8_t *p = (const uint8_t *)src; *p;) {
        const uint8_t c = *p;
        const size_t seq = c >= 0xF0 ? 4 : c >= 0xE0 ? 3 : c >= 0xC0 ? 2 : 1;
        size_t have = 1;
        while (have < seq && (p[have] & 0xC0) == 0x80)
            have++;
        const bool markdown = c < 0x20 || c == '*' || c == '_' || c == '~' || c == '`' || c == '[' || c == ']';
        const bool leadingBlank = c == ' ' && len == 0;
        if (!markdown && !leadingBlank) {
            if (len + have > cap)
                break;
            memcpy(&out[len], p, have);
            len += have;
        }
        p += have;
    }
    while (len > 0 && out[len - 1] == ' ')
        len--;
    out[len] = 0;
    return len;
}
} // namespace JenCoreRepeaterLabel

/// Newest-heard-first table. A full table gives up the entry heard longest ago.
template <size_t N> class JenCoreRepeaterNames
{
  public:
    using Entry = JenCoreRepeaterName;

    static constexpr size_t capacity() { return N; }

    /// Learn or refresh the node with this key. An older signed advert is ignored as a replay.
    Entry *learn(const uint8_t pub[32], const char *name, const JenCoreHeard &how)
    {
        const uint32_t nodeNum = JenCoreContacts<1>::nodeNumForKey(pub);
        Entry *e = findByPrefixExact(pub);
        if (e && e->nodeNum != 0 && e->nodeNum != nodeNum)
            e = nullptr; // a different key only shares the prefix: do not let it take the entry over
        if (!e) {
            e = &entries[victim()];
            *e = Entry();
            memcpy(e->prefix, pub, Entry::PREFIX_LEN);
        }
        if (e->heard && how.advertTime < e->lastAdvert)
            return nullptr; // older signed advert: replay
        char label[Entry::NAME_LEN + 1];
        const size_t len = JenCoreRepeaterLabel::make(name, label);
        if (len) {
            memset(e->name, 0, sizeof(e->name));
            memcpy(e->name, label, len);
        }
        e->type = how.type;
        e->nodeNum = nodeNum;
        e->heardAt = how.uptimeSecs + 1;
        e->lastAdvert = how.advertTime;
        const float q = how.snr * 4.0f;
        e->snrQuarter = q > 127.0f ? 127 : q < -128.0f ? -128 : (int8_t)q;
        e->hopsPlusOne = how.hops >= Entry::HOPS_UNKNOWN ? 0 : (uint8_t)(how.hops + 1);
        touch(e);
        return e;
    }

    /// Entries whose key starts with the first size bytes of prefix.
    size_t findByPrefix(const uint8_t *prefix, uint8_t size, const Entry **out, size_t max) const
    {
        if (!prefix || size == 0)
            return 0;
        if (size > Entry::PREFIX_LEN)
            size = Entry::PREFIX_LEN;
        size_t total = 0;
        for (const Entry &e : entries) {
            if (!e.heard || memcmp(e.prefix, prefix, size) != 0)
                continue;
            if (out && total < max)
                out[total] = &e;
            total++;
        }
        return total;
    }

    /// Entries whose kept name starts with what the user typed.
    size_t findByName(const char *typed, const Entry **out, size_t max) const
    {
        char label[Entry::NAME_LEN + 1];
        const size_t len = JenCoreRepeaterLabel::make(typed, label);
        if (len == 0)
            return 0;
        size_t total = 0;
        for (const Entry &e : entries) {
            if (!e.heard || strncasecmp(e.name, label, len) != 0)
                continue;
            if (out && total < max)
                out[total] = &e;
            total++;
        }
        return total;
    }

    size_t count() const
    {
        size_t n = 0;
        for (const Entry &e : entries)
            if (e.heard)
                n++;
        return n;
    }

    const Entry *at(size_t i) const { return i < N && entries[i].heard ? &entries[i] : nullptr; }

    /// Entries heard most recently first, up to max. Returns how many were written.
    size_t newestFirst(const Entry **out, size_t max) const
    {
        size_t n = 0;
        for (const Entry &e : entries) {
            if (!e.heard || max == 0)
                continue;
            size_t at = 0;
            while (at < n && out[at]->heard > e.heard)
                at++;
            if (at >= max)
                continue;
            for (size_t k = (n < max ? n : max - 1); k > at; k--)
                out[k] = out[k - 1];
            out[at] = &e;
            if (n < max)
                n++;
        }
        return n;
    }

  private:
    Entry entries[N] = {};
    uint16_t clock = 0;

    Entry *findByPrefixExact(const uint8_t pub[32]) const
    {
        for (const Entry &e : entries)
            if (e.heard && memcmp(e.prefix, pub, Entry::PREFIX_LEN) == 0)
                return const_cast<Entry *>(&e);
        return nullptr;
    }

    size_t victim() const
    {
        size_t best = 0;
        for (size_t i = 0; i < N; i++) {
            if (!entries[i].heard)
                return i;
            if (entries[i].heard < entries[best].heard)
                best = i;
        }
        return best;
    }

    void touch(Entry *e)
    {
        if (++clock == 0)
            clock = 1;
        e->heard = clock;
    }
};
