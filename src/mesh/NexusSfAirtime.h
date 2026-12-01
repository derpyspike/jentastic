// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <stdint.h>

namespace nexus
{

/**
 * Air time per spreading factor, in the same windows as AirTime's totals: channel use (RX, TX and
 * noise) over the last 60 s in 10 s buckets, TX over the last hour in 1 min buckets. Fed with the
 * same milliseconds AirTime::logAirtime() gets, so the per-SF figures add up to its ChU / TxU.
 * Frames whose SF is unknown (failed before the header) go to the UNKNOWN slot.
 */
class SfAirtime
{
  public:
    static constexpr uint8_t SF_MIN = 5;
    static constexpr uint8_t SF_MAX = 12;
    static constexpr uint8_t UNKNOWN = SF_MAX - SF_MIN + 1; // slot index, after SF5..SF12
    static constexpr uint8_t SLOTS = UNKNOWN + 1;
    static constexpr uint8_t CH_BUCKETS = 6;  // x 10 s
    static constexpr uint8_t TX_BUCKETS = 60; // x 60 s

    static constexpr uint8_t slotForSf(uint8_t sf) { return (sf >= SF_MIN && sf <= SF_MAX) ? sf - SF_MIN : UNKNOWN; }

    void log(bool tx, uint8_t sf, uint32_t ms, uint32_t secNow)
    {
        advance(secNow);
        const uint8_t s = slotForSf(sf);
        ch[s][(secNow / 10) % CH_BUCKETS] = sat(ch[s][(secNow / 10) % CH_BUCKETS] + ms);
        if (tx)
            txm[s][(secNow / 60) % TX_BUCKETS] = sat(txm[s][(secNow / 60) % TX_BUCKETS] + ms);
    }

    /// Percent of the last 60 s this slot kept the channel busy
    float chPercent(uint8_t slot, uint32_t secNow)
    {
        advance(secNow);
        uint32_t sum = 0;
        for (uint16_t v : ch[slot])
            sum += v;
        return sum * 100.0f / (CH_BUCKETS * 10 * 1000.0f);
    }

    /// Percent of the last hour this slot transmitted
    float txPercent(uint8_t slot, uint32_t secNow)
    {
        advance(secNow);
        uint32_t sum = 0;
        for (uint16_t v : txm[slot])
            sum += v;
        return sum * 100.0f / (TX_BUCKETS * 60 * 1000.0f);
    }

  private:
    static uint16_t sat(uint32_t v) { return v > 0xFFFF ? 0xFFFF : (uint16_t)v; }

    // Zero the buckets that rolled out of each window since the last call, as AirTime::syncNow() does
    void advance(uint32_t secNow)
    {
        if (!started) {
            started = true;
            lastSec = secNow;
            return;
        }
        if (secNow <= lastSec)
            return;
        const uint32_t chSteps = secNow / 10 - lastSec / 10;
        for (uint32_t i = 1; i <= chSteps && i <= CH_BUCKETS; i++)
            for (auto &slot : ch)
                slot[(lastSec / 10 + i) % CH_BUCKETS] = 0;
        const uint32_t txSteps = secNow / 60 - lastSec / 60;
        for (uint32_t i = 1; i <= txSteps && i <= TX_BUCKETS; i++)
            for (auto &slot : txm)
                slot[(lastSec / 60 + i) % TX_BUCKETS] = 0;
        lastSec = secNow;
    }

    // uint16_t: a 10 s bucket holds at most 10000 ms and a 1 min bucket 60000 ms
    uint16_t ch[SLOTS][CH_BUCKETS] = {};
    uint16_t txm[SLOTS][TX_BUCKETS] = {};
    uint32_t lastSec = 0;
    bool started = false;
};

} // namespace nexus
