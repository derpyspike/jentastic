// SPDX-License-Identifier: AGPL-3.0-only
// TELEDIA message codec: see NexusTeleDiaCodec.h.
// Measured on real days from the syslog (2026-12-12; temp 30, INA 50, volt 60, ChUtil 10 at 1 %, airtime 20 min at
// 0.1 %): version 3 (byte headers, one CRC32, each series padded to a byte) ~215 B a day; the residuals alone ~138 B.
// Version 4 is one bit stream with small headers (a full day without gaps does not carry its first minute or count)
// so a whole day fits in one text message. Residual coders compared: fixed Rice k, k per block, adaptive k and adaptive
// binary arithmetic coding were all within 5 % (fixed k best): the predictor matters more (mean of 3 for ChUtil).
// Version 5 adds an adaptive k per series (1 bit, +2 bits for the reset) used only when shorter: with temp 60, INA 30,
// volt 120, ChUtil 20 at 2 %, airtime 30 it saves ~2.5 B a day (airtime), ~146 B a day in all.
#include "modules/NexusTeleDia.h" // NEXUS_ENABLE_TELEDIA
#include "modules/NexusTeleDiaCodec.h"
#undef bit // Arduino's macro; the bit reader and writer below have a member of that name

// 8.6 KB of static scratch: only where it is used (the sampler, and the native tests)
#if NEXUS_ENABLE_TELEDIA || defined(ARCH_PORTDUINO)
#include <limits.h>
#include <string.h>

namespace nexus
{
namespace teledia
{
namespace codec
{
namespace
{
constexpr int RICE_ESC = 24; // unary part this long = escape, then the value in 32 bits
constexpr int NPRED = 4;

/// LSB-first bit writer
struct Wr {
    uint8_t *p;
    size_t cap, len;
    bool ok;
    uint32_t acc, nacc;
    void bit(uint32_t b)
    {
        acc |= (b & 1) << nacc;
        if (++nacc == 8) {
            if (len < cap)
                p[len++] = (uint8_t)acc;
            else
                ok = false;
            acc = nacc = 0;
        }
    }
    void bits(uint32_t v, int n)
    {
        for (int i = 0; i < n; i++)
            bit(v >> i);
    }
    void varint(uint32_t v)
    {
        while (v >= 0x80) {
            bits((v & 0x7F) | 0x80, 8);
            v >>= 7;
        }
        bits(v, 8);
    }
    void flush()
    {
        while (nacc)
            bit(0);
    }
    void put(uint8_t b)
    {
        if (len < cap)
            p[len++] = b;
        else
            ok = false;
    }
};

struct Rd {
    const uint8_t *p;
    size_t len, pos;
    bool ok;
    uint32_t acc, nacc;
    uint32_t bit()
    {
        if (!nacc) {
            if (pos >= len) {
                ok = false;
                return 1; // ends any unary run
            }
            acc = p[pos++];
            nacc = 8;
        }
        const uint32_t b = acc & 1;
        acc >>= 1;
        nacc--;
        return b;
    }
    uint32_t bits(int n)
    {
        uint32_t v = 0;
        for (int i = 0; i < n; i++)
            v |= bit() << i;
        return v;
    }
    uint32_t varint()
    {
        uint32_t v = 0;
        for (int s = 0; s < 35 && ok; s += 7) {
            const uint32_t c = bits(8);
            v |= (c & 0x7F) << s;
            if (!(c & 0x80))
                return v;
        }
        ok = false;
        return 0;
    }
};

uint32_t zz(int32_t v)
{
    return ((uint32_t)v << 1) ^ (uint32_t)(v >> 31);
}
int32_t unzz(uint32_t v)
{
    return (int32_t)(v >> 1) ^ -(int32_t)(v & 1);
}
uint32_t riceBits(uint32_t z, int k)
{
    const uint32_t q = z >> k;
    return q < (uint32_t)RICE_ESC ? q + 1 + k : RICE_ESC + 32;
}
void riceWrite(Wr &b, uint32_t z, int k)
{
    const uint32_t q = z >> k;
    if (q >= (uint32_t)RICE_ESC) {
        b.bits(0, RICE_ESC);
        b.bits(z, 32);
        return;
    }
    b.bits(0, (int)q);
    b.bit(1);
    b.bits(z, k);
}
// Adaptive k (LOCO-I / JPEG-LS): k follows the running mean of the coded values; A and N are halved every R values.
constexpr uint8_t ADA_RESET[4] = {4, 8, 16, 32};
struct Ada {
    uint32_t a, n, reset;
    Ada(int k0, int r) : a(1u << k0), n(1), reset(ADA_RESET[r]) {}
    int k() const
    {
        int k = 0;
        while ((n << k) < a && k < 24)
            k++;
        return k;
    }
    void add(uint32_t z)
    {
        a += z > 0xFFFFu ? 0xFFFFu : z;
        if (++n >= reset) {
            a = (a + 1) >> 1;
            n = (n + 1) >> 1;
        }
    }
};
uint32_t riceRead(Rd &r, int k)
{
    uint32_t q = 0;
    while (r.ok && !r.bit())
        if (++q == (uint32_t)RICE_ESC)
            return r.bits(32);
    return (q << k) | r.bits(k);
}

int64_t floorDiv(int64_t a, int64_t b)
{
    int64_t q = a / b;
    if ((a % b) && ((a < 0) != (b < 0)))
        q--;
    return q;
}
int32_t clamp32(int64_t p)
{
    return p > INT32_MAX ? INT32_MAX : p < INT32_MIN + 1 ? INT32_MIN + 1 : (int32_t)p;
}

/// 0 previous value, 1 line through the last two, 2 mean of the last three, 3 mean of the last two
int32_t predict(int pred, const int32_t *v, int i)
{
    if (pred == 1 && i >= 2)
        return clamp32(2 * (int64_t)v[i - 1] - v[i - 2]);
    if (pred == 2 && i >= 3)
        return clamp32(floorDiv((int64_t)v[i - 1] + v[i - 2] + v[i - 3] + 1, 3));
    if (pred == 3 && i >= 2)
        return clamp32(floorDiv((int64_t)v[i - 1] + v[i - 2] + 1, 2));
    return v[i - 1];
}

uint32_t gcd(uint32_t a, uint32_t b)
{
    while (b) {
        const uint32_t t = a % b;
        a = b;
        b = t;
    }
    return a;
}

// Scratch for one series (single-threaded use: the firmware's main thread, the PC test)
int32_t s_vals[MIN_PER_DAY];
uint16_t s_mins[MIN_PER_DAY];

int countOf(const int32_t *a)
{
    int n = 0;
    if (a)
        for (int i = 0; i < MIN_PER_DAY; i++)
            if (a[i] != MISSING)
                n++;
    return n;
}

void encodeSeries(Wr &b, uint16_t interval, const int32_t *a)
{
    int n = 0;
    for (int m = 0; m < MIN_PER_DAY; m++)
        if (a[m] != MISSING) {
            s_vals[n] = a[m];
            s_mins[n++] = (uint16_t)m;
        }
    // grid step: the gcd of the distances (the interval itself unless it changed during the day)
    uint32_t iv = 0;
    for (int i = 1; i < n; i++)
        iv = gcd(iv, (uint32_t)(s_mins[i] - s_mins[0]));
    if (!iv)
        iv = interval ? interval : 1;
    const bool full = s_mins[0] == 0 && s_mins[n - 1] + iv >= (uint32_t)MIN_PER_DAY;
    int runs = 0;
    for (int i = 1; i < n; i++)
        if ((uint32_t)(s_mins[i] - s_mins[i - 1]) != iv)
            runs++;
    // the sensor's step: every value is first + step * k
    const int32_t first = s_vals[0];
    uint32_t step = 0;
    for (int i = 1; i < n; i++) {
        const int64_t d = (int64_t)s_vals[i] - first;
        step = gcd(step, (uint32_t)(d < 0 ? -d : d));
    }
    if (!step)
        step = 1;
    for (int i = 0; i < n; i++)
        s_vals[i] = (int32_t)(((int64_t)s_vals[i] - first) / (int64_t)step);
    int bestPred = 0, bestK = 0;
    uint64_t best = UINT64_MAX;
    for (int pred = 0; pred < NPRED; pred++)
        for (int k = 0; k < 8; k++) {
            uint64_t t = 0;
            for (int i = 1; i < n && t < best; i++)
                t += riceBits(zz(s_vals[i] - predict(pred, s_vals, i)), k);
            if (t < best) {
                best = t;
                bestPred = pred;
                bestK = k;
            }
        }
    // adaptive k with the chosen predictor, when it is shorter (2 more bits: the reset)
    int adaR = -1, adaK = 0;
    uint64_t adaBest = best;
    for (int k0 = 0; k0 < 8; k0++)
        for (int r = 0; r < 4; r++) {
            Ada ad(k0, r);
            uint64_t t = 2;
            for (int i = 1; i < n && t < adaBest; i++) {
                const uint32_t z = zz(s_vals[i] - predict(bestPred, s_vals, i));
                t += riceBits(z, ad.k());
                ad.add(z);
            }
            if (t < adaBest) {
                adaBest = t;
                adaR = r;
                adaK = k0;
            }
        }
    if (adaR >= 0)
        bestK = adaK;
    b.varint(iv);
    b.bits((uint32_t)bestPred | (runs ? 4u : 0u) | (step != 1 ? 8u : 0u) | (full ? 16u : 0u) | ((uint32_t)bestK << 5), 8);
    b.bit(adaR >= 0);
    if (adaR >= 0)
        b.bits((uint32_t)adaR, 2);
    if (!full) {
        b.varint(s_mins[0]);
        b.varint((s_mins[n - 1] - s_mins[0]) / iv); // last slot, counted from the first
    }
    if (runs) {
        b.varint((uint32_t)runs);
        int last = 0;
        for (int i = 1; i < n; i++) {
            const uint32_t gapSlots = (s_mins[i] - s_mins[i - 1]) / iv - 1;
            if (gapSlots) {
                b.varint((uint32_t)(i - last));
                b.varint(gapSlots);
                last = i;
            }
        }
    }
    b.varint(zz(first));
    if (step != 1)
        b.varint(step);
    Ada ad(bestK, adaR >= 0 ? adaR : 0);
    for (int i = 1; i < n; i++) {
        const uint32_t z = zz(s_vals[i] - predict(bestPred, s_vals, i));
        riceWrite(b, z, adaR >= 0 ? ad.k() : bestK);
        ad.add(z);
    }
}
} // namespace

uint32_t crc32(const uint8_t *p, size_t n)
{
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) {
        c ^= p[i];
        for (int k = 0; k < 8; k++)
            c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1)));
    }
    return ~c;
}

uint16_t crc16(const uint8_t *p, size_t n)
{
    uint16_t c = 0xFFFF; // CRC-16/CCITT-FALSE
    for (size_t i = 0; i < n; i++) {
        c ^= (uint16_t)p[i] << 8;
        for (int k = 0; k < 8; k++)
            c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
    }
    return c;
}

size_t encode(const DayIn *days, int nd, uint8_t *out, size_t cap)
{
    int written = 0;
    for (int i = 0; i < nd; i++) {
        bool any = false;
        for (int s = 0; s < NSERIES; s++)
            any = any || countOf(days[i].series[s]);
        if (days[i].dayNum >= 0 && any)
            written++;
    }
    if (written > MAX_DAYS)
        return 0;
    Wr b{out, cap, 0, true, 0, 0};
    b.bits(VERSION, 4);
    b.bits((uint32_t)written, 4);
    for (int i = 0; i < nd; i++) {
        const DayIn &d = days[i];
        uint32_t present = 0;
        for (int s = 0; s < NSERIES; s++)
            if (countOf(d.series[s]))
                present |= 1u << s;
        if (d.dayNum < 0 || !present)
            continue;
        b.bits((uint32_t)d.dayNum, 16);
        b.bits((uint32_t)(int8_t)(d.tzMin / 15), 8);
        b.bits(present, NSERIES);
        b.bits(d.flags, 2);
        for (int s = 0; s < NSERIES; s++)
            if (present & (1u << s))
                encodeSeries(b, d.interval[s], d.series[s]);
    }
    b.flush();
    if (!b.ok)
        return 0;
    const uint16_t c = crc16(out, b.len);
    b.put((uint8_t)c);
    b.put((uint8_t)(c >> 8));
    return b.ok ? b.len : 0;
}

bool decode(const uint8_t *in, size_t len, DayLookup lookup, void *ctx)
{
    if (len < 4)
        return false;
    if (crc16(in, len - 2) != (uint16_t)(in[len - 2] | in[len - 1] << 8))
        return false;
    Rd r{in, len - 2, 0, true, 0, 0};
    const uint32_t ver = r.bits(4);
    if (ver < 4 || ver > VERSION) // 4 = without the adaptive k bit, 4-5 = 5 series
        return false;
    const int nPresent = ver >= 6 ? NSERIES : 5;
    const int nDays = (int)r.bits(4);
    for (int dd = 0; dd < nDays && r.ok; dd++) {
        const int32_t dayNum = (int32_t)r.bits(16);
        const int16_t tz = (int16_t)((int8_t)r.bits(8) * 15);
        const uint32_t present = r.bits(nPresent);
        const uint8_t fl = (uint8_t)r.bits(2);
        int32_t *ser[NSERIES] = {};
        if (lookup)
            lookup(ctx, dayNum, tz, fl, ser);
        for (int s = 0; s < NSERIES && r.ok; s++) {
            if (!(present & (1u << s)))
                continue;
            const uint32_t iv = r.varint();
            const uint32_t mode = r.bits(8);
            if (iv < 1 || iv > (uint32_t)MIN_PER_DAY)
                return false;
            const int pred = mode & 3, k = (int)(mode >> 5);
            const bool ada = ver >= 5 && r.bit();
            const int adaR = ada ? (int)r.bits(2) : 0;
            uint32_t firstMin = 0, lastSlot = (MIN_PER_DAY - 1) / iv;
            if (!(mode & 16)) {
                firstMin = r.varint();
                lastSlot = r.varint();
            }
            if (firstMin >= (uint32_t)MIN_PER_DAY || firstMin + (uint64_t)lastSlot * iv >= (uint64_t)MIN_PER_DAY)
                return false;
            // minutes of the samples: every slot from the first to the last, minus the runs of missing slots
            const uint32_t runs = (mode & 4) ? r.varint() : 0;
            int n = 0;
            uint32_t slot = 0, done = 0;
            uint32_t nextAt = runs ? r.varint() : UINT32_MAX, runLen = runs ? r.varint() : 0;
            s_mins[n++] = (uint16_t)firstMin;
            while (r.ok) {
                slot++;
                if ((uint32_t)n == nextAt) {
                    slot += runLen;
                    if (++done < runs) {
                        nextAt += r.varint();
                        runLen = r.varint();
                    } else {
                        nextAt = UINT32_MAX;
                    }
                }
                if (slot > lastSlot)
                    break;
                s_mins[n++] = (uint16_t)(firstMin + slot * iv);
            }
            const int32_t first = unzz(r.varint());
            const uint32_t step = (mode & 8) ? r.varint() : 1;
            s_vals[0] = 0;
            Ada ad(k, adaR);
            for (int i = 1; i < n && r.ok; i++) {
                const uint32_t z = riceRead(r, ada ? ad.k() : k);
                ad.add(z);
                s_vals[i] = (int32_t)((uint32_t)predict(pred, s_vals, i) + (uint32_t)unzz(z));
            }
            for (int i = 0; ser[s] && i < n; i++)
                ser[s][s_mins[i]] = (int32_t)((int64_t)first + (int64_t)s_vals[i] * step);
        }
    }
    return r.ok;
}
} // namespace codec
} // namespace teledia
} // namespace nexus
#endif
