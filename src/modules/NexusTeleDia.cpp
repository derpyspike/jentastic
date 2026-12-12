// SPDX-License-Identifier: AGPL-3.0-only
// Nexus daily telemetry (TELEDIA): see NexusTeleDia.h. Message format: NexusTeleDiaCodec.h (the parts of one send,
// joined, are one message).
// Part: "TB:" msgId(u16) byte(part << 4 | nParts - 1) data(<= PART_DATA), raw bytes, on one of two ports (TELEDIA PORT):
//   TEXT     TEXT_MESSAGE_APP: a core port, so stock nodes in CORE_PORTNUMS_ONLY repeat it. Not valid UTF-8; a node
//            without TELEDIA hands it to its phone as an unreadable text.
//   PRIVATE  PRIVATE_APP: no phone shows it. A relay that decodes the Nexus channel and filters to core ports drops it,
//            unless it runs this firmware (Nexus channels are exempt from that filter: corePortsOnlyApplies()).
// Received on either port, whatever this node sends on. Still accepted: "TD:" + basE91 of the same bytes and packets on
// PORT ('T' + the same bytes), both from older senders.
// Log line per 64 data bytes: "TELEDIA part from=!xxxxxxxx msg=xxxx p=i/n off=o len=l hex=..." (the PC joins them).
//
// Series (index = codec type - 1), each with its own interval (0 = off):
//   0 temperature, 0.1 C: the I2C sensor's if there is one, else the ESP32's own (flag in the day)
//   1 INA channel 1 current, 0.1 mA (one reading)
//   2 channel utilisation, 0.1 % units in 2 % steps: mean of the interval
//   3 own TX airtime, 0.01 % units rounded to 0.1 % of the interval: TX milliseconds logged by AirTime in the interval
//   4 INA channel 1 voltage, mV (one reading)
//   5/6 INA channel 2/3 current, 0.1 mA; 7/8 INA channel 2/3 voltage, mV (one reading each)
//   9/10/11 INA channel 1/2/3 energy in the interval, mWh: V x I read every ENERGY_READ_MS and summed. Stored only for a
//     whole interval with at least half of it covered by readings, scaled to the whole interval.
#include "configuration.h"
#include "modules/NexusTeleDia.h"
#include "modules/NexusTeleDiaCodec.h"
#include <stdio.h>
#include <string.h>

// ---- receiving: every platform (a node that cannot sample still logs the parts for the PC) ----
namespace nexus
{
namespace teledia
{
namespace
{
constexpr size_t PART_HDR = 4;
uint32_t s_partsRx = 0;

// ---- basE91 (Joachim Henke): only to read "TD:" parts from older firmwares ----
const char B91[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789!#$%&()*+,./:;<=>?@[]^_`{|}~\"";

int b91val(char c)
{
    const char *p = c ? strchr(B91, c) : nullptr;
    return p ? (int)(p - B91) : -1;
}

/// Decode; returns the length, or 0 on a character outside the alphabet or too much data
size_t b91dec(const char *in, size_t n, uint8_t *out, size_t cap)
{
    uint32_t b = 0;
    int bits = 0, v = -1;
    size_t o = 0;
    for (size_t i = 0; i < n; i++) {
        const int d = b91val(in[i]);
        if (d < 0)
            return 0;
        if (v < 0) {
            v = d;
            continue;
        }
        v += d * 91;
        b |= (uint32_t)v << bits;
        bits += (v & 8191) > 88 ? 13 : 14;
        do {
            if (o >= cap)
                return 0;
            out[o++] = b & 0xFF;
            b >>= 8;
            bits -= 8;
        } while (bits > 7);
        v = -1;
    }
    if (v >= 0) {
        if (o >= cap)
            return 0;
        out[o++] = (b | (uint32_t)v << bits) & 0xFF;
    }
    return o;
}

void logPart(uint32_t from, const uint8_t *pkt, size_t len)
{
    if (len <= PART_HDR)
        return;
    const uint32_t msg = pkt[1] | pkt[2] << 8;
    const uint8_t part = pkt[3] >> 4, nParts = (uint8_t)((pkt[3] & 0x0F) + 1);
    char hex[2 * 64 + 1];
    for (size_t off = 0; off < len - PART_HDR; off += 64) {
        const size_t n = (len - PART_HDR - off) < 64 ? (len - PART_HDR - off) : 64;
        for (size_t i = 0; i < n; i++)
            snprintf(hex + 2 * i, 3, "%02x", pkt[PART_HDR + off + i]);
        hex[2 * n] = 0;
        LOG_INFO("TELEDIA part from=!%08x msg=%04x p=%u/%u off=%u len=%u hex=%s", (unsigned)from, (unsigned)msg,
                 (unsigned)part, (unsigned)nParts, (unsigned)off, (unsigned)(len - PART_HDR), hex);
    }
}
} // namespace

bool isPart(const meshtastic_MeshPacket &mp)
{
    if (mp.which_payload_variant != meshtastic_MeshPacket_decoded_tag)
        return false;
    const auto &d = mp.decoded;
    if (d.portnum == PORT)
        return true;
    return (d.portnum == meshtastic_PortNum_TEXT_MESSAGE_APP || d.portnum == meshtastic_PortNum_PRIVATE_APP) &&
           d.payload.size > 3 + PART_HDR &&
           (memcmp(d.payload.bytes, "TB:", 3) == 0 || memcmp(d.payload.bytes, "TD:", 3) == 0);
}

void handleRx(const meshtastic_MeshPacket &mp)
{
    const auto &d = mp.decoded;
    if (d.portnum == PORT) {
        if (d.payload.size <= PART_HDR || d.payload.bytes[0] != 'T')
            return;
        s_partsRx++;
        logPart(mp.from, d.payload.bytes, d.payload.size);
        return;
    }
    uint8_t b[PART_HDR + 240];
    b[0] = 'T';
    if (d.payload.bytes[1] == 'B') {
        const size_t n = d.payload.size - 3;
        memcpy(b + 1, d.payload.bytes + 3, n < sizeof(b) - 1 ? n : sizeof(b) - 1);
        s_partsRx++;
        logPart(mp.from, b, 1 + (n < sizeof(b) - 1 ? n : sizeof(b) - 1));
        return;
    }
    const size_t n = b91dec((const char *)d.payload.bytes + 3, d.payload.size - 3, b + 1, sizeof(b) - 1);
    if (n < PART_HDR) {
        LOG_WARN("TELEDIA: text from !%08x not decodable", (unsigned)mp.from);
        return;
    }
    s_partsRx++;
    logPart(mp.from, b, 1 + n);
}
} // namespace teledia
} // namespace nexus

#if NEXUS_ENABLE_TELEDIA
#include "FSCommon.h"
#include "SPILock.h"
#include "SafeFile.h"
#include "airtime.h"
#include "concurrency/LockGuard.h"
#include "gps/RTC.h"
#include "mesh/MeshService.h"
#include "mesh/NodeDB.h"
#include "mesh/Router.h"
#include "mesh/generated/meshtastic/telemetry.pb.h"
#include <Arduino.h>
#include <ErriezCRC32.h>
#include <esp_heap_caps.h>
#include <esp_system.h>
#include <math.h>
#include <ctype.h>
#include <string.h>

namespace meshtastic
{
extern bool getNexusPowerTelemetry(meshtastic_Telemetry *m);
extern bool getNexusEnvironmentTelemetry(meshtastic_Telemetry *m);
} // namespace meshtastic

namespace nexus
{
namespace teledia
{
namespace
{
using codec::MISSING;
using codec::MIN_PER_DAY;
using codec::NSERIES;
constexpr int NDAYS = 8; // 0 = today, 1 = yesterday ... 7: a lost day can be asked for again (ENVIAR <n>)
constexpr size_t PART_DATA = 220; // "TB:" + 3 + 220 = 226 B
constexpr int MAX_PARTS = 16;
constexpr uint32_t PART_GAP_MS = 15000; // between the parts of one send
constexpr uint8_t FLAG_TEMP_SENSOR = 0x01, FLAG_TEMP_CHIP = 0x02;
constexpr const char *CFG_FILE = "/nexus_teledia.bin";
constexpr const char *DATA_FILE = "/nexus_teledia_d.bin";
constexpr uint32_t CFG_MAGIC = 0x4C454454; // "TDEL"
constexpr uint8_t CFG_VERSION = 4; // 2 = four series, 3 = five (read and migrated)
constexpr uint8_t CFG_PRIVATE_PORT = 0x10;
constexpr uint32_t ENERGY_READ_MS = 20000;
constexpr size_t MAX_MSG = 32 * 1024; // the saved file (8 days); a send is at most MAX_PARTS * PART_DATA
const char *const NAMES[NSERIES] = {"TEMP", "INA", "CHUTIL", "AIRTIME", "VOLT", "INA2",
                                    "INA3", "VOLT2", "VOLT3", "MWH1", "MWH2", "MWH3"};
// series that are one INA reading: index -> channel (0-2), voltage?
constexpr int8_t READ_CH[NSERIES] = {-1, 0, -1, -1, 0, 1, 2, 1, 2, -1, -1, -1};
constexpr bool READ_VOLT[NSERIES] = {false, false, false, false, true, false, false, true, true, false, false, false};
constexpr int MWH_FIRST = 9; // series MWH_FIRST + ch = energy of channel ch

struct Day {
    int32_t dayNum = -1;
    int16_t tzMin = 0;
    uint8_t flags = 0;
    int32_t *s[NSERIES] = {}; // [MIN_PER_DAY], MISSING where not sampled
};

struct Cfg {
    uint32_t magic;
    uint8_t version;
    uint8_t sendHour, sendMinute, repeat; // repeat: low nibble 1 = on, 2 = off; CFG_PRIVATE_PORT = send on PRIVATE_APP
    uint16_t interval[NSERIES];           // minutes, 0 = off
    int32_t lastSentDay;
    uint32_t crc32;
};

Day s_days[NDAYS];
bool s_alloc = false;
uint16_t s_iv[NSERIES] = {};
uint8_t s_sendHour = 3, s_sendMinute = 0;
bool s_repeat = true; // the daily send carries the day before as well (in case that send was lost)
bool s_privatePort = false; // send on PRIVATE_APP instead of TEXT_MESSAGE_APP
bool s_noMem = false;       // the day buffers could not be allocated (no PSRAM): nothing is sampled
int32_t s_lastSentDay = -1;
bool s_cfgLoaded = false, s_dataLoaded = false;
int s_lastSaveHour = -1;
uint32_t s_lastTickMs = 0;
int32_t s_slotKey[NSERIES]; // day * 1440 + slot being sampled / last sampled (-1: set in allocDays)
// Energy per channel: mW x s summed since the slot started, and the seconds covered by readings
double s_eAcc[3] = {}, s_eCov[3] = {};
uint32_t s_eLastMs = 0;
// Interval means (ChUtil) and sums (TX airtime)
double s_chuSum = 0;
uint32_t s_chuN = 0;
uint32_t s_txPrev[AirTime::getPeriodsToLog()] = {};
uint32_t s_txPrevHour = 0;
bool s_txPrevValid = false;
uint32_t s_txMsAcc = 0;
uint32_t s_noTime = 0, s_inaFail = 0, s_voltFail = 0, s_partsSent = 0;
// Outgoing parts of the current send
uint8_t *s_out = nullptr;
size_t s_outLen = 0;
uint8_t s_outParts = 0, s_outNext = 0;
uint32_t s_outMsg = 0, s_outNextAt = 0;
char s_lastSend[64] = "never";

int seriesCount(const int32_t *a);

/// "TEMP 60, INA 30, ..." for the series that are on (with counts: today's samples after each, "TEMP 60 (12)")
const char *ivList(char *buf, size_t len, bool counts)
{
    size_t o = 0;
    buf[0] = 0;
    for (int s = 0; s < NSERIES && o + 1 < len; s++) {
        if (!s_iv[s])
            continue;
        int n = snprintf(buf + o, len - o, "%s%s %u", o ? ", " : "", NAMES[s], (unsigned)s_iv[s]);
        if (n > 0)
            o += (size_t)n < len - o ? (size_t)n : len - o - 1;
        if (counts && s_alloc && o + 1 < len) {
            n = snprintf(buf + o, len - o, " (%d)", seriesCount(s_days[0].s[s]));
            if (n > 0)
                o += (size_t)n < len - o ? (size_t)n : len - o - 1;
        }
    }
    if (!o)
        snprintf(buf, len, "all OFF");
    return buf;
}

bool enabled()
{
    for (auto v : s_iv)
        if (v)
            return true;
    return false;
}

bool allocDays()
{
    if (s_alloc)
        return true;
    if (s_noMem)
        return false;
    for (auto &k : s_slotKey)
        k = -1;
    // 8 days x 12 series x 1440 x 4 B = 553 KB: PSRAM only (the XIAO S3 has 8 MB), never the internal heap
    for (auto &d : s_days) {
        for (auto &a : d.s) {
            if (!a)
                a = (int32_t *)heap_caps_malloc(MIN_PER_DAY * sizeof(int32_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            if (!a) {
                LOG_ERROR("TELEDIA: no PSRAM for the day buffers, nothing will be sampled");
                for (auto &fd : s_days)
                    for (auto &fa : fd.s) {
                        free(fa);
                        fa = nullptr;
                    }
                s_noMem = true;
                return false;
            }
            for (int i = 0; i < MIN_PER_DAY; i++)
                a[i] = MISSING;
        }
        d.dayNum = -1;
        d.flags = 0;
    }
    s_alloc = true;
    return true;
}

void clearDay(Day &d, int32_t dayNum, int16_t tzMin)
{
    d.dayNum = dayNum;
    d.tzMin = tzMin;
    d.flags = 0;
    for (auto a : d.s)
        for (int i = 0; i < MIN_PER_DAY; i++)
            a[i] = MISSING;
}

/// Make s_days[0] the day `today`, shifting older days down (what falls out of the 8 days is dropped).
void rollTo(int32_t today, int16_t tzMin)
{
    if (s_days[0].dayNum == today)
        return;
    const int32_t shift = s_days[0].dayNum < 0 ? NDAYS : today - s_days[0].dayNum;
    if (shift <= 0 || shift >= NDAYS) {
        for (int i = 0; i < NDAYS; i++)
            clearDay(s_days[i], today - i, tzMin);
        return;
    }
    for (int i = NDAYS - 1; i >= 0; i--) {
        if (i - shift >= 0) {
            Day &dst = s_days[i], &src = s_days[i - shift];
            dst.dayNum = src.dayNum;
            dst.tzMin = src.tzMin;
            dst.flags = src.flags;
            for (int k = 0; k < NSERIES; k++)
                memcpy(dst.s[k], src.s[k], MIN_PER_DAY * sizeof(int32_t));
        } else {
            clearDay(s_days[i], today - i, tzMin);
        }
    }
}

int seriesCount(const int32_t *a)
{
    int n = 0;
    for (int i = 0; i < MIN_PER_DAY; i++)
        if (a[i] != MISSING)
            n++;
    return n;
}

/// Encode the days whose index in s_days is in [first, first + n); empty days are skipped. 0 = failed.
/// sending = true leaves out the series that are switched off (samples taken before OFF stay only in the saved file)
size_t encodeDays(uint8_t *out, size_t cap, int first, int n, bool sending)
{
    static codec::DayIn in[NDAYS]; // main task only; off the stack (ENVIAR runs on the command stack)
    int k = 0;
    for (int i = first; i < first + n && i < NDAYS; i++) {
        const Day &d = s_days[i];
        in[k].dayNum = d.dayNum;
        in[k].tzMin = d.tzMin;
        in[k].flags = d.flags;
        for (int s = 0; s < NSERIES; s++) {
            in[k].series[s] = (sending && !s_iv[s]) ? nullptr : d.s[s];
            in[k].interval[s] = s_iv[s] ? s_iv[s] : 1;
        }
        k++;
    }
    return codec::encode(in, k, out, cap);
}

void lookupDay(void *, int32_t dayNum, int16_t tzMin, uint8_t flags, int32_t *series[NSERIES])
{
    for (auto &d : s_days)
        if (d.dayNum == dayNum) {
            d.tzMin = tzMin;
            d.flags |= flags;
            for (int s = 0; s < NSERIES; s++)
                series[s] = d.s[s];
            return;
        }
}

uint8_t *allocMsg()
{
    uint8_t *b = (uint8_t *)heap_caps_malloc(MAX_MSG, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    return b ? b : (uint8_t *)malloc(MAX_MSG);
}

// ---- persistence ----
void saveCfg()
{
    Cfg c = {};
    c.magic = CFG_MAGIC;
    c.version = CFG_VERSION;
    c.sendHour = s_sendHour;
    c.sendMinute = s_sendMinute;
    c.repeat = (uint8_t)((s_repeat ? 1 : 2) | (s_privatePort ? CFG_PRIVATE_PORT : 0));
    for (int s = 0; s < NSERIES; s++)
        c.interval[s] = s_iv[s];
    c.lastSentDay = s_lastSentDay;
    c.crc32 = crc32Buffer(&c, sizeof(c) - 4);
    SafeFile f(CFG_FILE, true);
    f.write(reinterpret_cast<const uint8_t *>(&c), sizeof(c));
    const bool ok = f.close();
    char t[160];
    LOG_INFO("TELEDIA: config saved (%s; send %02u:%02u)%s", ivList(t, sizeof(t), false), (unsigned)s_sendHour,
             (unsigned)s_sendMinute, ok ? "" : " (write FAILED)");
}

void loadCfg()
{
    s_cfgLoaded = true;
    Cfg c = {};
    // older layouts: same fields, 4 (589c688 and before) or 5 (to 9cddbd1) intervals
    struct Head {
        uint32_t magic;
        uint8_t version;
        uint8_t sendHour, sendMinute, repeat;
    };
    uint8_t raw[sizeof(Cfg)];
    size_t got = 0;
    {
        concurrency::LockGuard g(spiLock);
        File f = FSCom.open(CFG_FILE, FILE_O_READ);
        if (!f)
            return;
        got = f.read(raw, sizeof(raw));
        f.close();
    }
    for (int nOld = 4; nOld <= 5; nOld++) {
        const size_t oldSize = (sizeof(Head) + 2 * nOld + 3) / 4 * 4 + 8; // intervals, padding, lastSentDay, crc32
        Head h;
        memcpy(&h, raw, sizeof(h));
        if (got != oldSize || h.magic != CFG_MAGIC || h.version != nOld - 2)
            continue;
        uint32_t crc;
        memcpy(&crc, raw + oldSize - 4, 4);
        if (crc != crc32Buffer(raw, oldSize - 4))
            continue;
        c = {};
        c.magic = CFG_MAGIC;
        c.version = CFG_VERSION;
        c.sendHour = h.sendHour;
        c.sendMinute = h.sendMinute;
        c.repeat = h.repeat;
        memcpy(c.interval, raw + sizeof(Head), 2 * nOld);
        memcpy(&c.lastSentDay, raw + oldSize - 8, 4);
        c.crc32 = crc32Buffer(&c, sizeof(c) - 4);
        got = sizeof(c);
        memcpy(raw, &c, sizeof(c));
        break;
    }
    if (got == sizeof(c))
        memcpy(&c, raw, sizeof(c));
    if (got != sizeof(c) || c.magic != CFG_MAGIC || c.version != CFG_VERSION || c.crc32 != crc32Buffer(&c, sizeof(c) - 4)) {
        LOG_WARN("TELEDIA: %s invalid, ignored", CFG_FILE);
        return;
    }
    for (int s = 0; s < NSERIES; s++)
        s_iv[s] = c.interval[s] <= MIN_PER_DAY ? c.interval[s] : 0;
    s_sendHour = c.sendHour % 24;
    s_sendMinute = c.sendMinute % 60;
    s_repeat = (c.repeat & 0x0F) != 2;
    s_privatePort = (c.repeat & CFG_PRIVATE_PORT) != 0;
    s_lastSentDay = c.lastSentDay;
    char t[160];
    LOG_INFO("TELEDIA: loaded (%s; send %02u:%02u)", ivList(t, sizeof(t), false), (unsigned)s_sendHour,
             (unsigned)s_sendMinute);
}

void saveData()
{
    if (!s_alloc)
        return;
    uint8_t *buf = allocMsg();
    if (!buf)
        return;
    const size_t len = encodeDays(buf, MAX_MSG, 0, NDAYS, false);
    if (len) {
        SafeFile f(DATA_FILE, true);
        f.write(buf, len);
        if (!f.close())
            LOG_WARN("TELEDIA: saving %s FAILED", DATA_FILE);
    }
    free(buf);
}

void loadData()
{
    s_dataLoaded = true;
    uint8_t *buf = allocMsg();
    if (!buf)
        return;
    size_t got = 0;
    {
        concurrency::LockGuard g(spiLock);
        File f = FSCom.open(DATA_FILE, FILE_O_READ);
        if (f) {
            got = f.read(buf, MAX_MSG);
            f.close();
        }
    }
    if (got && !codec::decode(buf, got, lookupDay, nullptr))
        LOG_WARN("TELEDIA: %s invalid, ignored", DATA_FILE);
    else if (got)
        LOG_INFO("TELEDIA: %u B of samples loaded", (unsigned)got);
    free(buf);
}

// ---- sampling ----
bool readTemp(int32_t &v, uint8_t &flag)
{
    meshtastic_Telemetry m = meshtastic_Telemetry_init_zero;
    if (meshtastic::getNexusEnvironmentTelemetry(&m) && m.which_variant == meshtastic_Telemetry_environment_metrics_tag &&
        m.variant.environment_metrics.has_temperature && isfinite(m.variant.environment_metrics.temperature)) {
        v = (int32_t)lroundf(m.variant.environment_metrics.temperature * 10.0f);
        flag = FLAG_TEMP_SENSOR;
        return true;
    }
    const float t = temperatureRead();
    if (!isfinite(t))
        return false;
    v = (int32_t)lroundf(t * 10.0f);
    flag = FLAG_TEMP_CHIP;
    return true;
}

/// INA channel ch (0-2): current in 0.1 mA or voltage in mV
bool readCh(int ch, bool volt, int32_t &v)
{
    meshtastic_Telemetry m = meshtastic_Telemetry_init_zero;
    if (!meshtastic::getNexusPowerTelemetry(&m) || m.which_variant != meshtastic_Telemetry_power_metrics_tag)
        return false;
    const auto &p = m.variant.power_metrics;
    const bool has[3][2] = {{p.has_ch1_current, p.has_ch1_voltage},
                            {p.has_ch2_current, p.has_ch2_voltage},
                            {p.has_ch3_current, p.has_ch3_voltage}};
    const float val[3][2] = {{p.ch1_current, p.ch1_voltage}, {p.ch2_current, p.ch2_voltage}, {p.ch3_current, p.ch3_voltage}};
    if (!has[ch][volt] || !isfinite(val[ch][volt]))
        return false;
    v = (int32_t)lroundf(val[ch][volt] * (volt ? 1000.0f : 10.0f));
    return true;
}

/// Energy: every ENERGY_READ_MS, add V x I x the time since the last reading (at most 60 s) for each channel in use
void energyTick()
{
    bool on[3] = {s_iv[MWH_FIRST] != 0, s_iv[MWH_FIRST + 1] != 0, s_iv[MWH_FIRST + 2] != 0};
    if (!on[0] && !on[1] && !on[2]) {
        s_eLastMs = 0;
        return;
    }
    const uint32_t now = millis();
    if (s_eLastMs && now - s_eLastMs < ENERGY_READ_MS)
        return;
    const double dt = s_eLastMs ? fmin((now - s_eLastMs) / 1000.0, 60.0) : 0;
    s_eLastMs = now ? now : 1;
    if (dt <= 0)
        return;
    meshtastic_Telemetry m = meshtastic_Telemetry_init_zero;
    if (!meshtastic::getNexusPowerTelemetry(&m) || m.which_variant != meshtastic_Telemetry_power_metrics_tag) {
        s_inaFail++;
        return;
    }
    const auto &p = m.variant.power_metrics;
    const bool has[3] = {p.has_ch1_current && p.has_ch1_voltage, p.has_ch2_current && p.has_ch2_voltage,
                         p.has_ch3_current && p.has_ch3_voltage};
    const float mw[3] = {p.ch1_current * p.ch1_voltage, p.ch2_current * p.ch2_voltage, p.ch3_current * p.ch3_voltage};
    for (int ch = 0; ch < 3; ch++)
        if (on[ch] && has[ch] && isfinite(mw[ch])) {
            s_eAcc[ch] += mw[ch] * dt;
            s_eCov[ch] += dt;
        }
}

/// TX milliseconds logged since the last call (AirTime keeps hourly buckets that rotate)
uint32_t txMsSinceLast()
{
    if (!airTime)
        return 0;
    uint32_t cur[AirTime::getPeriodsToLog()] = {};
    if (!airTime->airtimeReport(TX_LOG, cur, AirTime::getPeriodsToLog()))
        return 0;
    const uint32_t hour = airTime->getSecondsSinceBoot() / AirTime::getSecondsPerPeriod();
    uint64_t sumCur = 0, sumPrev = 0;
    for (uint32_t c : cur)
        sumCur += c;
    for (uint32_t c : s_txPrev)
        sumPrev += c;
    uint32_t d = 0;
    if (s_txPrevValid) {
        // a rotation drops the oldest bucket from the sum: take it out of the previous sum as well
        if (hour != s_txPrevHour)
            sumPrev -= s_txPrev[AirTime::getPeriodsToLog() - 1];
        d = sumCur > sumPrev ? (uint32_t)(sumCur - sumPrev) : 0;
    }
    memcpy(s_txPrev, cur, sizeof(cur));
    s_txPrevHour = hour;
    s_txPrevValid = true;
    return d;
}

/// Every tick: feed the interval means; at a new slot, store the finished one.
void sample(Day &today, int32_t dayNum, int minute)
{
    // interval accumulators run all the time (cheap), whatever the interval
    if (airTime) {
        s_chuSum += airTime->channelUtilizationPercent();
        s_chuN++;
    }
    s_txMsAcc += txMsSinceLast();
    energyTick();

    for (int s = 0; s < NSERIES; s++) {
        const uint16_t iv = s_iv[s];
        if (!iv)
            continue;
        const int slot = minute - minute % iv;
        const int32_t key = dayNum * MIN_PER_DAY + slot;
        if (key == s_slotKey[s])
            continue;
        const int32_t prevKey = s_slotKey[s];
        s_slotKey[s] = key;
        int32_t v;
        if (s == 0) {
            uint8_t flag;
            if (today.s[0][slot] == MISSING && readTemp(v, flag)) {
                today.s[0][slot] = v;
                today.flags |= flag;
            }
        } else if (READ_CH[s] >= 0) {
            if (today.s[s][slot] == MISSING) {
                if (readCh(READ_CH[s], READ_VOLT[s], v))
                    today.s[s][slot] = v;
                else
                    (READ_VOLT[s] ? s_voltFail : s_inaFail)++;
            }
        } else {
            // interval means: stored at the slot that just ended (only a whole interval: not the one cut by a boot)
            if (prevKey >= 0) {
                const int32_t pDay = prevKey / MIN_PER_DAY, pSlot = prevKey % MIN_PER_DAY;
                Day *pd = nullptr;
                for (auto &d : s_days)
                    if (d.dayNum == pDay)
                        pd = &d;
                if (pd && s == 2 && s_chuN)
                    pd->s[2][pSlot] = (int32_t)lround(s_chuSum / s_chuN / 2.0) * 20; // 2 % steps: the rest is noise
                if (pd && s == 3)
                    pd->s[3][pSlot] = // 0.01 % units rounded to 0.1 % of the interval (the codec sends 0.1 % steps)
                        (int32_t)(((uint64_t)s_txMsAcc * 1000ULL + (uint64_t)iv * 30000ULL) / ((uint64_t)iv * 60000ULL)) * 10;
                if (pd && s >= MWH_FIRST && s_eCov[s - MWH_FIRST] * 2 >= iv * 60.0) // mW s -> mWh, scaled to the interval
                    pd->s[s][pSlot] = (int32_t)lround(s_eAcc[s - MWH_FIRST] / 3600.0 * (iv * 60.0) / s_eCov[s - MWH_FIRST]);
            }
            if (s == 2) {
                s_chuSum = 0;
                s_chuN = 0;
            } else if (s == 3) {
                s_txMsAcc = 0;
            } else {
                s_eAcc[s - MWH_FIRST] = 0;
                s_eCov[s - MWH_FIRST] = 0;
            }
        }
    }
}

// ---- sending ----
// Days still to send, one message each (a whole day fits in one text message with the usual intervals)
int s_queue[NDAYS], s_queueN = 0, s_queuePos = 0;
const char *s_queueWhy = "";

/// Encode the next queued day that has samples and make it the current message. False when the queue is done.
bool nextMessage()
{
    if (s_out) {
        free(s_out);
        s_out = nullptr;
    }
    while (s_queuePos < s_queueN) {
        const int idx = s_queue[s_queuePos++];
        uint8_t *buf = allocMsg();
        if (!buf)
            return false;
        const size_t len = encodeDays(buf, MAX_MSG, idx, 1, true);
        if (!len || (buf[0] >> 4) == 0) {
            free(buf);
            continue;
        }
        const size_t parts = (len + PART_DATA - 1) / PART_DATA;
        if (parts > (size_t)MAX_PARTS) {
            free(buf);
            continue;
        }
        s_out = buf;
        s_outLen = len;
        s_outParts = (uint8_t)parts;
        s_outNext = 0;
        s_outMsg = esp_random() & 0xFFFF;
        snprintf(s_lastSend, sizeof(s_lastSend), "%s: day -%d, %u B, %u message%s", s_queueWhy, idx, (unsigned)len,
                 (unsigned)parts, parts > 1 ? "s" : "");
        LOG_INFO("TELEDIA send (%s): day -%d, %u B in %u parts, msg %04x", s_queueWhy, idx, (unsigned)len,
                 (unsigned)parts, (unsigned)s_outMsg);
        return true;
    }
    return false;
}

/// Queue days [first, first+n) for sending, one message each. False if none has samples.
bool startSend(int first, int n, const char *why)
{
    s_queueN = s_queuePos = 0;
    s_queueWhy = why;
    for (int i = first; i < first + n && i < NDAYS; i++)
        s_queue[s_queueN++] = i;
    s_outNextAt = millis();
    if (!nextMessage()) {
        snprintf(s_lastSend, sizeof(s_lastSend), "%s: no data", why);
        return false;
    }
    return true;
}

void sendLoop(int channel)
{
    if (!s_out || (int32_t)(millis() - s_outNextAt) < 0)
        return;
    if (channel < 0 || !router || !service) {
        if (channel < 0)
            LOG_WARN("TELEDIA: no Nexus channel, send dropped");
        free(s_out);
        s_out = nullptr;
        return;
    }
    if (s_outNext >= s_outParts) {
        nextMessage(); // the next queued day, PART_GAP_MS after the last part
        return;
    }
    meshtastic_MeshPacket *p = router->allocForSending();
    if (!p) {
        s_outNextAt = millis() + 2000;
        return;
    }
    const size_t off = (size_t)s_outNext * PART_DATA;
    const size_t n = (s_outLen - off) < PART_DATA ? (s_outLen - off) : PART_DATA;
    uint8_t b[PART_HDR + PART_DATA];
    b[0] = 'T';
    b[1] = s_outMsg & 0xFF;
    b[2] = (s_outMsg >> 8) & 0xFF;
    b[3] = (uint8_t)(s_outNext << 4 | (s_outParts - 1));
    memcpy(b + PART_HDR, s_out + off, n);
    memcpy(p->decoded.payload.bytes, "TB:", 3);
    memcpy(p->decoded.payload.bytes + 3, b + 1, PART_HDR - 1 + n);
    p->decoded.payload.size = 3 + PART_HDR - 1 + n;
    p->decoded.portnum = s_privatePort ? meshtastic_PortNum_PRIVATE_APP : meshtastic_PortNum_TEXT_MESSAGE_APP;
    p->to = 0xFFFFFFFF;
    p->channel = (uint8_t)channel;
    p->hop_limit = config.lora.hop_limit;
    p->want_ack = false;
    p->priority = meshtastic_MeshPacket_Priority_BACKGROUND;
    logPart(nodeDB->getNodeNum(), b, PART_HDR + n); // our own copy for the PC (if we have syslog)
    service->sendToMesh(p);
    s_partsSent++;
    s_outNext++;
    s_outNextAt = millis() + PART_GAP_MS;
}

int scheduleMinute()
{
    const int off = (int)(nodeDB->getNodeNum() % 20); // nodes sending at the same hour do not all go at once
    return (s_sendHour * 60 + s_sendMinute + off) % MIN_PER_DAY;
}

} // namespace

void tick(int channel)
{
    if (!s_cfgLoaded)
        loadCfg();
    sendLoop(channel);
    const uint32_t nowMs = millis();
    if (nowMs - s_lastTickMs < 2000)
        return;
    s_lastTickMs = nowMs;
    if (!enabled() || !allocDays())
        return;
    const uint32_t lt = getValidTime(RTCQualityFromNet, true);
    if (!lt) {
        s_noTime++;
        return;
    }
    const uint32_t utc = getValidTime(RTCQualityFromNet, false);
    const int16_t tzMin = (int16_t)(((int32_t)lt - (int32_t)utc) / 60);
    const int32_t today = (int32_t)(lt / 86400);
    const int minute = (int)((lt / 60) % MIN_PER_DAY);
    rollTo(today, tzMin);
    if (!s_dataLoaded)
        loadData();
    sample(s_days[0], today, minute);

    const int hour = minute / 60;
    if (hour != s_lastSaveHour) {
        if (s_lastSaveHour >= 0)
            saveData();
        s_lastSaveHour = hour;
    }
    if (s_lastSentDay != today && minute >= scheduleMinute()) {
        s_lastSentDay = today;
        saveCfg();
        saveData();
        startSend(1, s_repeat ? 2 : 1, "daily"); // yesterday (and the day before, REPITE ON)
    }
}

/// `args` starts with the word `a` or `b` (then a space or the end): returns what follows it, else null
static const char *afterWord(const char *args, const char *a, const char *b)
{
    for (const char *w : {a, b}) {
        const size_t n = strlen(w);
        if (strncasecmp(args, w, n) == 0 && (args[n] == ' ' || args[n] == 0)) {
            args += n;
            while (*args == ' ')
                args++;
            return args;
        }
    }
    return nullptr;
}

void command(const char *args, char *reply, size_t replyLen)
{
    while (*args == ' ')
        args++;
    if (!s_cfgLoaded)
        loadCfg();
    if (!*args) {
        const uint32_t lt = getValidTime(RTCQualityFromNet, true);
        const int sm = scheduleMinute();
        const char *src = s_noMem                                   ? "; NO PSRAM, cannot sample"
                          : !s_alloc                                ? ""
                          : (s_days[0].flags & FLAG_TEMP_SENSOR)    ? "; temperature from the sensor"
                          : (s_days[0].flags & FLAG_TEMP_CHIP)      ? "; temperature from the chip"
                                                                    : "";
        char list[200];
        snprintf(reply, replyLen,
                 "JT TELEDIA %s: %s (min; today's samples in brackets)%s; send %02d:%02d%s, port %s; clock %s; last send %s; "
                 "parts tx %lu rx %lu",
                 enabled() ? "ON" : "OFF", ivList(list, sizeof(list), true), src, sm / 60, sm % 60,
                 s_repeat ? " (+day before)" : "", s_privatePort ? "PRIVATE" : "TEXT", lt ? "OK" : "NOT SET", s_lastSend,
                 (unsigned long)s_partsSent, (unsigned long)s_partsRx);
        return;
    }
    const char *v;
    if ((v = afterWord(args, "ENVIAR", "SEND"))) {
        if (!s_alloc || !enabled()) {
            snprintf(reply, replyLen, "JT TELEDIA: off, nothing to send");
            return;
        }
        // SEND = today so far + yesterday; SEND <n> = only the day n days ago (0 = today ... 7)
        const int back = *v ? atoi(v) : -1;
        if (*v && (back < 0 || back >= NDAYS || !isdigit((unsigned char)*v))) {
            snprintf(reply, replyLen, "JT TELEDIA SEND [n]: n = days back, 0-%d", NDAYS - 1);
            return;
        }
        saveData();
        const bool ok = back >= 0 ? startSend(back, 1, "manual") : startSend(0, 2, "manual");
        snprintf(reply, replyLen, "JT TELEDIA SEND: %s%s", s_lastSend, ok ? " (one message every 15 s)" : "");
        return;
    }
    if (afterWord(args, "BORRAR", "CLEAR")) {
        if (s_alloc)
            for (auto &dd : s_days)
                clearDay(dd, dd.dayNum, dd.tzMin);
        {
            concurrency::LockGuard g(spiLock);
            FSCom.remove(DATA_FILE);
        }
        snprintf(reply, replyLen, "JT TELEDIA: samples cleared");
        return;
    }
    if ((v = afterWord(args, "HORA", "TIME"))) {
        int h = -1, m = 0;
        if (sscanf(v, "%d:%d", &h, &m) < 1 || h < 0 || h > 23 || m < 0 || m > 59) {
            snprintf(reply, replyLen, "JT TELEDIA TIME hh:mm (local time; each node sends 0-19 min later, by its number)");
            return;
        }
        s_sendHour = (uint8_t)h;
        s_sendMinute = (uint8_t)m;
        saveCfg();
        const int sm = scheduleMinute();
        snprintf(reply, replyLen, "JT TELEDIA: daily send at %02d:%02d (this node %02d:%02d), saved", h, m, sm / 60, sm % 60);
        return;
    }
    if ((v = afterWord(args, "REPITE", "REPEAT"))) {
        if (strcasecmp(v, "ON") == 0 || strcasecmp(v, "OFF") == 0) {
            s_repeat = strcasecmp(v, "ON") == 0;
            saveCfg();
        }
        snprintf(reply, replyLen, "JT TELEDIA REPEAT %s: the daily send carries %s", s_repeat ? "ON" : "OFF",
                 s_repeat ? "yesterday and the day before" : "only yesterday");
        return;
    }
    if ((v = afterWord(args, "PUERTO", "PORT"))) {
        const bool priv = strcasecmp(v, "PRIVATE") == 0 || strcasecmp(v, "PRIVADO") == 0;
        if (priv || strcasecmp(v, "TEXT") == 0 || strcasecmp(v, "TEXTO") == 0) {
            s_privatePort = priv;
            saveCfg();
        }
        snprintf(reply, replyLen, "JT TELEDIA PORT %s: sent on %s (TEXT|PRIVATE; both are received)",
                 s_privatePort ? "PRIVATE" : "TEXT", s_privatePort ? "PRIVATE_APP" : "TEXT_MESSAGE_APP as \"TB:\" texts");
        return;
    }
    if (strcasecmp(args, "OFF") == 0) {
        for (auto &iv : s_iv)
            iv = 0;
        saveCfg();
        snprintf(reply, replyLen, "JT TELEDIA OFF (saved; the stored samples are kept)");
        return;
    }
    // <series> <min|OFF> pairs, any order (NAMES)
    char buf[96];
    strncpy(buf, args, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = 0;
    uint16_t nv[NSERIES];
    memcpy(nv, s_iv, sizeof(nv));
    bool any = false, bad = false;
    char *save = nullptr;
    for (char *tok = strtok_r(buf, " ", &save); tok; tok = strtok_r(nullptr, " ", &save)) {
        int idx = -1;
        for (int s = 0; s < NSERIES; s++)
            if (strcasecmp(tok, NAMES[s]) == 0)
                idx = s;
        char *val = idx >= 0 ? strtok_r(nullptr, " ", &save) : nullptr;
        if (!val) {
            bad = true;
            break;
        }
        if (strcasecmp(val, "OFF") == 0) {
            nv[idx] = 0;
        } else {
            const long n = strtol(val, nullptr, 10);
            if (n < 1 || n > MIN_PER_DAY) {
                bad = true;
                break;
            }
            nv[idx] = (uint16_t)n;
        }
        any = true;
    }
    if (bad || !any) {
        snprintf(reply, replyLen,
                 "JT TELEDIA [TEMP|INA|VOLT|CHUTIL|AIRTIME|INA2|INA3|VOLT2|VOLT3|MWH1|MWH2|MWH3 <min|OFF>]... | TIME hh:mm | "
                 "REPEAT ON|OFF | PORT TEXT|PRIVATE | OFF | SEND [n] | CLEAR (INA2/3, VOLT2/3, MWH2/3 need INA 3)");
        return;
    }
    memcpy(s_iv, nv, sizeof(nv));
    saveCfg();
    char list[200];
    snprintf(reply, replyLen, "JT TELEDIA: %s (min, saved)", ivList(list, sizeof(list), false));
}
} // namespace teledia
} // namespace nexus
#endif