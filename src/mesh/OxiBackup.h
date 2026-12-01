// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

// The Oxi Backup: a node's identity and settings in one fixed-layout record, kept in its own 4 KiB flash page
// outside LittleFS (nRF52840: 0xEC000), so they survive a filesystem that breaks. Byte for byte the OxiMesh format
// (oximesh-store oxi_backup.rs, OXBK v1): a page written by either firmware restores on the other.
//
// | Section  | Content                                                     | Bytes |
// |----------|-------------------------------------------------------------|------:|
// | header   | magic OXBK, version, flags, payload length, sequence, CRC   |    16 |
// | identity | node number, public key, private key, admin keys (<= 3)     |   165 |
// | owner    | long name, short name, licensed, role, rebroadcast mode     |    48 |
// | LoRa     | every LoRaConfig field                                      |    38 |
// | security | managed/serial/debug/admin-channel bits, signature policy   |     2 |
// | channels | count, then 8 x 56-byte records                             |   449 |
// | bonds    | length, then the BLE bond file as is (<= 276)               |   278 |
// | Nexus    | length, then the Nexus vault file as is                     | 2 + n |
// | Oxi      | length, then the Oxi vault file as is                       | 2 + n |
//
// All little-endian. The vaults fill the rest of the page, Nexus first; one that does not fit is left out and flagged
// in the header, never cut. The CRC-32 (IEEE) covers the payload after the header.

#include "mesh/generated/meshtastic/channel.pb.h"
#include "mesh/generated/meshtastic/config.pb.h"
#include "mesh/generated/meshtastic/deviceonly.pb.h"
#include "mesh/generated/meshtastic/mesh.pb.h"
#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace oxibackup
{

constexpr size_t PAGE_LEN = 4096;
constexpr uint8_t VERSION = 1;
constexpr size_t HEADER_LEN = 16;
constexpr size_t BONDS_MAX = 276;
constexpr size_t FIXED_LEN = 980;
constexpr size_t VAULT_SPACE = PAGE_LEN - HEADER_LEN - FIXED_LEN - 4;
constexpr size_t NEXUS_MAX = VAULT_SPACE;
constexpr size_t OXI_MAX = 512;

constexpr uint8_t FLAG_NEXUS_LEFT_OUT = 1;
constexpr uint8_t FLAG_OXI_LEFT_OUT = 2;
constexpr uint8_t FLAG_BONDS_LEFT_OUT = 4;
constexpr uint8_t FLAG_FIELDS_DEFAULTED = 8;

constexpr uint8_t UNKNOWN = 0xFF; // an enum value that did not fit its byte
constexpr size_t CHANNELS = 8;
constexpr size_t CHANNEL_RECORD = 56;
constexpr size_t ADMIN_KEYS = 3;

enum class Error : uint8_t {
    None,
    NoBackup, // no OXBK magic: erased, or something else lives there
    Version,  // a version this firmware does not read
    Length,   // the payload length does not fit the page or its sections
    Crc,      // the record is damaged
    Corrupt,  // a count, length or name is out of range
    TooLarge, // a value does not fit its field when writing
};

inline const char *errorName(Error e)
{
    switch (e) {
    case Error::None:
        return "ok";
    case Error::NoBackup:
        return "none";
    case Error::Version:
        return "unknown version";
    case Error::Length:
        return "bad length";
    case Error::Crc:
        return "CRC mismatch";
    case Error::Corrupt:
        return "corrupt";
    case Error::TooLarge:
        return "too large";
    }
    return "?";
}

/// The settings in a backup. The vaults and bonds are views: into the source buffers when encoding, into the page
/// when decoded (the page must outlive the Backup).
struct Backup {
    uint32_t sequence = 0;
    uint32_t nodeNum = 0;
    meshtastic_User owner = meshtastic_User_init_zero;                             // names, licensed, role, public key
    meshtastic_Config_LoRaConfig lora = meshtastic_Config_LoRaConfig_init_zero;     // every field
    meshtastic_Config_SecurityConfig security = meshtastic_Config_SecurityConfig_init_zero; // keys and flags
    meshtastic_Config_DeviceConfig device = meshtastic_Config_DeviceConfig_init_zero;   // role, rebroadcast mode
    meshtastic_ChannelFile channels = meshtastic_ChannelFile_init_zero;
    const uint8_t *bonds = nullptr;
    size_t bondsLen = 0;
    const uint8_t *nexusVault = nullptr;
    size_t nexusLen = 0;
    const uint8_t *oxiVault = nullptr;
    size_t oxiLen = 0;
    bool nexusLeftOut = false;
    bool oxiLeftOut = false;
    bool bondsLeftOut = false;
    bool fieldsDefaulted = false;
    uint8_t versionRead = 0; // with Error::Version: the version found
    size_t bytes = 0;        // decoded: bytes the record uses in the page (header + payload)

    /// Whether the node number is the CRC-32 of the public key, as 2.8 derives it. False with no public key.
    bool nodeMatchesKey() const;
    /// The Nexus vault's version when it carries the JenT magic, else 0
    uint32_t nexusVaultVersion() const
    {
        if (nexusLen < 8 || memcmp(nexusVault, "JenT", 4) != 0)
            return 0;
        return (uint32_t)nexusVault[4] | (uint32_t)nexusVault[5] << 8 | (uint32_t)nexusVault[6] << 16 |
               (uint32_t)nexusVault[7] << 24;
    }
};

inline uint32_t crc32Update(uint32_t crc, const uint8_t *data, size_t size)
{
    for (size_t i = 0; i < size; ++i) {
        crc ^= data[i];
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return crc;
}
inline uint32_t crc32(const uint8_t *data, size_t size)
{
    return ~crc32Update(UINT32_MAX, data, size);
}

inline bool Backup::nodeMatchesKey() const
{
    return security.public_key.size == 32 && crc32(security.public_key.bytes, 32) == nodeNum;
}

namespace detail
{

/// Writes the payload through `sink.write(offset, data, len)` (offsets from the page start), keeping the running CRC.
/// The page is expected erased (0xFF); only written bytes change.
template <typename Sink> struct Writer {
    Sink &sink;
    size_t at = 0; // payload offset
    uint32_t crc = UINT32_MAX;
    bool defaulted = false;
    bool ok = true;

    explicit Writer(Sink &s) : sink(s) {}

    void bytes(const void *data, size_t len)
    {
        if (!ok)
            return;
        if (HEADER_LEN + at + len > PAGE_LEN) {
            ok = false;
            return;
        }
        if (len) {
            sink.write(HEADER_LEN + at, static_cast<const uint8_t *>(data), len);
            crc = crc32Update(crc, static_cast<const uint8_t *>(data), len);
        }
        at += len;
    }
    /// `data` zero-padded to `len`; longer data is an error, never cut
    void fixed(const void *data, size_t dataLen, size_t len)
    {
        if (dataLen > len) {
            ok = false;
            return;
        }
        bytes(data, dataLen);
        static const uint8_t zeros[32] = {};
        for (size_t left = len - dataLen; left > 0 && ok;) {
            const size_t n = left < sizeof(zeros) ? left : sizeof(zeros);
            bytes(zeros, n);
            left -= n;
        }
    }
    void u8(uint8_t v) { bytes(&v, 1); }
    void u16(uint16_t v)
    {
        const uint8_t b[2] = {(uint8_t)v, (uint8_t)(v >> 8)};
        bytes(b, 2);
    }
    void u32(uint32_t v)
    {
        const uint8_t b[4] = {(uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24)};
        bytes(b, 4);
    }
    void f32(float v)
    {
        uint32_t bits;
        memcpy(&bits, &v, 4);
        u32(bits);
    }
    /// An enum value; one that does not fit a byte (or is 0xFF) is written as UNKNOWN and flagged
    void enumU8(int32_t v)
    {
        if (v >= 0 && v < UNKNOWN) {
            u8((uint8_t)v);
        } else {
            defaulted = true;
            u8(UNKNOWN);
        }
    }
    void text(const char *s, size_t field) { fixed(s, strnlen(s, field), field); }
};

struct Reader {
    const uint8_t *buf;
    size_t len;
    size_t at = 0;
    bool ok = true;

    const uint8_t *take(size_t n)
    {
        if (!ok || at + n > len) {
            ok = false;
            return nullptr;
        }
        const uint8_t *p = buf + at;
        at += n;
        return p;
    }
    uint8_t u8()
    {
        const uint8_t *p = take(1);
        return p ? p[0] : 0;
    }
    uint16_t u16()
    {
        const uint8_t *p = take(2);
        return p ? (uint16_t)(p[0] | p[1] << 8) : 0;
    }
    uint32_t u32()
    {
        const uint8_t *p = take(4);
        return p ? (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24 : 0;
    }
    float f32()
    {
        const uint32_t bits = u32();
        float v;
        memcpy(&v, &bits, 4);
        return v;
    }
};

/// A stored enum byte; UNKNOWN (did not fit when written) reads as the default, 0
inline int32_t enumValue(uint8_t b)
{
    return b == UNKNOWN ? 0 : b;
}

inline bool allZero(const uint8_t *p, size_t n)
{
    for (size_t i = 0; i < n; i++)
        if (p[i])
            return false;
    return true;
}

/// Strict UTF-8 check, as the OxiMesh decoder requires for names
inline bool validUtf8(const uint8_t *s, size_t n)
{
    for (size_t i = 0; i < n;) {
        const uint8_t c = s[i];
        size_t extra;
        uint32_t cp;
        if (c < 0x80) {
            i++;
            continue;
        } else if ((c & 0xE0) == 0xC0) {
            extra = 1;
            cp = c & 0x1F;
        } else if ((c & 0xF0) == 0xE0) {
            extra = 2;
            cp = c & 0x0F;
        } else if ((c & 0xF8) == 0xF0) {
            extra = 3;
            cp = c & 0x07;
        } else {
            return false;
        }
        if (i + extra >= n)
            return false;
        for (size_t k = 1; k <= extra; k++) {
            if ((s[i + k] & 0xC0) != 0x80)
                return false;
            cp = cp << 6 | (s[i + k] & 0x3F);
        }
        if ((extra == 1 && cp < 0x80) || (extra == 2 && cp < 0x800) || (extra == 3 && cp < 0x10000) || cp > 0x10FFFF ||
            (cp >= 0xD800 && cp <= 0xDFFF))
            return false;
        i += extra + 1;
    }
    return true;
}

/// A NUL-padded text field into `out` (capacity `cap`, NUL-terminated). Invalid UTF-8 is corrupt. Text with no room
/// for the terminator (OxiMesh keeps 12-byte channel names, C++ 11) is cut to cap - 1 bytes on a character boundary.
inline bool text(const uint8_t *field, size_t fieldLen, char *out, size_t cap)
{
    size_t end = 0;
    while (end < fieldLen && field[end])
        end++;
    if (!validUtf8(field, end))
        return false;
    if (end >= cap) {
        end = cap - 1;
        while (end > 0 && (field[end] & 0xC0) == 0x80) // field[end] is the first byte dropped
            end--;
    }
    memcpy(out, field, end);
    out[end] = '\0';
    return true;
}

} // namespace detail

/// Writes `b` as a record through `sink`; returns the bytes used (header + payload) or 0 with `*err` set. Bonds or a
/// vault longer than their limit, or a vault that does not fit what is left of the page, are left out and flagged.
template <typename Sink> size_t encode(const Backup &b, Sink &sink, Error *err = nullptr)
{
    using namespace detail;
    Writer<Sink> w(sink);
    // Identity.
    w.u32(b.nodeNum);
    w.fixed(b.security.public_key.bytes, b.security.public_key.size, 32);
    w.fixed(b.security.private_key.bytes, b.security.private_key.size, 32);
    if (b.security.admin_key_count > 255) {
        if (err)
            *err = Error::TooLarge;
        return 0;
    }
    w.u8((uint8_t)b.security.admin_key_count);
    for (size_t slot = 0; slot < ADMIN_KEYS; slot++) {
        if (slot < b.security.admin_key_count)
            w.fixed(b.security.admin_key[slot].bytes, b.security.admin_key[slot].size, 32);
        else
            w.fixed(nullptr, 0, 32);
    }
    // Owner.
    w.text(b.owner.long_name, sizeof(b.owner.long_name));
    w.text(b.owner.short_name, sizeof(b.owner.short_name));
    w.u8(b.owner.is_licensed ? 1 : 0);
    w.enumU8(b.device.role);
    w.enumU8(b.device.rebroadcast_mode);
    // LoRa.
    const meshtastic_Config_LoRaConfig &l = b.lora;
    w.u8(l.use_preset ? 1 : 0);
    w.enumU8(l.modem_preset);
    w.u16(l.bandwidth);
    w.u8(l.spread_factor <= 255 ? (uint8_t)l.spread_factor : 0);
    w.u8(l.coding_rate);
    w.f32(l.frequency_offset);
    w.enumU8(l.region);
    w.u8(l.hop_limit <= 255 ? (uint8_t)l.hop_limit : 7);
    w.u8(l.tx_enabled ? 1 : 0);
    w.u8((uint8_t)l.tx_power);
    w.u16(l.channel_num);
    w.u8(l.override_duty_cycle ? 1 : 0);
    w.f32(l.override_frequency);
    w.u8(l.pa_fan_disabled ? 1 : 0);
    w.u8(l.ignore_mqtt ? 1 : 0);
    w.u8(l.config_ok_to_mqtt ? 1 : 0);
    w.enumU8(l.fem_lna_mode);
    w.u8((uint8_t)l.ignore_incoming_count);
    for (size_t slot = 0; slot < 3; slot++)
        w.u32(slot < l.ignore_incoming_count ? l.ignore_incoming[slot] : 0);
    // Security flags.
    const meshtastic_Config_SecurityConfig &s = b.security;
    w.u8((s.is_managed ? 1 : 0) | (s.serial_enabled ? 2 : 0) | (s.debug_log_api_enabled ? 4 : 0) |
         (s.admin_channel_enabled ? 8 : 0));
    w.enumU8(s.packet_signature_policy);
    // Channels.
    w.u8((uint8_t)b.channels.channels_count);
    for (size_t slot = 0; slot < CHANNELS; slot++) {
        if (slot < b.channels.channels_count) {
            const meshtastic_Channel &c = b.channels.channels[slot];
            const meshtastic_ChannelSettings &cs = c.settings; // zeroed when !has_settings
            w.u8((uint8_t)c.index);
            w.enumU8(c.role);
            w.u8((uint8_t)cs.psk.size);
            w.fixed(cs.psk.bytes, cs.psk.size, 32);
            w.text(cs.name, sizeof(cs.name));
            w.u32(cs.id);
            const bool hasModule = c.has_settings && cs.has_module_settings;
            w.u8((cs.uplink_enabled ? 1 : 0) | (cs.downlink_enabled ? 2 : 0) | (cs.use_aead ? 4 : 0) |
                 (hasModule && cs.module_settings.is_muted ? 8 : 0) | (hasModule ? 16 : 0));
            w.u32(hasModule ? cs.module_settings.position_precision : 0);
        } else {
            w.fixed(nullptr, 0, CHANNEL_RECORD);
        }
    }
    // Bonds.
    const bool bondsLeftOut = b.bondsLeftOut || b.bondsLen > BONDS_MAX;
    const size_t bondsLen = bondsLeftOut ? 0 : b.bondsLen;
    w.u16((uint16_t)bondsLen);
    w.fixed(b.bonds, bondsLen, BONDS_MAX);
    if (w.ok && w.at != FIXED_LEN)
        w.ok = false;
    // The vaults fill what is left, Nexus first.
    uint8_t flags = bondsLeftOut ? FLAG_BONDS_LEFT_OUT : 0;
    auto room = [&w]() { return PAGE_LEN - HEADER_LEN - w.at; };
    const bool nexusTooLarge = b.nexusLeftOut || b.nexusLen > NEXUS_MAX;
    if (!nexusTooLarge && b.nexusLen + 4 <= room()) {
        w.u16((uint16_t)b.nexusLen);
        w.bytes(b.nexusVault, b.nexusLen);
    } else {
        flags |= FLAG_NEXUS_LEFT_OUT;
        w.u16(0);
    }
    const bool oxiTooLarge = b.oxiLeftOut || b.oxiLen > OXI_MAX;
    if (!oxiTooLarge && b.oxiLen + 2 <= room()) {
        w.u16((uint16_t)b.oxiLen);
        w.bytes(b.oxiVault, b.oxiLen);
    } else {
        flags |= FLAG_OXI_LEFT_OUT;
        w.u16(0);
    }
    if (!w.ok) {
        if (err)
            *err = Error::TooLarge;
        return 0;
    }
    if (w.defaulted)
        flags |= FLAG_FIELDS_DEFAULTED;
    const uint32_t crc = ~w.crc;
    const uint8_t header[HEADER_LEN] = {'O',
                                        'X',
                                        'B',
                                        'K',
                                        VERSION,
                                        flags,
                                        (uint8_t)w.at,
                                        (uint8_t)(w.at >> 8),
                                        (uint8_t)b.sequence,
                                        (uint8_t)(b.sequence >> 8),
                                        (uint8_t)(b.sequence >> 16),
                                        (uint8_t)(b.sequence >> 24),
                                        (uint8_t)crc,
                                        (uint8_t)(crc >> 8),
                                        (uint8_t)(crc >> 16),
                                        (uint8_t)(crc >> 24)};
    sink.write(0, header, HEADER_LEN); // last: a record cut off mid-write has no header and reads as no backup
    if (err)
        *err = Error::None;
    return HEADER_LEN + w.at;
}

/// A sink into a RAM page (tests, compare-before-write)
struct ArraySink {
    uint8_t *page;
    void write(size_t offset, const uint8_t *data, size_t len) { memcpy(page + offset, data, len); }
};

/// Reads a record from `page` (`len` readable bytes); checks magic, version, length and CRC.
inline Error decode(const uint8_t *page, size_t len, Backup &b)
{
    using namespace detail;
    b = Backup();
    if (len < HEADER_LEN || memcmp(page, "OXBK", 4) != 0)
        return Error::NoBackup;
    if (page[4] != VERSION) {
        b.versionRead = page[4];
        return Error::Version;
    }
    const size_t payloadLen = page[6] | page[7] << 8;
    const size_t end = HEADER_LEN + payloadLen;
    if (end > (len < PAGE_LEN ? len : PAGE_LEN))
        return Error::Length;
    const uint8_t *payload = page + HEADER_LEN;
    const uint32_t crc = (uint32_t)page[12] | (uint32_t)page[13] << 8 | (uint32_t)page[14] << 16 | (uint32_t)page[15] << 24;
    if (crc32(payload, payloadLen) != crc)
        return Error::Crc;
    const uint8_t flags = page[5];
    b.sequence = (uint32_t)page[8] | (uint32_t)page[9] << 8 | (uint32_t)page[10] << 16 | (uint32_t)page[11] << 24;
    b.nexusLeftOut = flags & FLAG_NEXUS_LEFT_OUT;
    b.oxiLeftOut = flags & FLAG_OXI_LEFT_OUT;
    b.bondsLeftOut = flags & FLAG_BONDS_LEFT_OUT;
    b.fieldsDefaulted = flags & FLAG_FIELDS_DEFAULTED;
    b.bytes = end;

    Reader r{payload, payloadLen};
    // Identity.
    b.nodeNum = r.u32();
    const uint8_t *pub = r.take(32);
    const uint8_t *priv = r.take(32);
    if (!r.ok)
        return Error::Length;
    if (!allZero(pub, 32)) {
        memcpy(b.security.public_key.bytes, pub, 32);
        b.security.public_key.size = 32;
    }
    if (!allZero(priv, 32)) {
        memcpy(b.security.private_key.bytes, priv, 32);
        b.security.private_key.size = 32;
    }
    const uint8_t adminCount = r.u8();
    if (adminCount > ADMIN_KEYS)
        return Error::Corrupt;
    for (size_t slot = 0; slot < ADMIN_KEYS; slot++) {
        const uint8_t *k = r.take(32);
        if (k && slot < adminCount) {
            memcpy(b.security.admin_key[slot].bytes, k, 32);
            b.security.admin_key[slot].size = 32;
        }
    }
    b.security.admin_key_count = r.ok ? adminCount : 0;
    // Owner.
    const uint8_t *longName = r.take(40);
    const uint8_t *shortName = r.take(5);
    if (!r.ok)
        return Error::Length;
    if (!text(longName, 40, b.owner.long_name, sizeof(b.owner.long_name)) ||
        !text(shortName, 5, b.owner.short_name, sizeof(b.owner.short_name)))
        return Error::Corrupt;
    b.owner.is_licensed = r.u8() != 0;
    b.device.role = (meshtastic_Config_DeviceConfig_Role)enumValue(r.u8());
    b.owner.role = b.device.role;
    b.device.rebroadcast_mode = (meshtastic_Config_DeviceConfig_RebroadcastMode)enumValue(r.u8());
    b.owner.public_key.size = b.security.public_key.size;
    memcpy(b.owner.public_key.bytes, b.security.public_key.bytes, b.security.public_key.size);
    // LoRa.
    meshtastic_Config_LoRaConfig &l = b.lora;
    l.use_preset = r.u8() != 0;
    l.modem_preset = (meshtastic_Config_LoRaConfig_ModemPreset)enumValue(r.u8());
    l.bandwidth = r.u16();
    l.spread_factor = r.u8();
    l.coding_rate = r.u8();
    l.frequency_offset = r.f32();
    l.region = (meshtastic_Config_LoRaConfig_RegionCode)enumValue(r.u8());
    l.hop_limit = r.u8();
    l.tx_enabled = r.u8() != 0;
    l.tx_power = (int8_t)r.u8();
    l.channel_num = r.u16();
    l.override_duty_cycle = r.u8() != 0;
    l.override_frequency = r.f32();
    l.pa_fan_disabled = r.u8() != 0;
    l.ignore_mqtt = r.u8() != 0;
    l.config_ok_to_mqtt = r.u8() != 0;
    l.fem_lna_mode = (meshtastic_Config_LoRaConfig_FEM_LNA_Mode)enumValue(r.u8());
    const uint8_t ignored = r.u8();
    if (ignored > 3)
        return Error::Corrupt;
    for (size_t slot = 0; slot < 3; slot++) {
        const uint32_t num = r.u32();
        if (slot < ignored)
            l.ignore_incoming[slot] = num;
    }
    l.ignore_incoming_count = ignored;
    // Security flags.
    const uint8_t sf = r.u8();
    b.security.is_managed = sf & 1;
    b.security.serial_enabled = sf & 2;
    b.security.debug_log_api_enabled = sf & 4;
    b.security.admin_channel_enabled = sf & 8;
    b.security.packet_signature_policy = (meshtastic_Config_SecurityConfig_PacketSignaturePolicy)enumValue(r.u8());
    // Channels.
    const uint8_t count = r.u8();
    if (count > CHANNELS)
        return Error::Corrupt;
    for (size_t slot = 0; slot < CHANNELS; slot++) {
        const uint8_t *rec = r.take(CHANNEL_RECORD);
        if (!rec)
            return Error::Length;
        if (slot >= count)
            continue;
        Reader c{rec, CHANNEL_RECORD};
        meshtastic_Channel &ch = b.channels.channels[slot];
        ch.index = (int8_t)c.u8();
        ch.role = (meshtastic_Channel_Role)enumValue(c.u8());
        const uint8_t pskLen = c.u8();
        if (pskLen > 32)
            return Error::Corrupt;
        const uint8_t *psk = c.take(32);
        meshtastic_ChannelSettings &cs = ch.settings;
        memcpy(cs.psk.bytes, psk, pskLen);
        cs.psk.size = pskLen;
        if (!text(c.take(12), 12, cs.name, sizeof(cs.name)))
            return Error::Corrupt;
        cs.id = c.u32();
        const uint8_t cf = c.u8();
        cs.uplink_enabled = cf & 1;
        cs.downlink_enabled = cf & 2;
        cs.use_aead = cf & 4;
        const uint32_t precision = c.u32();
        if (cf & 16) {
            cs.has_module_settings = true;
            cs.module_settings.position_precision = precision;
            cs.module_settings.is_muted = cf & 8;
        }
        ch.has_settings = true;
    }
    b.channels.channels_count = count;
    b.channels.version = 1;
    // Bonds, Nexus vault, Oxi vault. A vault longer than this firmware keeps is skipped and flagged.
    const size_t bondsLen = r.u16();
    const uint8_t *bonds = r.take(BONDS_MAX);
    if (!r.ok)
        return Error::Length;
    if (bondsLen > BONDS_MAX)
        return Error::Corrupt;
    b.bonds = bonds;
    b.bondsLen = bondsLen;
    const size_t nexusLen = r.u16();
    const uint8_t *nexus = r.take(nexusLen);
    if (!r.ok)
        return Error::Length;
    if (nexusLen > NEXUS_MAX) {
        b.nexusLeftOut = true;
    } else {
        b.nexusVault = nexus;
        b.nexusLen = nexusLen;
    }
    const size_t oxiLen = r.u16();
    const uint8_t *oxi = r.take(oxiLen);
    if (!r.ok)
        return Error::Length;
    if (oxiLen > OXI_MAX) {
        b.oxiLeftOut = true;
    } else {
        b.oxiVault = oxi;
        b.oxiLen = oxiLen;
    }
    if (r.at != payloadLen)
        return Error::Length;
    return Error::None;
}

} // namespace oxibackup
