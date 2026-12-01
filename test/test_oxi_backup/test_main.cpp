// Unit tests for oxibackup::encode / decode (src/mesh/OxiBackup.h): the Oxi Backup page format, OXBK v1.
//
// What is under test: that the C++ codec reads and writes the exact bytes OxiMesh (the Rust firmware) does. The
// fixtures in oxbk_vectors.h were encoded by oximesh-store's own oxi_backup.rs. Decoding them must give the values
// OxiMesh put in, and encoding what was decoded must give the same bytes back. Plus the checks that keep a damaged
// or foreign page from being restored: magic, version, length, CRC, out-of-range counts, invalid UTF-8.
//
// Why it matters: the page is the only copy of a node's private key and channels once its filesystem breaks, and it
// is shared with OxiMesh (same address, 0xEC000), so a node moving between the two firmwares keeps its identity. One
// byte out of place and the other firmware restores the wrong key, or a wrong field silently. A damaged page that
// passed the checks would restore garbage over good settings.
//
// Regressions guarded: any field moved, widened or reordered (the Rust bytes stop matching); the header written
// before the payload (a cut-off write would read as a valid backup); CRC or length checks dropped; a vault that does
// not fit being cut instead of left out and flagged; a 12-byte OxiMesh channel name split mid-character.
#include "Arduino.h"
#include "TestUtil.h"
#include "mesh/OxiBackup.h"
#include "oxbk_vectors.h"
#include <unity.h>

using namespace oxibackup;

static uint8_t page[PAGE_LEN];
static Backup decoded;

void setUp(void)
{
    memset(page, 0xFF, sizeof(page));
}
void tearDown(void) {}

static void loadPage(const uint8_t *src, size_t len)
{
    memset(page, 0xFF, sizeof(page));
    memcpy(page, src, len);
}

static size_t encodeInto(const Backup &b, uint8_t *out)
{
    memset(out, 0xFF, PAGE_LEN);
    ArraySink sink{out};
    Error err = Error::TooLarge;
    const size_t len = encode(b, sink, &err);
    TEST_ASSERT_EQUAL_INT((int)Error::None, (int)err);
    return len;
}

static void test_oxiBackup_decodesRustFull(void)
{
    loadPage(RUST_FULL, sizeof(RUST_FULL));
    TEST_ASSERT_EQUAL_INT((int)Error::None, (int)decode(page, PAGE_LEN, decoded));
    TEST_ASSERT_EQUAL_UINT32(7, decoded.sequence);
    TEST_ASSERT_EQUAL_HEX32(0x5858D79F, decoded.nodeNum);
    TEST_ASSERT_EQUAL_STRING("Gastly😺 the tracker longname ok", decoded.owner.long_name);
    TEST_ASSERT_EQUAL_STRING("Gast", decoded.owner.short_name);
    TEST_ASSERT_TRUE(decoded.owner.is_licensed);
    TEST_ASSERT_EQUAL_UINT8(32, decoded.security.public_key.size);
    TEST_ASSERT_EACH_EQUAL_HEX8(0x11, decoded.security.public_key.bytes, 32);
    TEST_ASSERT_EACH_EQUAL_HEX8(0x22, decoded.security.private_key.bytes, 32);
    TEST_ASSERT_EQUAL_UINT8(3, decoded.security.admin_key_count);
    TEST_ASSERT_EACH_EQUAL_HEX8(0x55, decoded.security.admin_key[2].bytes, 32);
    TEST_ASSERT_TRUE(decoded.security.serial_enabled);
    TEST_ASSERT_TRUE(decoded.security.admin_channel_enabled);
    TEST_ASSERT_FALSE(decoded.security.is_managed);
    TEST_ASSERT_EQUAL_INT(1, decoded.device.role);
    TEST_ASSERT_EQUAL_INT(2, decoded.device.rebroadcast_mode);
    TEST_ASSERT_EQUAL_UINT16(62, decoded.lora.bandwidth);
    TEST_ASSERT_EQUAL_UINT32(7, decoded.lora.spread_factor);
    TEST_ASSERT_EQUAL_UINT8(5, decoded.lora.coding_rate);
    TEST_ASSERT_EQUAL_INT(3, decoded.lora.region);
    TEST_ASSERT_EQUAL_INT8(-8, decoded.lora.tx_power);
    TEST_ASSERT_EQUAL_FLOAT(869.618f, decoded.lora.override_frequency);
    TEST_ASSERT_EQUAL_FLOAT(-1.5f, decoded.lora.frequency_offset);
    TEST_ASSERT_EQUAL_UINT8(3, decoded.lora.ignore_incoming_count);
    TEST_ASSERT_EQUAL_UINT32(3, decoded.lora.ignore_incoming[2]);
    TEST_ASSERT_EQUAL_UINT8(8, decoded.channels.channels_count);
    const meshtastic_Channel &c3 = decoded.channels.channels[3];
    TEST_ASSERT_EQUAL_INT8(3, c3.index);
    TEST_ASSERT_EQUAL_INT(2, c3.role);
    TEST_ASSERT_EQUAL_UINT32(1003, c3.settings.id);
    TEST_ASSERT_TRUE(c3.settings.module_settings.is_muted);
    TEST_ASSERT_EQUAL_UINT32(32, c3.settings.module_settings.position_precision);
    TEST_ASSERT_EACH_EQUAL_HEX8(3, c3.settings.psk.bytes, 32);
    TEST_ASSERT_EQUAL_size_t(276, decoded.bondsLen);
    TEST_ASSERT_EQUAL_size_t(2711, decoded.nexusLen);
    TEST_ASSERT_EQUAL_HEX8((uint8_t)(2710 * 13), decoded.nexusVault[2710]);
    TEST_ASSERT_EQUAL_size_t(8, decoded.oxiLen);
    TEST_ASSERT_TRUE(decoded.nodeMatchesKey() == (crc32(decoded.security.public_key.bytes, 32) == 0x5858D79F));
}

// OxiMesh keeps 12-byte channel names; C++ holds 11 and a terminator: the name is cut, the rest of the record kept
static void test_oxiBackup_rustTwelveByteChannelNameIsCut(void)
{
    loadPage(RUST_FULL, sizeof(RUST_FULL));
    TEST_ASSERT_EQUAL_INT((int)Error::None, (int)decode(page, PAGE_LEN, decoded));
    TEST_ASSERT_EQUAL_STRING("JC:#channel", decoded.channels.channels[0].settings.name);
}

// The CRC over a page whose payload a test edited by hand
static void resealCrc(uint8_t *p)
{
    const size_t payloadLen = p[6] | p[7] << 8;
    const uint32_t crc = crc32(p + HEADER_LEN, payloadLen);
    p[12] = (uint8_t)crc;
    p[13] = (uint8_t)(crc >> 8);
    p[14] = (uint8_t)(crc >> 16);
    p[15] = (uint8_t)(crc >> 24);
}

// A 12-byte name whose 11th and 12th bytes are one character ("é"): the cut drops the whole character, never half
static void test_oxiBackup_twelveByteNameCutOnCharacterBoundary(void)
{
    loadPage(RUST_SMALL, sizeof(RUST_SMALL));
    const size_t nameAt = HEADER_LEN + 165 + 48 + 38 + 2 + 1 + 3 + 32; // channel 0: index, role, psk length, psk
    memcpy(page + nameAt, "abcdefghij\xC3\xA9", 12);
    resealCrc(page);
    TEST_ASSERT_EQUAL_INT((int)Error::None, (int)decode(page, PAGE_LEN, decoded));
    TEST_ASSERT_EQUAL_STRING("abcdefghij", decoded.channels.channels[0].settings.name);
}

static void test_oxiBackup_reencodesRustSmallByteForByte(void)
{
    loadPage(RUST_SMALL, sizeof(RUST_SMALL));
    TEST_ASSERT_EQUAL_INT((int)Error::None, (int)decode(page, PAGE_LEN, decoded));
    TEST_ASSERT_EQUAL_HEX32(0x01020304, decoded.sequence);
    TEST_ASSERT_EQUAL_STRING("😺", decoded.owner.short_name);
    TEST_ASSERT_TRUE(decoded.fieldsDefaulted);
    TEST_ASSERT_EQUAL_INT(0, decoded.device.role); // 300 did not fit: restores as the default
    TEST_ASSERT_EQUAL_UINT8(0, decoded.security.admin_key_count);
    TEST_ASSERT_EQUAL_UINT8(2, decoded.channels.channels_count);
    const meshtastic_ChannelSettings &nexus = decoded.channels.channels[1].settings;
    TEST_ASSERT_EQUAL_STRING("Nexus", nexus.name);
    TEST_ASSERT_EQUAL_HEX32(0xDEADBEEF, nexus.id);
    TEST_ASSERT_TRUE(nexus.downlink_enabled && nexus.use_aead && !nexus.uplink_enabled);
    TEST_ASSERT_FALSE(nexus.has_module_settings);
    TEST_ASSERT_EQUAL_UINT32(13, decoded.channels.channels[0].settings.module_settings.position_precision);
    TEST_ASSERT_EQUAL_size_t(38, decoded.bondsLen);
    TEST_ASSERT_EQUAL_UINT32(77, decoded.nexusVaultVersion());
    TEST_ASSERT_EQUAL_size_t(0, decoded.oxiLen);
    // Every LoRa / security field distinct and non-zero in this fixture, so each one is pinned to its own bytes
    const meshtastic_Config_LoRaConfig &l = decoded.lora;
    TEST_ASSERT_TRUE(l.use_preset);
    TEST_ASSERT_EQUAL_INT(4, l.modem_preset);
    TEST_ASSERT_EQUAL_HEX16(0x0203, l.bandwidth);
    TEST_ASSERT_EQUAL_UINT32(11, l.spread_factor);
    TEST_ASSERT_EQUAL_UINT8(6, l.coding_rate);
    TEST_ASSERT_EQUAL_FLOAT(2.25f, l.frequency_offset);
    TEST_ASSERT_EQUAL_INT(9, l.region);
    TEST_ASSERT_EQUAL_UINT32(5, l.hop_limit);
    TEST_ASSERT_TRUE(l.tx_enabled);
    TEST_ASSERT_EQUAL_INT8(22, l.tx_power);
    TEST_ASSERT_EQUAL_HEX16(0x1234, l.channel_num);
    TEST_ASSERT_TRUE(l.override_duty_cycle);
    TEST_ASSERT_EQUAL_FLOAT(433.175f, l.override_frequency);
    TEST_ASSERT_TRUE(l.pa_fan_disabled && l.ignore_mqtt && l.config_ok_to_mqtt);
    TEST_ASSERT_EQUAL_INT(2, l.fem_lna_mode);
    TEST_ASSERT_EQUAL_UINT8(2, l.ignore_incoming_count);
    TEST_ASSERT_EQUAL_HEX32(0xAABBCCDD, l.ignore_incoming[0]);
    TEST_ASSERT_EQUAL_HEX32(0x11223344, l.ignore_incoming[1]);
    TEST_ASSERT_TRUE(decoded.security.is_managed && decoded.security.debug_log_api_enabled &&
                     decoded.security.admin_channel_enabled);
    TEST_ASSERT_FALSE(decoded.security.serial_enabled);
    TEST_ASSERT_EQUAL_INT(2, decoded.security.packet_signature_policy);
    TEST_ASSERT_EQUAL_INT(3, decoded.device.rebroadcast_mode);

    // Same values back through the C++ encoder: the role that did not fit is put back as it was written
    Backup again = decoded;
    again.device.role = (meshtastic_Config_DeviceConfig_Role)300;
    static uint8_t out[PAGE_LEN];
    const size_t len = encodeInto(again, out);
    TEST_ASSERT_EQUAL_size_t(sizeof(RUST_SMALL), len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(RUST_SMALL, out, sizeof(RUST_SMALL));
    for (size_t i = len; i < PAGE_LEN; i++)
        TEST_ASSERT_EQUAL_HEX8(0xFF, out[i]);
}

static void test_oxiBackup_cppRoundTripsRustFullExceptTheCutNames(void)
{
    loadPage(RUST_FULL, sizeof(RUST_FULL));
    TEST_ASSERT_EQUAL_INT((int)Error::None, (int)decode(page, PAGE_LEN, decoded));
    static uint8_t out[PAGE_LEN];
    const size_t len = encodeInto(decoded, out);
    TEST_ASSERT_EQUAL_size_t(sizeof(RUST_FULL), len);
    // Everything up to the channels matches; then each record's name differs in its 12th byte only
    const size_t channelsAt = HEADER_LEN + 165 + 48 + 38 + 2 + 1;
    TEST_ASSERT_EQUAL_HEX8_ARRAY(RUST_FULL + 4, out + 4, 1); // version
    TEST_ASSERT_EQUAL_HEX8_ARRAY(RUST_FULL + HEADER_LEN, out + HEADER_LEN, channelsAt - HEADER_LEN);
    Backup back;
    TEST_ASSERT_EQUAL_INT((int)Error::None, (int)decode(out, PAGE_LEN, back));
    TEST_ASSERT_EQUAL_size_t(2711, back.nexusLen);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(decoded.nexusVault, back.nexusVault, 2711);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(RUST_FULL + channelsAt + CHANNELS * CHANNEL_RECORD,
                                 out + channelsAt + CHANNELS * CHANNEL_RECORD,
                                 sizeof(RUST_FULL) - channelsAt - CHANNELS * CHANNEL_RECORD);
}

static void test_oxiBackup_damagedOrForeignPagesAreRefused(void)
{
    loadPage(RUST_SMALL, sizeof(RUST_SMALL));
    page[HEADER_LEN + 100] ^= 0x01;
    TEST_ASSERT_EQUAL_INT((int)Error::Crc, (int)decode(page, PAGE_LEN, decoded));

    loadPage(RUST_SMALL, sizeof(RUST_SMALL));
    page[0] = 'X';
    TEST_ASSERT_EQUAL_INT((int)Error::NoBackup, (int)decode(page, PAGE_LEN, decoded));

    memset(page, 0xFF, PAGE_LEN); // erased flash
    TEST_ASSERT_EQUAL_INT((int)Error::NoBackup, (int)decode(page, PAGE_LEN, decoded));

    loadPage(RUST_SMALL, sizeof(RUST_SMALL));
    page[4] = 2;
    TEST_ASSERT_EQUAL_INT((int)Error::Version, (int)decode(page, PAGE_LEN, decoded));
    TEST_ASSERT_EQUAL_UINT8(2, decoded.versionRead);

    loadPage(RUST_SMALL, sizeof(RUST_SMALL));
    page[6] = 0xFF; // payload length past the page
    page[7] = 0x0F;
    TEST_ASSERT_EQUAL_INT((int)Error::Length, (int)decode(page, PAGE_LEN, decoded));
}

// Structural checks behind a valid CRC: a page written with a bad count or name is still refused
static void test_oxiBackup_badCountsAndNamesAreCorrupt(void)
{
    loadPage(RUST_SMALL, sizeof(RUST_SMALL));
    TEST_ASSERT_EQUAL_INT((int)Error::None, (int)decode(page, PAGE_LEN, decoded));
    static uint8_t out[PAGE_LEN];

    Backup b = decoded;
    b.security.admin_key_count = 4;
    encodeInto(b, out);
    TEST_ASSERT_EQUAL_INT((int)Error::Corrupt, (int)decode(out, PAGE_LEN, b));

    b = decoded;
    b.owner.short_name[0] = (char)0xC3; // lead byte with no continuation
    b.owner.short_name[1] = 'A';
    encodeInto(b, out);
    TEST_ASSERT_EQUAL_INT((int)Error::Corrupt, (int)decode(out, PAGE_LEN, b));
}

static void test_oxiBackup_vaultThatDoesNotFitIsLeftOutAndFlagged(void)
{
    loadPage(RUST_SMALL, sizeof(RUST_SMALL));
    TEST_ASSERT_EQUAL_INT((int)Error::None, (int)decode(page, PAGE_LEN, decoded));
    static uint8_t vault[NEXUS_MAX + 1];
    memset(vault, 0x42, sizeof(vault));
    Backup b = decoded;
    b.nexusVault = vault;
    b.nexusLen = NEXUS_MAX + 1; // one byte more than the page has room for: left out, never cut
    static uint8_t out[PAGE_LEN];
    encodeInto(b, out);
    Backup back;
    TEST_ASSERT_EQUAL_INT((int)Error::None, (int)decode(out, PAGE_LEN, back));
    TEST_ASSERT_TRUE(back.nexusLeftOut);
    TEST_ASSERT_EQUAL_size_t(0, back.nexusLen);
    TEST_ASSERT_EQUAL_STRING("Nexus", back.channels.channels[1].settings.name); // the rest still restores

    b.nexusLen = NEXUS_MAX; // fills the page to the last byte (an empty Oxi vault's length field included)
    TEST_ASSERT_EQUAL_size_t(PAGE_LEN, encodeInto(b, out));
    TEST_ASSERT_EQUAL_INT((int)Error::None, (int)decode(out, PAGE_LEN, back));
    TEST_ASSERT_FALSE(back.nexusLeftOut);
    TEST_ASSERT_EQUAL_size_t(NEXUS_MAX, back.nexusLen);
    TEST_ASSERT_EQUAL_HEX8(0x42, back.nexusVault[NEXUS_MAX - 1]);
}

// The Oxi vault takes what the Nexus vault leaves; its 2 length bytes count, so one that needs 1 byte more is left out
static void test_oxiBackup_oxiVaultFitsOnlyWithItsLengthBytes(void)
{
    loadPage(RUST_SMALL, sizeof(RUST_SMALL));
    TEST_ASSERT_EQUAL_INT((int)Error::None, (int)decode(page, PAGE_LEN, decoded));
    static uint8_t vault[NEXUS_MAX];
    memset(vault, 0x42, sizeof(vault));
    static const uint8_t oxi[8] = {'O', 'X', 'I', 'V', 1, 0, 7, 7};
    Backup b = decoded;
    b.nexusVault = vault;
    b.nexusLen = PAGE_LEN - HEADER_LEN - FIXED_LEN - 2 - 9; // leaves 9 bytes for the Oxi vault and its length
    b.oxiVault = oxi;
    b.oxiLen = 8; // needs 10: left out
    static uint8_t out[PAGE_LEN];
    encodeInto(b, out);
    Backup back;
    TEST_ASSERT_EQUAL_INT((int)Error::None, (int)decode(out, PAGE_LEN, back));
    TEST_ASSERT_TRUE(back.oxiLeftOut);
    TEST_ASSERT_FALSE(back.nexusLeftOut);
    TEST_ASSERT_EQUAL_size_t(0, back.oxiLen);

    b.oxiLen = 7; // needs 9: fits, to the last byte of the page
    TEST_ASSERT_EQUAL_size_t(PAGE_LEN, encodeInto(b, out));
    TEST_ASSERT_EQUAL_INT((int)Error::None, (int)decode(out, PAGE_LEN, back));
    TEST_ASSERT_FALSE(back.oxiLeftOut);
    TEST_ASSERT_EQUAL_size_t(7, back.oxiLen);
}

// A sink that loses power after `budget` writes
struct CutSink {
    uint8_t *page;
    int budget;
    void write(size_t offset, const uint8_t *data, size_t len)
    {
        if (budget-- > 0)
            memcpy(page + offset, data, len);
    }
};

static void test_oxiBackup_writeCutBeforeTheEndReadsAsNoBackup(void)
{
    loadPage(RUST_SMALL, sizeof(RUST_SMALL));
    TEST_ASSERT_EQUAL_INT((int)Error::None, (int)decode(page, PAGE_LEN, decoded));
    static uint8_t out[PAGE_LEN];
    int writes = 0;
    {
        struct Count {
            int *n;
            void write(size_t, const uint8_t *, size_t) { (*n)++; }
        } counter{&writes};
        encode(decoded, counter);
    }
    for (int cut : {1, writes / 2, writes - 1}) {
        memset(out, 0xFF, PAGE_LEN);
        CutSink sink{out, cut};
        encode(decoded, sink);
        TEST_ASSERT_EQUAL_INT((int)Error::NoBackup, (int)decode(out, PAGE_LEN, decoded));
        TEST_ASSERT_EQUAL_INT((int)Error::None, (int)decode(page, PAGE_LEN, decoded)); // for the next round
    }
}

void setup()
{
    delay(10);
    delay(2000);

    initializeTestEnvironment();

    UNITY_BEGIN();
    RUN_TEST(test_oxiBackup_decodesRustFull);
    RUN_TEST(test_oxiBackup_rustTwelveByteChannelNameIsCut);
    RUN_TEST(test_oxiBackup_twelveByteNameCutOnCharacterBoundary);
    RUN_TEST(test_oxiBackup_reencodesRustSmallByteForByte);
    RUN_TEST(test_oxiBackup_cppRoundTripsRustFullExceptTheCutNames);
    RUN_TEST(test_oxiBackup_damagedOrForeignPagesAreRefused);
    RUN_TEST(test_oxiBackup_badCountsAndNamesAreCorrupt);
    RUN_TEST(test_oxiBackup_vaultThatDoesNotFitIsLeftOutAndFlagged);
    RUN_TEST(test_oxiBackup_oxiVaultFitsOnlyWithItsLengthBytes);
    RUN_TEST(test_oxiBackup_writeCutBeforeTheEndReadsAsNoBackup);
    exit(UNITY_END());
}

void loop() {}
