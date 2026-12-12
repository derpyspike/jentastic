// Unit tests for the TELEDIA daily-telemetry message (src/modules/NexusTeleDiaCodec.cpp) and for which packets count
// as a TELEDIA part (nexus::teledia::isPart, src/modules/NexusTeleDia.cpp).
//
// What is under test: codec::decode() on a message a real node sent (the spec's test vector), codec::encode()
// producing that same message again from the decoded samples, encode -> decode of awkward days, the CRC check, and the
// port / prefix rule of isPart().
//
// Why it matters: the message is decoded by a separate program on a PC (and by other firmwares), bit for bit. The
// format is an unaligned LSB-first bit stream with Rice codes, so any change to a primitive (zigzag, the Rice escape,
// the floor division of the predictors, the adaptive k) still round-trips inside this firmware while every receiver
// reads garbage or rejects the CRC. Only a fixed message pins the format itself. isPart() decides what NexusModule
// relays by hand, logs and keeps from the phone: missing PRIVATE_APP there means `TELEDIA PORT PRIVATE` parts are
// neither logged nor repeated by this firmware.
//
// Regressions guarded: a decoder that no longer reads format 6 as sent on air; an encoder whose output differs from
// the reference for the same samples; values lost or changed across gaps, negative values, sensor steps and jumps
// large enough for the Rice escape; a damaged message accepted; PRIVATE_APP parts not recognised; ordinary texts or
// other PRIVATE_APP payloads taken for parts.
#include "Arduino.h"
#include "TestUtil.h"
#include "modules/NexusTeleDia.h"
#include "modules/NexusTeleDiaCodec.h"
#include <string.h>
#include <unity.h>

using namespace nexus::teledia;
using namespace nexus::teledia::codec;

// 73 B sent by node !38925126 on 2026-12-12 (the day so far): TEMP 60, INA 30, CHUTIL 20, AIRTIME 30, VOLT 120
static const char VECTOR_HEX[] = "163f51041f100f18da8003db80c3c1b60894c722da0007c0070260acf46836614d5b9366a658801c308147c1dc533b"
                                 "d303897400038f0280aaa5d227217869f008e0c710f6051c8c69";
static const uint16_t VECTOR_IV[NSERIES] = {60, 30, 20, 30, 120, 1, 1, 1, 1, 1, 1, 1};

static int32_t g_a[NSERIES][MIN_PER_DAY], g_b[NSERIES][MIN_PER_DAY];
static int32_t g_day;
static int16_t g_tz;
static uint8_t g_flags;
static uint8_t g_msg[16384];

static void fill(int32_t (*a)[MIN_PER_DAY])
{
    for (int s = 0; s < NSERIES; s++)
        for (int m = 0; m < MIN_PER_DAY; m++)
            a[s][m] = MISSING;
}

static void lookB(void *, int32_t dayNum, int16_t tzMin, uint8_t flags, int32_t *series[NSERIES])
{
    g_day = dayNum;
    g_tz = tzMin;
    g_flags = flags;
    for (int s = 0; s < NSERIES; s++)
        series[s] = g_b[s];
}

static size_t vectorBytes(uint8_t *out)
{
    const size_t n = strlen(VECTOR_HEX) / 2;
    for (size_t i = 0; i < n; i++) {
        unsigned v = 0;
        sscanf(VECTOR_HEX + 2 * i, "%2x", &v);
        out[i] = (uint8_t)v;
    }
    return n;
}

static int countOf(const int32_t *a)
{
    int n = 0;
    for (int m = 0; m < MIN_PER_DAY; m++)
        n += a[m] != MISSING;
    return n;
}

void setUp(void)
{
    fill(g_a);
    fill(g_b);
}
void tearDown(void) {}

static void test_teledia_decodes_message_sent_on_air(void)
{
    uint8_t v[128];
    const size_t n = vectorBytes(v);
    TEST_ASSERT_EQUAL_UINT(73, n);
    TEST_ASSERT_EQUAL_HEX16(0x698c, crc16(v, n - 2));
    TEST_ASSERT_TRUE(decode(v, n, lookB, nullptr));
    TEST_ASSERT_EQUAL_INT32(20799, g_day);
    TEST_ASSERT_EQUAL_INT16(60, g_tz);
    TEST_ASSERT_EQUAL_UINT8(1, g_flags);
    const int counts[NSERIES] = {8, 15, 20, 13, 5, 0, 0, 0, 0, 0, 0, 0};
    for (int s = 0; s < NSERIES; s++)
        TEST_ASSERT_EQUAL_INT(counts[s], countOf(g_b[s]));
    TEST_ASSERT_EQUAL_INT32(91, g_b[0][180]); // 03:00, 9.1 C
    TEST_ASSERT_EQUAL_INT32(56, g_b[0][360]);
    TEST_ASSERT_EQUAL_INT32(76, g_b[0][600]);
    TEST_ASSERT_EQUAL_INT32(960, g_b[1][180]); // 96.0 mA
    TEST_ASSERT_EQUAL_INT32(888, g_b[1][600]);
    TEST_ASSERT_EQUAL_INT32(60, g_b[2][200]); // 6 %
    TEST_ASSERT_EQUAL_INT32(140, g_b[2][580]);
    TEST_ASSERT_EQUAL_INT32(30, g_b[3][210]); // 0.30 %
    TEST_ASSERT_EQUAL_INT32(280, g_b[3][570]);
    TEST_ASSERT_EQUAL_INT32(6392, g_b[4][120]); // 6.392 V
    TEST_ASSERT_EQUAL_INT32(6120, g_b[4][600]);
}

static void test_teledia_encodes_same_bytes_as_reference(void)
{
    uint8_t v[128];
    const size_t n = vectorBytes(v);
    TEST_ASSERT_TRUE(decode(v, n, lookB, nullptr));
    DayIn in = {};
    in.dayNum = g_day;
    in.tzMin = g_tz;
    in.flags = g_flags;
    for (int s = 0; s < NSERIES; s++) {
        in.series[s] = g_b[s];
        in.interval[s] = VECTOR_IV[s];
    }
    const size_t len = encode(&in, 1, g_msg, sizeof(g_msg));
    TEST_ASSERT_EQUAL_UINT(n, len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(v, g_msg, n);
}

static void test_teledia_roundtrip_gaps_negatives_steps_and_escapes(void)
{
    // 0: whole day, slow negative ramp (predictor means go below zero)
    for (int m = 0; m < MIN_PER_DAY; m += 60)
        g_a[0][m] = -300 + (m / 60) * 7 - ((m / 60) % 3) * 11;
    // 1: gaps and a sensor step of 4
    for (int m = 30; m < 1200; m += 30)
        if (m < 300 || m > 480)
            g_a[1][m] = 1000 + 4 * ((m * 7) % 13);
    // 2: jumps far beyond what Rice codes hold without the escape
    for (int m = 0; m < MIN_PER_DAY; m += 20)
        g_a[2][m] = (m / 20) % 5 == 0 ? 2000000000 : -2000000000 + m;
    // 3: one sample
    g_a[3][777] = -1;
    // 11: off the configured grid
    g_a[11][3] = 5;
    g_a[11][10] = 6;
    g_a[11][1439] = 7;
    DayIn in = {};
    in.dayNum = 20434;
    in.tzMin = -150;
    in.flags = 2;
    for (int s = 0; s < NSERIES; s++) {
        in.series[s] = g_a[s];
        in.interval[s] = 60;
    }
    const size_t len = encode(&in, 1, g_msg, sizeof(g_msg));
    TEST_ASSERT_GREATER_THAN_UINT(0, len);
    TEST_ASSERT_TRUE(decode(g_msg, len, lookB, nullptr));
    TEST_ASSERT_EQUAL_INT32(20434, g_day);
    TEST_ASSERT_EQUAL_INT16(-150, g_tz);
    TEST_ASSERT_EQUAL_UINT8(2, g_flags);
    for (int s = 0; s < NSERIES; s++)
        TEST_ASSERT_EQUAL_INT32_ARRAY(g_a[s], g_b[s], MIN_PER_DAY);
}

static void test_teledia_rejects_damaged_message(void)
{
    uint8_t v[128];
    const size_t n = vectorBytes(v);
    v[n / 2] ^= 0x10;
    TEST_ASSERT_FALSE(decode(v, n, lookB, nullptr));
    TEST_ASSERT_FALSE(decode(v, 3, lookB, nullptr));
}

static void test_teledia_encode_reports_buffer_too_small(void)
{
    for (int m = 0; m < MIN_PER_DAY; m += 10)
        g_a[0][m] = m * 37 % 101;
    DayIn in = {};
    in.dayNum = 20434;
    for (int s = 0; s < NSERIES; s++) {
        in.series[s] = g_a[s];
        in.interval[s] = 10;
    }
    TEST_ASSERT_EQUAL_UINT(0, encode(&in, 1, g_msg, 20));
}

static meshtastic_MeshPacket packet(meshtastic_PortNum port, const char *payload, size_t len)
{
    meshtastic_MeshPacket p = meshtastic_MeshPacket_init_zero;
    p.which_payload_variant = meshtastic_MeshPacket_decoded_tag;
    p.decoded.portnum = port;
    memcpy(p.decoded.payload.bytes, payload, len);
    p.decoded.payload.size = len;
    return p;
}

static void test_teledia_part_recognised_on_text_and_private_ports(void)
{
    const char part[] = "TB:\x78\x6b\x00\x16\x3f\x51\x04"; // prefix, msgId, part byte, data
    TEST_ASSERT_TRUE(isPart(packet(meshtastic_PortNum_TEXT_MESSAGE_APP, part, sizeof(part) - 1)));
    TEST_ASSERT_TRUE(isPart(packet(meshtastic_PortNum_PRIVATE_APP, part, sizeof(part) - 1)));
    TEST_ASSERT_TRUE(isPart(packet(meshtastic_PortNum_TEXT_MESSAGE_APP, "TD:abcdefgh", 11)));
}

static void test_teledia_part_not_other_traffic(void)
{
    const char part[] = "TB:\x78\x6b\x00\x16\x3f\x51\x04";
    TEST_ASSERT_FALSE(isPart(packet(meshtastic_PortNum_TEXT_MESSAGE_APP, "hello there, TB:", 16)));
    TEST_ASSERT_FALSE(isPart(packet(meshtastic_PortNum_PRIVATE_APP, "\x01\x02\x03\x04\x05\x06\x07\x08\x09", 9)));
    TEST_ASSERT_FALSE(isPart(packet(meshtastic_PortNum_TEXT_MESSAGE_APP, "TB:1234", 7))); // header only, no data
    TEST_ASSERT_FALSE(isPart(packet(meshtastic_PortNum_TELEMETRY_APP, part, sizeof(part) - 1)));
    meshtastic_MeshPacket enc = packet(meshtastic_PortNum_TEXT_MESSAGE_APP, part, sizeof(part) - 1);
    enc.which_payload_variant = meshtastic_MeshPacket_encrypted_tag;
    TEST_ASSERT_FALSE(isPart(enc));
}

void setup()
{
    initializeTestEnvironment();
    UNITY_BEGIN();
    RUN_TEST(test_teledia_decodes_message_sent_on_air);
    RUN_TEST(test_teledia_encodes_same_bytes_as_reference);
    RUN_TEST(test_teledia_roundtrip_gaps_negatives_steps_and_escapes);
    RUN_TEST(test_teledia_rejects_damaged_message);
    RUN_TEST(test_teledia_encode_reports_buffer_too_small);
    RUN_TEST(test_teledia_part_recognised_on_text_and_private_ports);
    RUN_TEST(test_teledia_part_not_other_traffic);
    exit(UNITY_END());
}

void loop() {}
