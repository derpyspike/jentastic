// Unit tests for src/modules/NexusReplyCheck.h - what a Nexus command checks before its reply claims success.
//
// Why it matters: these commands are sent to nodes nobody can reach by hand, and the reply is the only feedback. atoi()
// and strtoul() turn a typo into 0, so "SETHEX zz" cleared every drop rule and "CRON REM foo" removed job 0, both with a
// success reply. sendToMesh() results were ignored, so a DM to a node without a known key was reported as sent.
//
// Regressions guarded: a typo, a missing value or trailing text accepted as a number; coordinates off the globe; a key of
// the wrong length stored; a packet that was not sent reported as sent, or with the wrong reason.
#include "modules/NexusReplyCheck.h"

#include "TestUtil.h"
#include <Arduino.h>
#include <unity.h>

using namespace meshtastic::nexus;

static void test_a_number_must_be_the_whole_argument(void)
{
    int32_t v = -7;
    TEST_ASSERT_TRUE(parseNumber("5400", 0, 100000, v));
    TEST_ASSERT_EQUAL(5400, v);
    TEST_ASSERT_TRUE(parseNumber("-9 ", -9, 31, v));
    TEST_ASSERT_EQUAL(-9, v);
    for (const char *bad : {"", "abc", "12x", "1 2", "-", " 5", "4294967296", "32"}) {
        v = -7;
        TEST_ASSERT_FALSE_MESSAGE(parseNumber(bad, -9, 31, v), bad);
        TEST_ASSERT_EQUAL_MESSAGE(-7, v, bad);
    }
    TEST_ASSERT_FALSE(parseNumber(nullptr, 0, 9, v));
}

static void test_base_0_takes_hex_only_with_its_prefix(void)
{
    int32_t v = 0;
    TEST_ASSERT_TRUE(parseNumber("0xC3", 0, 255, v, 0));
    TEST_ASSERT_EQUAL(195, v);
    TEST_ASSERT_TRUE(parseNumber("195", 0, 255, v, 0));
    TEST_ASSERT_EQUAL(195, v);
    TEST_ASSERT_FALSE(parseNumber("C3", 0, 255, v, 0));
    TEST_ASSERT_FALSE(parseNumber("2B", 0, 255, v, 0));
}

static void test_two_numbers_need_both(void)
{
    int32_t a = -1, b = -1;
    TEST_ASSERT_TRUE(parseTwoNumbers("5 3", 0, 7, a, b));
    TEST_ASSERT_EQUAL(5, a);
    TEST_ASSERT_EQUAL(3, b);
    for (const char *bad : {"3", "3 ", "ON", "3 x", "3 8", "1 2 3"})
        TEST_ASSERT_FALSE_MESSAGE(parseTwoNumbers(bad, 0, 7, a, b), bad);
    TEST_ASSERT_EQUAL(5, a);
}

static void test_hex_rejects_anything_else(void)
{
    uint64_t v = 1;
    TEST_ASSERT_TRUE(parseHex("0xFF", 16, v));
    TEST_ASSERT_TRUE(v == 0xFF);
    TEST_ASSERT_TRUE(parseHex("!c3", 2, v));
    TEST_ASSERT_TRUE(v == 0xC3);
    TEST_ASSERT_TRUE(parseHex("8000000000000001", 16, v));
    TEST_ASSERT_TRUE(v == 0x8000000000000001ULL);
    for (const char *bad : {"", "zz", "0x", "12g", "1C3", "!"})
        TEST_ASSERT_FALSE_MESSAGE(parseHex(bad, 2, v), bad);
}

static void test_on_off_rejects_anything_else(void)
{
    bool v = false;
    TEST_ASSERT_TRUE(parseOnOff("on", v));
    TEST_ASSERT_TRUE(v);
    TEST_ASSERT_TRUE(parseOnOff("0", v));
    TEST_ASSERT_FALSE(v);
    TEST_ASSERT_TRUE(parseOnOff("1", v));
    TEST_ASSERT_TRUE(v);
    for (const char *bad : {"", "yes", "onn", "10"})
        TEST_ASSERT_FALSE_MESSAGE(parseOnOff(bad, v), bad);
    TEST_ASSERT_TRUE(v);
}

static void test_lat_lon_to_fixed_point(void)
{
    int32_t lat = 0, lon = 0;
    TEST_ASSERT_TRUE(parseLatLon("49.15163,9.25764", lat, lon));
    TEST_ASSERT_EQUAL(491516300, lat);
    TEST_ASSERT_EQUAL(92576400, lon);
    TEST_ASSERT_TRUE(parseLatLon("-33.5, -70.25", lat, lon));
    TEST_ASSERT_EQUAL(-335000000, lat);
    TEST_ASSERT_EQUAL(-702500000, lon);
}

static void test_lat_lon_rejects_typos_and_points_off_the_globe(void)
{
    int32_t lat = 1, lon = 2;
    for (const char *bad : {"", "49.1", "49.1,", ",9.2", "49.1 9.2", "140.5,9.2", "49.1,181", "nan,0", "49.1,9.2,5"})
        TEST_ASSERT_FALSE_MESSAGE(parseLatLon(bad, lat, lon), bad);
    TEST_ASSERT_EQUAL(1, lat);
    TEST_ASSERT_EQUAL(2, lon);
}

static void test_channel_key_lengths(void)
{
    for (size_t ok : {1, 16, 32})
        TEST_ASSERT_TRUE(isChannelKeyLength(ok));
    for (size_t bad : {0, 3, 15, 24, 31})
        TEST_ASSERT_FALSE(isChannelKeyLength(bad));
}

static void test_a_packet_on_its_way_has_no_failure(void)
{
    TEST_ASSERT_NULL(sendFailure(ERRNO_OK, false, nullptr, false));
    TEST_ASSERT_NULL(sendFailure(ERRNO_SHOULD_RELEASE, false, nullptr, true));
}

static void test_a_packet_not_sent_has_a_reason(void)
{
    // The output firewall drops the packet and still returns OK
    TEST_ASSERT_EQUAL_STRING("blocked by OUTDROP", sendFailure(ERRNO_OK, true, nullptr, false));
    TEST_ASSERT_EQUAL_STRING("no public key for that node",
                             sendFailure(meshtastic_Routing_Error_PKI_SEND_FAIL_PUBLIC_KEY, false, nullptr, false));
    TEST_ASSERT_EQUAL_STRING("duty cycle limit reached",
                             sendFailure(meshtastic_Routing_Error_DUTY_CYCLE_LIMIT, false, nullptr, false));
    TEST_ASSERT_NOT_NULL(sendFailure(ERRNO_SHOULD_RELEASE, false, nullptr, false));
    TEST_ASSERT_NOT_NULL(sendFailure(ERRNO_UNKNOWN, false, nullptr, false));
}

// ERRNO_DISABLED and Routing_Error_PKI_FAILED are the same number, and so are ERRNO_NO_INTERFACES and NOT_AUTHORIZED. Only
// the radio's state tells them apart: without it, TX off read "encryption failed", transparent mode and JenWAN did too,
// and the event-channel coordinate block read "no radio".
static void test_colliding_codes_are_told_apart_by_the_radio_state(void)
{
    TEST_ASSERT_EQUAL(ERRNO_DISABLED, meshtastic_Routing_Error_PKI_FAILED);
    TEST_ASSERT_EQUAL(ERRNO_NO_INTERFACES, meshtastic_Routing_Error_NOT_AUTHORIZED);
    TEST_ASSERT_EQUAL_STRING("transmitter is off", sendFailure(ERRNO_DISABLED, false, "transmitter is off", false));
    TEST_ASSERT_EQUAL_STRING("transparent mode is on", sendFailure(ERRNO_DISABLED, false, "transparent mode is on", false));
    TEST_ASSERT_EQUAL_STRING("no radio", sendFailure(ERRNO_NO_INTERFACES, false, "no radio", false));
    TEST_ASSERT_EQUAL_STRING("encryption failed", sendFailure(meshtastic_Routing_Error_PKI_FAILED, false, nullptr, false));
    TEST_ASSERT_EQUAL_STRING("this channel does not carry coordinates",
                             sendFailure(meshtastic_Routing_Error_NOT_AUTHORIZED, false, nullptr, false));
    // A packet that went out is never blamed on the radio state
    TEST_ASSERT_NULL(sendFailure(ERRNO_OK, false, "transmitter is off", false));
}

void setup()
{
    initializeTestEnvironment();
    UNITY_BEGIN();
    RUN_TEST(test_a_number_must_be_the_whole_argument);
    RUN_TEST(test_base_0_takes_hex_only_with_its_prefix);
    RUN_TEST(test_two_numbers_need_both);
    RUN_TEST(test_hex_rejects_anything_else);
    RUN_TEST(test_on_off_rejects_anything_else);
    RUN_TEST(test_lat_lon_to_fixed_point);
    RUN_TEST(test_lat_lon_rejects_typos_and_points_off_the_globe);
    RUN_TEST(test_channel_key_lengths);
    RUN_TEST(test_a_packet_on_its_way_has_no_failure);
    RUN_TEST(test_a_packet_not_sent_has_a_reason);
    RUN_TEST(test_colliding_codes_are_told_apart_by_the_radio_state);
    exit(UNITY_END());
}

void loop() {}
