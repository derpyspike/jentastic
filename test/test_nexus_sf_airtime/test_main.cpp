// Unit tests for nexus::SfAirtime (src/mesh/NexusSfAirtime.h): the per-spreading-factor air time
// behind /nexus CHUTIL.
//
// What is under test: which slot a frame's milliseconds land in (SF5..SF12, or the "?" slot for an
// unknown SF), that RX counts toward channel use only while TX counts toward both, and that the
// two windows match AirTime's totals - channel use over the last 60 s (six 10 s buckets), TX over
// the last hour (sixty 1 min buckets).
//
// Why it matters: CHUTIL prints the per-SF lines next to AirTime's Total ChU / TxU. If a window is
// one bucket too long or too short, or TX is not counted as channel use, the SF lines stop adding
// up to the total and a TIER operator reads the wrong tier as the busy one.
//
// Regressions guarded: a bucket that outlives its window (or is cleared one period early) at the
// exact 60 s / 3600 s boundary; RX counted as TX; TX not counted as channel use; SF12 or SF5
// falling into the unknown slot; an out-of-range SF landing on a real SF's line.
#include "Arduino.h"
#include "TestUtil.h"
#include "mesh/NexusSfAirtime.h"
#include <unity.h>

using nexus::SfAirtime;

static const uint8_t SF7 = SfAirtime::slotForSf(7);

void setUp(void) {}
void tearDown(void) {}

static void test_sfAirtime_rxCountsAsChannelUseOnly(void)
{
    SfAirtime a;
    a.log(false, 7, 6000, 5); // 6 s of the 60 s window
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 10.0f, a.chPercent(SF7, 5));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, a.txPercent(SF7, 5));
}

static void test_sfAirtime_txCountsAsTxAndChannelUse(void)
{
    SfAirtime a;
    a.log(true, 7, 3600, 5); // 3.6 s: 0.1 % of the hour, 6 % of the minute
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.1f, a.txPercent(SF7, 5));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 6.0f, a.chPercent(SF7, 5));
}

static void test_sfAirtime_channelWindowEndsAtExactly60s(void)
{
    SfAirtime a;
    a.log(false, 7, 6000, 5); // bucket of seconds 0..9
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 10.0f, a.chPercent(SF7, 59)); // still inside the last 60 s
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, a.chPercent(SF7, 60)); // its bucket is reused at 60 s
}

static void test_sfAirtime_txWindowEndsAtExactlyOneHour(void)
{
    SfAirtime a;
    a.log(true, 7, 3600, 5); // minute bucket 0
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.1f, a.txPercent(SF7, 3599));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, a.txPercent(SF7, 3600));
}

static void test_sfAirtime_slotsPerSf(void)
{
    TEST_ASSERT_EQUAL_UINT8(0, SfAirtime::slotForSf(5));
    TEST_ASSERT_EQUAL_UINT8(7, SfAirtime::slotForSf(12));
    TEST_ASSERT_EQUAL_UINT8(SfAirtime::UNKNOWN, SfAirtime::slotForSf(0));  // failed before the header
    TEST_ASSERT_EQUAL_UINT8(SfAirtime::UNKNOWN, SfAirtime::slotForSf(4));
    TEST_ASSERT_EQUAL_UINT8(SfAirtime::UNKNOWN, SfAirtime::slotForSf(13));

    SfAirtime a;
    a.log(false, 0, 6000, 5);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 10.0f, a.chPercent(SfAirtime::UNKNOWN, 5));
    for (uint8_t sf = 5; sf <= 12; sf++)
        TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, a.chPercent(SfAirtime::slotForSf(sf), 5));
}

static void test_sfAirtime_slotsAddUpToWhatWasLogged(void)
{
    // What AirTime::logAirtime() got: 6 + 12 + 3 + 3 = 24 s in the minute -> 40 %
    SfAirtime a;
    a.log(false, 6, 6000, 12);
    a.log(false, 7, 12000, 15);
    a.log(true, 7, 3000, 31);
    a.log(false, 0, 3000, 40);
    float sum = 0;
    for (uint8_t s = 0; s < SfAirtime::SLOTS; s++)
        sum += a.chPercent(s, 45);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 40.0f, sum);
}

void setup()
{
    delay(10);
    delay(2000);

    initializeTestEnvironment();

    UNITY_BEGIN();
    RUN_TEST(test_sfAirtime_rxCountsAsChannelUseOnly);
    RUN_TEST(test_sfAirtime_txCountsAsTxAndChannelUse);
    RUN_TEST(test_sfAirtime_channelWindowEndsAtExactly60s);
    RUN_TEST(test_sfAirtime_txWindowEndsAtExactlyOneHour);
    RUN_TEST(test_sfAirtime_slotsPerSf);
    RUN_TEST(test_sfAirtime_slotsAddUpToWhatWasLogged);
    exit(UNITY_END());
}

void loop() {}
