// Unit tests for the RAM-only JenCore repeater-name table.
//
// Why it matters: a path carries only the first bytes of a repeater's key, so names are kept separately from contacts.
// A forged or replayed ADVERT must not rename a repeater, and two keys sharing the first three bytes must not take each
// other's slot.
#include "Arduino.h"
#include "TestUtil.h"
#include "mesh/JenCoreRepeaterNames.h"
#include <unity.h>

namespace
{
void fillKey(uint8_t pub[32], uint8_t first, uint8_t rest)
{
    memset(pub, rest, 32);
    pub[0] = first;
}

JenCoreHeard heard(uint32_t advertTime, float snr = 5.0f, uint8_t hops = 2)
{
    JenCoreHeard h;
    h.snr = snr;
    h.hops = hops;
    h.type = JenCoreRepeaterName::TYPE_REPEATER;
    h.uptimeSecs = 100;
    h.advertTime = advertTime;
    return h;
}
} // namespace

void setUp() {}
void tearDown() {}

void test_learn_and_lookup_by_prefix()
{
    JenCoreRepeaterNames<8> table;
    uint8_t pub[32];
    fillKey(pub, 0x11, 0xAA);

    JenCoreRepeaterName *e = table.learn(pub, "Repeater One", heard(10));
    TEST_ASSERT_NOT_NULL(e);
    TEST_ASSERT_EQUAL_UINT32(1, table.count());

    const JenCoreRepeaterName *out[2] = {};
    TEST_ASSERT_EQUAL_UINT32(1, table.findByPrefix(pub, 3, out, 2));
    TEST_ASSERT_EQUAL_MEMORY(pub, out[0]->prefix, JenCoreRepeaterName::PREFIX_LEN);

    char name[JenCoreRepeaterName::NAME_LEN + 1];
    out[0]->copyName(name);
    TEST_ASSERT_EQUAL_STRING("Repeater One", name);
}

void test_older_advert_is_a_replay()
{
    JenCoreRepeaterNames<8> table;
    uint8_t pub[32];
    fillKey(pub, 0x22, 0xBB);

    TEST_ASSERT_NOT_NULL(table.learn(pub, "Old", heard(20)));
    TEST_ASSERT_NULL(table.learn(pub, "Older", heard(19)));

    const JenCoreRepeaterName *out[1] = {};
    TEST_ASSERT_EQUAL_UINT32(1, table.findByPrefix(pub, 3, out, 1));
    char name[JenCoreRepeaterName::NAME_LEN + 1];
    out[0]->copyName(name);
    TEST_ASSERT_EQUAL_STRING("Old", name);
}

void test_newer_advert_updates_the_entry()
{
    JenCoreRepeaterNames<8> table;
    uint8_t pub[32];
    fillKey(pub, 0x33, 0xCC);

    TEST_ASSERT_NOT_NULL(table.learn(pub, "Before", heard(10)));
    TEST_ASSERT_NOT_NULL(table.learn(pub, "After", heard(11)));
    TEST_ASSERT_EQUAL_UINT32(1, table.count());

    const JenCoreRepeaterName *out[1] = {};
    TEST_ASSERT_EQUAL_UINT32(1, table.findByPrefix(pub, 3, out, 1));
    char name[JenCoreRepeaterName::NAME_LEN + 1];
    out[0]->copyName(name);
    TEST_ASSERT_EQUAL_STRING("After", name);
}

void test_prefix_collision_does_not_take_the_entry()
{
    JenCoreRepeaterNames<8> table;
    uint8_t a[32], b[32];
    memset(a, 0x44, sizeof(a));
    memset(b, 0x44, sizeof(b));
    a[31] = 0x01;
    b[31] = 0x02; // same first three bytes, different key

    TEST_ASSERT_NOT_NULL(table.learn(a, "A", heard(10)));
    TEST_ASSERT_NOT_NULL(table.learn(b, "B", heard(10)));
    TEST_ASSERT_EQUAL_UINT32(2, table.count());

    const JenCoreRepeaterName *out[2] = {};
    TEST_ASSERT_EQUAL_UINT32(2, table.findByPrefix(a, 3, out, 2));
}

void test_newest_first_orders_by_recency()
{
    JenCoreRepeaterNames<8> table;
    uint8_t a[32], b[32];
    fillKey(a, 0x55, 0x01);
    fillKey(b, 0x56, 0x02);

    table.learn(a, "Older", heard(10));
    table.learn(b, "Newer", heard(11));

    const JenCoreRepeaterName *out[2] = {};
    TEST_ASSERT_EQUAL_UINT32(2, table.newestFirst(out, 2));
    char name[JenCoreRepeaterName::NAME_LEN + 1];
    out[0]->copyName(name);
    TEST_ASSERT_EQUAL_STRING("Newer", name);
}

void setup()
{
    initializeTestEnvironment();
    UNITY_BEGIN();
    RUN_TEST(test_learn_and_lookup_by_prefix);
    RUN_TEST(test_older_advert_is_a_replay);
    RUN_TEST(test_newer_advert_updates_the_entry);
    RUN_TEST(test_prefix_collision_does_not_take_the_entry);
    RUN_TEST(test_newest_first_orders_by_recency);
    exit(UNITY_END());
}

void loop() {}
