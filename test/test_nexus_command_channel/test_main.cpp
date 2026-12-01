// Unit tests for nexus::nexusChannelRule (src/modules/NexusRuntime.h): which channel a /nexus command may run on.
//
// What is under test: the rule NexusModule::handleReceived applies before the replay ring and the REQ_SIG / ALLOW_DM
// checks. /nexus (and -device / -node / -mac / -group) runs only on a Nexus channel, from our own phone as well as from
// the mesh. /nexus-local is the one prefix allowed on any channel, and only when it comes from this node.
//
// Why it matters: before this rule a command typed on the phone ran on any channel, LongFast included, because
// packets from this node skipped every check. A /nexus command then went out in clear on a public channel and still
// ran. Commands from the mesh on another channel must stay silent (no reply that tells a public channel a Nexus node
// is listening), and a DM from the mesh must still reach the ALLOW_DM check rather than be refused here.
//
// Regressions guarded: phone /nexus on a non-Nexus channel allowed again; phone -local refused on a non-Nexus channel;
// -local from the mesh accepted; a mesh broadcast on another channel let through to the reply-capable gate; a mesh DM
// refused before ALLOW_DM can decide.
#include "Arduino.h"
#include "TestUtil.h"
#include "modules/NexusRuntime.h"
#include <unity.h>

using meshtastic::nexus::nexusChannelRule;
using meshtastic::nexus::NexusChannelRule;

void setUp(void) {}
void tearDown(void) {}

// nexusChannelRule(isInternal, isNexusChannel, isDM, isLocalOnly)

static void test_nexusChannelRule_phoneCommandOnlyOnNexusChannel(void)
{
    TEST_ASSERT_EQUAL_INT((int)NexusChannelRule::Allowed, (int)nexusChannelRule(true, true, false, false));
    TEST_ASSERT_EQUAL_INT((int)NexusChannelRule::NotNexusChannel, (int)nexusChannelRule(true, false, false, false));
}

static void test_nexusChannelRule_phoneLocalOnAnyChannel(void)
{
    TEST_ASSERT_EQUAL_INT((int)NexusChannelRule::Allowed, (int)nexusChannelRule(true, false, false, true));
    TEST_ASSERT_EQUAL_INT((int)NexusChannelRule::Allowed, (int)nexusChannelRule(true, true, false, true));
}

static void test_nexusChannelRule_localFromMeshRefused(void)
{
    TEST_ASSERT_EQUAL_INT((int)NexusChannelRule::LocalOverMesh, (int)nexusChannelRule(false, true, false, true));
    TEST_ASSERT_EQUAL_INT((int)NexusChannelRule::LocalOverMesh, (int)nexusChannelRule(false, false, false, true));
    TEST_ASSERT_EQUAL_INT((int)NexusChannelRule::LocalOverMesh, (int)nexusChannelRule(false, false, true, true));
}

static void test_nexusChannelRule_meshCommandOnlyOnNexusChannel(void)
{
    TEST_ASSERT_EQUAL_INT((int)NexusChannelRule::Allowed, (int)nexusChannelRule(false, true, false, false));
    TEST_ASSERT_EQUAL_INT((int)NexusChannelRule::Ignored, (int)nexusChannelRule(false, false, false, false));
}

// A DM is not on a channel in the sense of this rule; ALLOW_DM (off by default) decides it
static void test_nexusChannelRule_meshDmGoesToAllowDm(void)
{
    TEST_ASSERT_EQUAL_INT((int)NexusChannelRule::Allowed, (int)nexusChannelRule(false, false, true, false));
}

void setup()
{
    delay(10);
    delay(2000);

    initializeTestEnvironment();

    UNITY_BEGIN();
    RUN_TEST(test_nexusChannelRule_phoneCommandOnlyOnNexusChannel);
    RUN_TEST(test_nexusChannelRule_phoneLocalOnAnyChannel);
    RUN_TEST(test_nexusChannelRule_localFromMeshRefused);
    RUN_TEST(test_nexusChannelRule_meshCommandOnlyOnNexusChannel);
    RUN_TEST(test_nexusChannelRule_meshDmGoesToAllowDm);
    exit(UNITY_END());
}

void loop() {}
