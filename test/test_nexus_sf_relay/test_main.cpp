// Unit tests for nexus::SfRelayPolicy (src/mesh/NexusSfRelay.h): the per-SF relay role / rebroadcast mode behind
// /nexus SETROLESF and SETREBROADCASTSF.
//
// What is under test: which value an SF resolves to from its saved (vault v77) and RAM settings, what OFF and RAM
// clear, and which values a vault may hand back. The router side (role / mode actually applied to relays) is pinned
// in test_nexthop_routing.
//
// Why it matters: the doc promises "a RAM setting does not erase the saved one; on reboot the saved one returns" and
// "OFF returns the SF to the general role". If a RAM OFF wiped the saved value, or a saved value left a stale RAM test
// in front of it, an operator would read one thing in SETROLESF and get another on air. A vault value the commands
// cannot produce (a damaged file) must not become a role.
//
// Also under test: nexus::corePortsOnlyApplies(), the rule Router::handleReceived uses to decide whether the
// CORE_PORTNUMS_ONLY port filter applies to a decoded packet. Nexus (trusted) channels are exempt, so traffic on ports
// the filter drops (PRIVATE_APP: TELEDIA PORT PRIVATE) is still handled and relayed there. Without the exemption a relay
// in CORE_PORTNUMS_ONLY silently drops it; with the mode test lost, every node would filter or none would.
//
// Regressions guarded: RAM not winning over saved; a saved set leaving the RAM test active; RAM OFF clearing the saved
// value; saved OFF leaving the RAM test; SF4 / SF13 accepted; roles other than CLIENT/MUTE/ROUTER/LATE/BASE accepted.
#include "Arduino.h"
#include "TestUtil.h"
#include "mesh/NexusSfRelay.h"
#include <unity.h>

using nexus::SfRelayPolicy;

static const uint8_t ROUTER = meshtastic_Config_DeviceConfig_Role_ROUTER;
static const uint8_t MUTE = meshtastic_Config_DeviceConfig_Role_CLIENT_MUTE;
static const uint8_t UNSET = SfRelayPolicy::UNSET;

void setUp(void) {}
void tearDown(void) {}

static void test_sfRelay_unsetByDefault(void)
{
    SfRelayPolicy p;
    for (uint8_t sf = 5; sf <= 12; sf++) {
        TEST_ASSERT_EQUAL_HEX8(UNSET, p.role(sf));
        TEST_ASSERT_EQUAL_HEX8(UNSET, p.mode(sf));
    }
}

static void test_sfRelay_ramWinsOverSaved_andRamOffKeepsSaved(void)
{
    SfRelayPolicy p;
    p.setRole(8, ROUTER, false); // saved
    p.setRole(8, MUTE, true);    // RAM test
    TEST_ASSERT_EQUAL_UINT8(MUTE, p.role(8));
    p.setRole(8, UNSET, true); // OFF RAM: only the test goes
    TEST_ASSERT_EQUAL_UINT8(ROUTER, p.role(8));
}

static void test_sfRelay_savedSetReplacesRamTest(void)
{
    SfRelayPolicy p;
    p.setRole(7, MUTE, true);
    p.setRole(7, ROUTER, false);
    TEST_ASSERT_EQUAL_UINT8(ROUTER, p.role(7));
    TEST_ASSERT_EQUAL_HEX8(UNSET, p.ramRole[7 - SfRelayPolicy::SF_MIN]);
}

static void test_sfRelay_savedOffClearsBoth(void)
{
    SfRelayPolicy p;
    p.setMode(7, meshtastic_Config_DeviceConfig_RebroadcastMode_CORE_PORTNUMS_ONLY, false);
    p.setMode(7, meshtastic_Config_DeviceConfig_RebroadcastMode_NONE, true);
    p.setMode(7, UNSET, false); // OFF: back to the general mode
    TEST_ASSERT_EQUAL_HEX8(UNSET, p.mode(7));
}

static void test_sfRelay_onlySf5To12(void)
{
    SfRelayPolicy p;
    p.setRole(4, ROUTER, false);
    p.setRole(13, ROUTER, false);
    TEST_ASSERT_EQUAL_HEX8(UNSET, p.role(4));
    TEST_ASSERT_EQUAL_HEX8(UNSET, p.role(13));
    p.setRole(5, ROUTER, false);
    p.setRole(12, ROUTER, false);
    TEST_ASSERT_EQUAL_UINT8(ROUTER, p.role(5));
    TEST_ASSERT_EQUAL_UINT8(ROUTER, p.role(12));
    TEST_ASSERT_EQUAL_HEX8(UNSET, p.role(0)); // not received over LoRa
}

static void test_sfRelay_vaultValuesLimitedToWhatCommandsSet(void)
{
    TEST_ASSERT_TRUE(SfRelayPolicy::validRole(UNSET));
    TEST_ASSERT_TRUE(SfRelayPolicy::validRole(meshtastic_Config_DeviceConfig_Role_CLIENT_BASE));
    TEST_ASSERT_TRUE(SfRelayPolicy::validRole(meshtastic_Config_DeviceConfig_Role_ROUTER_LATE));
    TEST_ASSERT_FALSE(SfRelayPolicy::validRole(meshtastic_Config_DeviceConfig_Role_TRACKER));
    TEST_ASSERT_FALSE(SfRelayPolicy::validRole(0xA5));
    TEST_ASSERT_TRUE(SfRelayPolicy::validMode(meshtastic_Config_DeviceConfig_RebroadcastMode_CORE_PORTNUMS_ONLY));
    TEST_ASSERT_FALSE(SfRelayPolicy::validMode(meshtastic_Config_DeviceConfig_RebroadcastMode_CORE_PORTNUMS_ONLY + 1));
}

static void test_corePorts_filter_only_in_that_mode(void)
{
    TEST_ASSERT_TRUE(nexus::corePortsOnlyApplies(meshtastic_Config_DeviceConfig_RebroadcastMode_CORE_PORTNUMS_ONLY, false));
    TEST_ASSERT_FALSE(nexus::corePortsOnlyApplies(meshtastic_Config_DeviceConfig_RebroadcastMode_ALL, false));
    TEST_ASSERT_FALSE(nexus::corePortsOnlyApplies(meshtastic_Config_DeviceConfig_RebroadcastMode_LOCAL_ONLY, false));
}

static void test_corePorts_nexus_channel_exempt(void)
{
    TEST_ASSERT_FALSE(nexus::corePortsOnlyApplies(meshtastic_Config_DeviceConfig_RebroadcastMode_CORE_PORTNUMS_ONLY, true));
    TEST_ASSERT_FALSE(nexus::corePortsOnlyApplies(meshtastic_Config_DeviceConfig_RebroadcastMode_ALL, true));
}

void setup()
{
    delay(10);
    delay(2000);

    initializeTestEnvironment();

    UNITY_BEGIN();
    RUN_TEST(test_sfRelay_unsetByDefault);
    RUN_TEST(test_sfRelay_ramWinsOverSaved_andRamOffKeepsSaved);
    RUN_TEST(test_sfRelay_savedSetReplacesRamTest);
    RUN_TEST(test_sfRelay_savedOffClearsBoth);
    RUN_TEST(test_sfRelay_onlySf5To12);
    RUN_TEST(test_sfRelay_vaultValuesLimitedToWhatCommandsSet);
    RUN_TEST(test_corePorts_filter_only_in_that_mode);
    RUN_TEST(test_corePorts_nexus_channel_exempt);
    exit(UNITY_END());
}

void loop() {}
