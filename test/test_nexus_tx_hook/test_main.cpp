// Unit tests for the pinned-override lifetime in NexusTxHook (src/modules/NexusTxHook.cpp).
//
// What is under test: NexusTxHook::setOverride(..., pinned = true), isPinned(), and what
// packetReleased() keeps. TEXTSF / TEXTCSF and TIER same-tier replies pin the SF they chose for
// one packet. A pinned packet that wants an ack keeps its override after its first TX, so a
// retransmission (same packet id, re-queued by the reliable router) is switched to the same SF
// again by beforeTransmit(). Everything else - unpinned TIER / SPLIT overrides, and pinned packets
// without want_ack - is cleared after the first TX exactly as before.
//
// Why it matters: overrides are keyed by packet id and were always cleared once the packet left
// the radio. A retry of an SF9 text or of a reply sent back on a TIER side detector would then go
// out on the main SF, where the requester is not listening, and the retries would be wasted.
//
// Regressions guarded: clearing a pinned want_ack override after the first TX (the retry loses its
// SF); keeping a pinned override without want_ack (the 8-slot table fills with dead entries);
// keeping unpinned overrides (TIER / SPLIT behaviour changing under them); isPinned() reporting an
// unpinned override as pinned, which would stop TIER tagging a packet in onClientSendPacket().
//
// Also pinned: a retry of a switched packet gets its tier syncword back (the RX re-arm in between restores the
// main one), and homeSf() reports the configured main SF while the radio is switched for a pending packet.
#include "MeshRadio.h"
#include "NodeDB.h"
#include "MeshTypes.h"
#include "RadioInterface.h"
#include "TestUtil.h"
#include "modules/NexusTxHook.h"
#include <unity.h>

namespace
{
// Records the SF the hook switches to; the base sf member stands in for the radio's main SF.
class SfRecordingRadio : public RadioInterface
{
  public:
    SfRecordingRadio() { sf = 11; }
    ErrorCode send(meshtastic_MeshPacket *p) override
    {
        (void)p;
        return ERRNO_OK;
    }
    uint32_t getPacketTime(uint32_t totalPacketLen, bool received = false) override
    {
        (void)totalPacketLen;
        (void)received;
        return 100;
    }
    int16_t setSpreadingFactorLive(uint8_t targetSf, int8_t targetPwr = 0x7F) override
    {
        (void)targetPwr;
        lastSetSf = targetSf;
        switches++;
        sf = targetSf;
        return 0;
    }
    int16_t setSyncWordLive(uint8_t syncword) override
    {
        lastSetSync = syncword;
        syncWrites++;
        return 0;
    }
    uint8_t getSyncWord() const override { return 0x2B; } // the configured main word
    uint8_t lastSetSf = 0;
    int switches = 0;
    uint8_t lastSetSync = 0;
    int syncWrites = 0;
};

meshtastic_MeshPacket packetWithId(PacketId id, bool wantAck)
{
    meshtastic_MeshPacket p = meshtastic_MeshPacket_init_zero;
    p.id = id;
    p.to = 0xFFFFFFFF;
    p.want_ack = wantAck;
    return p;
}
} // namespace

void setUp(void)
{
    // The RadioInterface constructor computes slot times from myRegion
    config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_EU_868;
    initRegion();
}
void tearDown(void) {}

static void test_txHook_pinnedWantAck_keepsOverrideForRetry(void)
{
    SfRecordingRadio radio;
    NexusTxHook hook;
    meshtastic_MeshPacket p = packetWithId(0x1001, true);
    NexusTxHook::setOverride(p.id, 9, 0x7F, 0, true);

    hook.beforeTransmit(&radio, &p);
    TEST_ASSERT_EQUAL_UINT8(9, radio.lastSetSf);
    hook.packetReleased(&radio, &p);
    TEST_ASSERT_EQUAL_UINT8(11, radio.getSF()); // restored to the main SF after the TX
    TEST_ASSERT_TRUE(NexusTxHook::hasOverride(p.id));

    // The retransmission is the same id: it must be switched to SF9 again
    radio.lastSetSf = 0;
    hook.beforeTransmit(&radio, &p);
    TEST_ASSERT_EQUAL_UINT8(9, radio.lastSetSf);
    hook.packetReleased(&radio, &p);
    NexusTxHook::clearOverride(p.id);
}

static void test_txHook_pinnedNoAck_clearedAfterTx(void)
{
    SfRecordingRadio radio;
    NexusTxHook hook;
    meshtastic_MeshPacket p = packetWithId(0x1002, false);
    NexusTxHook::setOverride(p.id, 9, 0x7F, 0, true);

    hook.beforeTransmit(&radio, &p);
    hook.packetReleased(&radio, &p);
    TEST_ASSERT_FALSE(NexusTxHook::hasOverride(p.id));
}

static void test_txHook_unpinnedWantAck_clearedAfterTx(void)
{
    SfRecordingRadio radio;
    NexusTxHook hook;
    meshtastic_MeshPacket p = packetWithId(0x1003, true);
    NexusTxHook::setOverride(p.id, 9); // TIER / SPLIT style: not pinned

    hook.beforeTransmit(&radio, &p);
    hook.packetReleased(&radio, &p);
    TEST_ASSERT_FALSE(NexusTxHook::hasOverride(p.id));
}

static void test_txHook_isPinned_onlyForPinnedOverrides(void)
{
    NexusTxHook::setOverride(0x1004, 9, 0x7F, 0, true);
    NexusTxHook::setOverride(0x1005, 9);
    TEST_ASSERT_TRUE(NexusTxHook::isPinned(0x1004));
    TEST_ASSERT_FALSE(NexusTxHook::isPinned(0x1005));
    TEST_ASSERT_FALSE(NexusTxHook::isPinned(0x1006)); // no override at all
    // Re-tagging the same id unpinned (setOverrideFull) drops the pin
    NexusTxHook::setOverrideFull(0x1004, 9, 250, 5, 869.525f);
    TEST_ASSERT_FALSE(NexusTxHook::isPinned(0x1004));
    NexusTxHook::clearOverride(0x1004);
    NexusTxHook::clearOverride(0x1005);
}

// A tier packet that finds the channel busy is attempted again later under the same id, and the RX re-arm in
// between puts the main syncword back on the chip. The retry must get the tier's word again, or it goes out on the
// tier SF with the main word (in MADRID the main tier is RNode 0x12) and no Meshtastic node on that tier hears it.
static void test_txHook_retryReappliesTierSyncword(void)
{
    SfRecordingRadio radio;
    NexusTxHook hook;
    meshtastic_MeshPacket p = packetWithId(0x1007, false);
    NexusTxHook::setOverride(p.id, 7, 0x7F, 0x12);

    hook.beforeTransmit(&radio, &p); // first attempt: switch to SF7 / 0x12
    TEST_ASSERT_EQUAL_HEX8(0x12, radio.lastSetSync);
    radio.lastSetSync = 0x2B; // channel busy; the RX re-arm restores the main word
    hook.beforeTransmit(&radio, &p); // second attempt, same id, no release in between
    TEST_ASSERT_EQUAL_HEX8(0x12, radio.lastSetSync);
    hook.packetReleased(&radio, &p);
    TEST_ASSERT_EQUAL_HEX8(0x2B, radio.lastSetSync); // restored after the TX
}

// While a packet waits switched to another SF, getSF() reports that SF. Code that compares a received or tier SF
// with getSF() then mistakes the switched SF for the main one (a relay heard on SF7 while SF7 is pending was taken
// as "main" and sent untagged on SF6). homeSf() must report the configured main SF throughout.
static void test_txHook_homeSf_isMainSfWhileSwitched(void)
{
    SfRecordingRadio radio; // main SF11
    NexusTxHook hook;
    nexusTxHook = &hook; // homeSf() reads the installed hook, as in the firmware
    meshtastic_MeshPacket p = packetWithId(0x1008, false);
    NexusTxHook::setOverride(p.id, 7);

    TEST_ASSERT_EQUAL_UINT8(11, NexusTxHook::homeSf(&radio));
    hook.beforeTransmit(&radio, &p);
    TEST_ASSERT_EQUAL_UINT8(7, radio.getSF()); // the radio is switched...
    TEST_ASSERT_EQUAL_UINT8(11, NexusTxHook::homeSf(&radio)); // ...the home SF is not
    hook.packetReleased(&radio, &p);
    TEST_ASSERT_EQUAL_UINT8(11, NexusTxHook::homeSf(&radio));
    nexusTxHook = nullptr;
}

void setup()
{
    delay(10);
    delay(2000);

    initializeTestEnvironment();

    UNITY_BEGIN();
    RUN_TEST(test_txHook_pinnedWantAck_keepsOverrideForRetry);
    RUN_TEST(test_txHook_pinnedNoAck_clearedAfterTx);
    RUN_TEST(test_txHook_unpinnedWantAck_clearedAfterTx);
    RUN_TEST(test_txHook_isPinned_onlyForPinnedOverrides);
    RUN_TEST(test_txHook_retryReappliesTierSyncword);
    RUN_TEST(test_txHook_homeSf_isMainSfWhileSwitched);
    exit(UNITY_END());
}

void loop() {}
