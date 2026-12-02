// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Jennifer Sanchez
//
// Pins the external QSPI flash layout and the OxiOTA header in
// src/platform/nrf52/NexusExtLayout.h, which NexusExtStorage.cpp uses to place
// the raw OxiOTA partition and the /ext and /secondary LittleFS partitions.
//
// Why: the partitions are addressed by offset, so a size or order change moves
// every partition after it and the nodes in the field stop mounting their files.
// The sizes are Jenny's (2026-12-02): 2 MB = 1M OxiOTA + 256K + 768K,
// 8 MB = 1M + 512K + 6.5M, any other size above 1 MB = 1M then 1/4 + 3/4 of the rest.
// The OxiOTA header is read by whatever writes the OTA image, so its bytes are
// a wire format: "OxiOTA", two zero bytes, version u32 LE, length u32 LE.
//
// Regressions caught: a changed size or swapped partitions (the layout tests),
// partitions that overlap or leave the chip (the sum checks), big-endian or
// shifted header fields, a header that ignores its magic, and a blank (0xFF)
// header read as a valid one, which would stop Nexus writing the v0 header.

#include "Arduino.h"
#include "TestUtil.h"
#include "platform/nrf52/NexusExtLayout.h"
#include <unity.h>

using namespace nexus::extlayout;

void setUp(void) {}
void tearDown(void) {}

static void test_layout_2MB_is1MOta256KExt768KSec(void)
{
    const Layout l = layoutFor(2 * MB);
    TEST_ASSERT_EQUAL_UINT32(1 * MB, l.otaBytes);
    TEST_ASSERT_EQUAL_UINT32(256 * KB, l.extBytes);
    TEST_ASSERT_EQUAL_UINT32(768 * KB, l.secBytes);
}

static void test_layout_8MB_is1MOta512KExt6p5MSec(void)
{
    const Layout l = layoutFor(8 * MB);
    TEST_ASSERT_EQUAL_UINT32(1 * MB, l.otaBytes);
    TEST_ASSERT_EQUAL_UINT32(512 * KB, l.extBytes);
    TEST_ASSERT_EQUAL_UINT32(6 * MB + 512 * KB, l.secBytes);
}

static void test_layout_otherSizes_1MOtaThenQuarterAndRest(void)
{
    // 4 MB: 3 MB left after OxiOTA, 768K + 2304K.
    Layout l = layoutFor(4 * MB);
    TEST_ASSERT_EQUAL_UINT32(1 * MB, l.otaBytes);
    TEST_ASSERT_EQUAL_UINT32(768 * KB, l.extBytes);
    TEST_ASSERT_EQUAL_UINT32(2304 * KB, l.secBytes);
    // 16 MB: 15 MB left, 3840K + 11520K.
    l = layoutFor(16 * MB);
    TEST_ASSERT_EQUAL_UINT32(1 * MB, l.otaBytes);
    TEST_ASSERT_EQUAL_UINT32(3840 * KB, l.extBytes);
    TEST_ASSERT_EQUAL_UINT32(11520 * KB, l.secBytes);
}

static void test_layout_1MBOrLess_noOtaQuarterAndRest(void)
{
    Layout l = layoutFor(1 * MB);
    TEST_ASSERT_EQUAL_UINT32(0, l.otaBytes);
    TEST_ASSERT_EQUAL_UINT32(256 * KB, l.extBytes);
    TEST_ASSERT_EQUAL_UINT32(768 * KB, l.secBytes);
    l = layoutFor(0);
    TEST_ASSERT_EQUAL_UINT32(0, l.otaBytes + l.extBytes + l.secBytes);
}

static void test_layout_everySize_fitsChipAndIs4KAligned(void)
{
    const uint32_t sizes[] = {512 * KB, 1 * MB, 1 * MB + 4 * KB, 2 * MB, 3 * MB, 4 * MB, 8 * MB, 16 * MB, 32 * MB};
    for (uint32_t cap : sizes) {
        const Layout l = layoutFor(cap);
        TEST_ASSERT_TRUE(l.otaBytes + l.extBytes + l.secBytes <= cap);
        TEST_ASSERT_EQUAL_UINT32(0, l.otaBytes % ALIGN);
        TEST_ASSERT_EQUAL_UINT32(0, l.extBytes % ALIGN);
        TEST_ASSERT_EQUAL_UINT32(0, l.secBytes % ALIGN);
    }
}

static void test_otaHeader_encodesMagicPadAndLittleEndianFields(void)
{
    uint8_t h[OTA_HEADER_LEN];
    encodeOtaHeader(0x04030201, 0x0D0C0B0A, h);
    const uint8_t want[OTA_HEADER_LEN] = {'O', 'x', 'i', 'O', 'T', 'A', 0, 0, 0x01, 0x02, 0x03, 0x04, 0x0A, 0x0B, 0x0C, 0x0D};
    TEST_ASSERT_EQUAL_UINT8_ARRAY(want, h, OTA_HEADER_LEN);
}

static void test_otaHeader_v0Len0_roundTrips(void)
{
    uint8_t h[OTA_HEADER_LEN];
    encodeOtaHeader(0, 0, h);
    uint32_t v = 99, len = 99;
    TEST_ASSERT_EQUAL(OtaHeader::Valid, parseOtaHeader(h, &v, &len));
    TEST_ASSERT_EQUAL_UINT32(0, v);
    TEST_ASSERT_EQUAL_UINT32(0, len);
    encodeOtaHeader(7, 912345, h);
    TEST_ASSERT_EQUAL(OtaHeader::Valid, parseOtaHeader(h, &v, &len));
    TEST_ASSERT_EQUAL_UINT32(7, v);
    TEST_ASSERT_EQUAL_UINT32(912345, len);
}

static void test_otaHeader_erasedFlashIsBlank(void)
{
    uint8_t h[OTA_HEADER_LEN];
    memset(h, 0xFF, sizeof(h));
    TEST_ASSERT_EQUAL(OtaHeader::Blank, parseOtaHeader(h, nullptr, nullptr));
}

static void test_otaHeader_wrongMagicOrPadIsOther(void)
{
    uint8_t h[OTA_HEADER_LEN];
    encodeOtaHeader(0, 0, h);
    h[5] = 'a'; // "OxiOTa"
    TEST_ASSERT_EQUAL(OtaHeader::Other, parseOtaHeader(h, nullptr, nullptr));
    encodeOtaHeader(0, 0, h);
    h[7] = 1;
    TEST_ASSERT_EQUAL(OtaHeader::Other, parseOtaHeader(h, nullptr, nullptr));
    // One programmed byte in otherwise erased flash: neither blank nor ours.
    memset(h, 0xFF, sizeof(h));
    h[15] = 0x00;
    TEST_ASSERT_EQUAL(OtaHeader::Other, parseOtaHeader(h, nullptr, nullptr));
}

void setup()
{
    initializeTestEnvironment();
    UNITY_BEGIN();
    RUN_TEST(test_layout_2MB_is1MOta256KExt768KSec);
    RUN_TEST(test_layout_8MB_is1MOta512KExt6p5MSec);
    RUN_TEST(test_layout_otherSizes_1MOtaThenQuarterAndRest);
    RUN_TEST(test_layout_1MBOrLess_noOtaQuarterAndRest);
    RUN_TEST(test_layout_everySize_fitsChipAndIs4KAligned);
    RUN_TEST(test_otaHeader_encodesMagicPadAndLittleEndianFields);
    RUN_TEST(test_otaHeader_v0Len0_roundTrips);
    RUN_TEST(test_otaHeader_erasedFlashIsBlank);
    RUN_TEST(test_otaHeader_wrongMagicOrPadIsOther);
    exit(UNITY_END());
}

void loop() {}
