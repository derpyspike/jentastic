#pragma once

#include <cstdint>

constexpr bool isLr20x0HighBand(float frequencyMHz)
{
    return frequencyMHz > 1500.0f;
}

// Band the board LF PA table (LR2021_CUSTOM_PA_TABLE) is calibrated for; elsewhere RadioLib's default table applies.
constexpr bool isLr20x0CustomLfPaBand(float frequencyMHz)
{
    return frequencyMHz >= 500.0f && frequencyMHz <= 1000.0f;
}

constexpr bool isLr20x0BandHop(float previousMHz, float requestedMHz)
{
    return previousMHz > 0.0f && requestedMHz > 0.0f && isLr20x0HighBand(previousMHz) != isLr20x0HighBand(requestedMHz);
}

// Path taken by LR20x0Interface::reconfigure() for a frequency change.
enum class Lr20x0ReconfigurePath : uint8_t { Incremental, FullBegin };

constexpr Lr20x0ReconfigurePath lr20x0ReconfigurePath(float previousMHz, float requestedMHz)
{
    return isLr20x0BandHop(previousMHz, requestedMHz) ? Lr20x0ReconfigurePath::FullBegin : Lr20x0ReconfigurePath::Incremental;
}

// GetLoraPacketStatus (0x022A) data bytes, after the status: RadioLib decodes 0-5, freq_offset is 6-8.
constexpr uint8_t LR2021_LORA_PACKET_STATUS_LEN = 9;

// freq_offset from GetLoraPacketStatus data bytes 6-8 (LR20xx datasheet Rev 2.2, 9.9.9): "Frequency error in Hz as a
// signed 24-bit integer", MSB first, latched per packet at RxDone. No scaling, unlike the SX126x register read.
constexpr int32_t lr2021LoraFreqOffsetHz(const uint8_t *status)
{
    return (int32_t)(((uint32_t)status[6] << 16) | ((uint32_t)status[7] << 8) | status[8]) -
           ((status[6] & 0x80) ? (int32_t)0x1000000 : 0);
}
