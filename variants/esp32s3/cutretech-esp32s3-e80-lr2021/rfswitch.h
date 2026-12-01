#pragma once
#include "RadioLib.h"

// Ebyte E80-900M2212S (LR2021) internal RF switch.
//
// Taken from the vendor SDK's ral_lr20xx_bsp_get_dio_rf_switch_cfg():
//   DIO5 = RF switch, active for RX_LF and TX_HF
//   DIO6 = RF switch, active for RX_LF, TX_LF, RX_HF and TX_HF
//   DIO7 = unused (the module exposes it, but the SDK does not drive it)
//   DIO8 = radio IRQ (not an RF switch)
//
// The E80 does not follow the NiceRF matrix: this is the vendor's two-line
// table, and it is the LR2021 sibling of the E80-900M2213S LR1121 table.
static const uint32_t lr20x0_rfswitch_dio_pins[] = {RADIOLIB_LR2021_DIO5, RADIOLIB_LR2021_DIO6, RADIOLIB_NC, RADIOLIB_NC,
                                                    RADIOLIB_NC};

static const Module::RfSwitchMode_t lr20x0_rfswitch_table[] = {
    // clang-format off
    // mode               DIO5  DIO6
    {LR2021::MODE_STBY,   {LOW,  LOW}},
    {LR2021::MODE_RX,     {HIGH, HIGH}}, // sub-GHz RX
    {LR2021::MODE_TX,     {LOW,  HIGH}}, // sub-GHz TX
    {LR2021::MODE_RX_HF,  {LOW,  HIGH}}, // 2.4 GHz RX
    {LR2021::MODE_TX_HF,  {HIGH, HIGH}}, // 2.4 GHz TX
    END_OF_MODE_TABLE,
    // clang-format on
};
