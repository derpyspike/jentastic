#ifndef _VARIANT_PROMICRO_DIY_NICERF_LR2021_
#define _VARIANT_PROMICRO_DIY_NICERF_LR2021_

/** Master clock frequency */
#define VARIANT_MCK (64000000ul)

#define USE_LFRC // Board uses RC for LF

#define PROMICRO_DIY_NICERF_LR2021

/*----------------------------------------------------------------------------
 *        Headers
 *----------------------------------------------------------------------------*/

#include "WVariant.h"

#ifdef __cplusplus
extern "C" {
#endif // __cplusplus

/*
NRF52 PRO MICRO PIN ASSIGNMENT - NiceRF LR2021 Edition

Based on the NiceRF LR1121 Pro-Micro variant. The NiceRF LR2021 shares the
same Pro-Micro footprint and SPI/control pinout; the radio driver and the
internal RF-switch table differ.
*/

// Number of pins defined in PinDescription array
#define PINS_COUNT (48)
#define NUM_DIGITAL_PINS (48)
#define NUM_ANALOG_INPUTS (1)
#define NUM_ANALOG_OUTPUTS (0)

// Pin 13 enables 3.3V periphery.
#define PIN_3V3_EN (0 + 13) // P0.13

// Analog pins
#define BATTERY_PIN (0 + 31) // P0.31 Battery ADC
#define ADC_CHANNEL ADC1_GPIO4_CHANNEL
#define ADC_RESOLUTION 14
#define BATTERY_SENSE_RESOLUTION_BITS 12
#define BATTERY_SENSE_RESOLUTION 4096.0
#define VBAT_MV_PER_LSB (0.73242188F)
#define VBAT_DIVIDER (0.6F)
#define VBAT_DIVIDER_COMP (1.73)
#define REAL_VBAT_MV_PER_LSB (VBAT_DIVIDER_COMP * VBAT_MV_PER_LSB)
#undef AREF_VOLTAGE
#define AREF_VOLTAGE 3.0
#define VBAT_AR_INTERNAL AR_INTERNAL_3_0
#define ADC_MULTIPLIER VBAT_DIVIDER_COMP
#define VBAT_RAW_TO_SCALED(x) (REAL_VBAT_MV_PER_LSB * x)

// WIRE IC AND IIC PINS
#define WIRE_INTERFACES_COUNT 1
#define PIN_WIRE_SDA (32 + 4) // P1.04
#define PIN_WIRE_SCL (0 + 11) // P0.11

// LED
#define PIN_LED1 (0 + 15) // P0.15
#define LED_BLUE PIN_LED1
#define LED_STATE_ON 1 // State when LED is lit

// Button
#define BUTTON_PIN (32 + 0) // P1.00

// GPS
#define GPS_TX_PIN (0 + 20) // P0.20
#define GPS_RX_PIN (0 + 22) // P0.22
#define PIN_GPS_EN (0 + 24) // P0.24
#define GPS_UBLOX

// UART interfaces
#define PIN_SERIAL1_TX GPS_TX_PIN
#define PIN_SERIAL1_RX GPS_RX_PIN
#define PIN_SERIAL2_RX (0 + 6) // P0.06
#define PIN_SERIAL2_TX (0 + 8) // P0.08

// SPI interfaces
#define SPI_INTERFACES_COUNT 1
#define PIN_SPI_MISO (0 + 2)   // P0.02
#define PIN_SPI_MOSI (32 + 15) // P1.15
#define PIN_SPI_SCK (32 + 11)  // P1.11

#define LORA_MISO PIN_SPI_MISO
#define LORA_MOSI PIN_SPI_MOSI
#define LORA_SCK PIN_SPI_SCK
#define LORA_CS (32 + 13) // P1.13

// Common LoRa pins for compatibility with other modules (only the LR2021 is used)
#define LORA_RESET (0 + 9) // P0.09 NRST
#define LORA_BUSY (0 + 29) // P0.29 BUSY
#define LORA_DIO1 (0 + 10) // P0.10 IRQ

// LR2021 CONFIG
#define USE_LR2021
#define LR2021_IRQ_PIN LORA_DIO1
// NiceRF routes the module IRQ pin from DIO9; RadioLib defaults to DIO5, which
// is the 2.4 GHz LNA switch on this module.
#define LR2021_IRQ_DIO_NUM 9
#define LR2021_NRESET_PIN LORA_RESET
#define LR2021_BUSY_PIN LORA_BUSY
#define LR2021_SPI_NSS_PIN LORA_CS
#define LR2021_SPI_SCK_PIN LORA_SCK
#define LR2021_SPI_MOSI_PIN LORA_MOSI
#define LR2021_SPI_MISO_PIN LORA_MISO

// The NiceRF LR2021 module uses its internal RF switch on DIO5..DIO8.
#define LR2021_DIO_AS_RF_SWITCH
// The LR11x0 interface is still compiled into the same translation unit by
// InterfacesTemplates.cpp; without this it would define a second fallback
// rfswitch_table and clash with the LR2021 one. Both interfaces then share
// the same rfswitch.h.
#define LR11X0_DIO_AS_RF_SWITCH

// NiceRF demo code sets LR20XX_SYSTEM_TCXO_CTRL_3_3V for the LR2021 module.
#define LR2021_DIO3_TCXO_VOLTAGE 3.3

// Safe limits for the NiceRF module; adjust only with the module datasheet.
#ifndef LR2021_MAX_POWER
#define LR2021_MAX_POWER 22
#endif
#ifndef LR2021_MAX_POWER_HF
#define LR2021_MAX_POWER_HF 12
#endif

#ifdef __cplusplus
}
#endif

#endif
