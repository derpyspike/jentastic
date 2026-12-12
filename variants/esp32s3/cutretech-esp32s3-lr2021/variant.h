#ifndef _VARIANT_CUTRETECH_ESP32S3_LR2021_
#define _VARIANT_CUTRETECH_ESP32S3_LR2021_

// CutreTech ESP32-S3 carrier with a NiceRF LR2021 module.
// Same physical pinout as cutretech-esp32s3; only the radio chip changes from
// SX1262/SX1268 to LR2021.

#define HAS_GPS 0

// UART0 not routed to the header: serial is USB CDC. D6/D7 are I2C (screen, sensors),
// except in the -noi2c env, which leaves them as unused inputs (see variant.cpp).
#ifndef CUTRETECH_NO_I2C
#define I2C_SDA 43 // D6
#define I2C_SCL 44 // D7
#endif

#define LED_POWER 21
#define LED_STATE_ON 0 // Active LOW on Seeed XIAO ESP32-S3

// User button on D0 to GND (no battery sense: D0 was the battery ADC pin).
#define BUTTON_PIN 1 // D0
#define BUTTON_NEED_PULLUP

#define USE_LR2021

// SPI pins for the LoRa module (same cutretech wiring).
#define LORA_SCK 7
#define LORA_MOSI 9
#define LORA_MISO 8
#define LORA_CS 5

// LR2021 radio control pins.
#define LORA_DIO1 2 // IRQ
#define LORA_RESET 3
#define LORA_BUSY 4

#define LR2021_IRQ_PIN LORA_DIO1
#define LR2021_NRESET_PIN LORA_RESET
#define LR2021_BUSY_PIN LORA_BUSY
#define LR2021_SPI_NSS_PIN LORA_CS
#define LR2021_SPI_SCK_PIN LORA_SCK
#define LR2021_SPI_MOSI_PIN LORA_MOSI
#define LR2021_SPI_MISO_PIN LORA_MISO

// NiceRF LoRa2021F33-2G4: IRQ on DIO9 (vendor demo); DIO5..DIO8 are the
// module's internal RF switch.
#define LR2021_IRQ_DIO_NUM 9
#define LR2021_DIO_AS_RF_SWITCH
#define LR2021_DIO3_TCXO_VOLTAGE 3.3

#endif
