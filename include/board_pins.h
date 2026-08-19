#pragma once

#include <stdint.h>

// Pin map for the ESP32-C3 SuperMini with the onboard 0.42" OLED.
// This is the one place to re-map hardware; nothing else hardcodes a pin.
//
// The C3 has exactly one I2C controller (SOC_I2C_NUM == 1) and the onboard
// display already owns it on GPIO5/6 — those run inside the PCB, so the
// display works whether or not the right-hand header is populated. The IMU
// therefore goes on SPI, which the GPIO matrix routes to the left-hand
// header alone: V5 GD V3 | RX(20) TX(21) 2 1 0.

// ---- onboard OLED: hardware I2C ----
// Named *_PIN because Arduino already defines SDA and SCL as macros.
constexpr int SDA_PIN = 5;
constexpr int SCL_PIN = 6;
constexpr uint32_t I2C_HZ = 400000;
constexpr uint8_t OLED_ADDR = 0x3C;
constexpr int OLED_WIDTH = 72;   // a 72x40 window inside a 128x64 SSD1306
constexpr int OLED_HEIGHT = 40;

// ---- BMI160: hardware SPI, left-hand header only ----
// TX carries the ROM bootloader's log at reset, so it drives the clock rather
// than chip-select: a glitching SCK with CS high is ignored, a glitching CS
// is not.
constexpr int IMU_SCK = 21;   // header pin "TX"
constexpr int IMU_MOSI = 20;  // header pin "RX"  -> BMI160 SDA
constexpr int IMU_MISO = 1;   // header pin "1"   -> BMI160 SDO
constexpr int IMU_CS = 0;     // header pin "0"   -> BMI160 CS
constexpr uint32_t IMU_SPI_HZ = 8000000;

// GPIO2 is free on purpose: it is a C3 strapping pin, and anything holding it
// low at reset stops the board booting. Natural home for INT1 later.
constexpr int IMU_INT1 = 2;

// ---- onboard LED ----
constexpr int LED_PIN = 8;
constexpr bool LED_ACTIVE_LOW = true;

constexpr uint32_t SERIAL_BAUD = 115200;
