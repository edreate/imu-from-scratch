#pragma once

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>

// A deliberately small, register-level BMI160 driver: no vendor SDK, no magic.
// Every write below maps to a line in the Bosch BMI160 datasheet (rev 1.2),
// which is the whole point of this repository.
//
// The chip speaks both I2C and SPI. Construct it with a TwoWire to share the
// onboard OLED's bus, or with an SPIClass to hang it off the ESP32-C3's other
// header — the register layer above is identical either way.
class BMI160 {
 public:
  struct Sample {
    float ax, ay, az;  // g
    float gx, gy, gz;  // deg/s
    uint32_t t_us;     // sensor time, 39 us ticks folded into microseconds
  };

  static constexpr uint8_t kAddrLow = 0x68;   // SDO -> GND
  static constexpr uint8_t kAddrHigh = 0x69;  // SDO -> VDD
  static constexpr uint8_t kChipId = 0xD1;
  static constexpr uint32_t kSpiMaxHz = 10000000;  // datasheet ceiling

  explicit BMI160(TwoWire &bus, uint8_t addr = kAddrLow)
      : transport_(Transport::kI2c), wire_(&bus), addr_(addr) {}

  BMI160(SPIClass &bus, int cs_pin, uint32_t hz = 8000000)
      : transport_(Transport::kSpi), spi_(&bus), cs_(cs_pin), spi_hz_(hz) {}

  // Soft-reset, wake accel + gyro into normal mode, apply the default
  // +-4 g / +-500 dps ranges at 100 Hz. Returns false if the chip ID is wrong.
  bool begin();

  bool readSample(Sample &out);

  uint8_t chipId();
  bool usingSpi() const { return transport_ == Transport::kSpi; }
  uint8_t address() const { return addr_; }

  // Raw register access, exposed so the tutorials can poke at the datasheet.
  bool writeReg(uint8_t reg, uint8_t value);
  bool readRegs(uint8_t reg, uint8_t *buf, size_t len);

 private:
  enum class Transport { kI2c, kSpi };

  bool i2cWrite(uint8_t reg, uint8_t value);
  bool i2cRead(uint8_t reg, uint8_t *buf, size_t len);
  void spiWrite(uint8_t reg, uint8_t value);
  void spiRead(uint8_t reg, uint8_t *buf, size_t len);

  Transport transport_;
  TwoWire *wire_ = nullptr;
  SPIClass *spi_ = nullptr;
  uint8_t addr_ = kAddrLow;
  int cs_ = -1;
  uint32_t spi_hz_ = 0;
  float acc_scale_ = 0.0f;  // LSB -> g
  float gyr_scale_ = 0.0f;  // LSB -> deg/s
};
