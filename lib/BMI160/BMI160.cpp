#include "BMI160.h"

namespace {

// Register map — BMI160 datasheet section 2.11.
constexpr uint8_t REG_CHIP_ID = 0x00;
constexpr uint8_t REG_DATA_GYR_X = 0x0C;  // gyro x..z then accel x..z, 12 bytes
constexpr uint8_t REG_ACC_CONF = 0x40;
constexpr uint8_t REG_ACC_RANGE = 0x41;
constexpr uint8_t REG_GYR_CONF = 0x42;
constexpr uint8_t REG_GYR_RANGE = 0x43;
constexpr uint8_t REG_CMD = 0x7E;
constexpr uint8_t REG_SPI_DUMMY = 0x7F;  // read once to latch SPI mode

constexpr uint8_t CMD_SOFTRESET = 0xB6;
constexpr uint8_t CMD_ACC_NORMAL = 0x11;
constexpr uint8_t CMD_GYR_NORMAL = 0x15;

// 0x28 = normal filter (bwp=0b010) + 100 Hz ODR (0b1000).
constexpr uint8_t CONF_100HZ = 0x28;
constexpr uint8_t ACC_RANGE_4G = 0x05;
constexpr uint8_t GYR_RANGE_500DPS = 0x02;

constexpr uint8_t SPI_READ_BIT = 0x80;  // MSB of the address selects a read

int16_t le16(const uint8_t *p) {
  return static_cast<int16_t>(static_cast<uint16_t>(p[0]) |
                              (static_cast<uint16_t>(p[1]) << 8));
}

}  // namespace

// ---------------------------------------------------------------- transport

bool BMI160::i2cWrite(uint8_t reg, uint8_t value) {
  wire_->beginTransmission(addr_);
  wire_->write(reg);
  wire_->write(value);
  return wire_->endTransmission() == 0;
}

bool BMI160::i2cRead(uint8_t reg, uint8_t *buf, size_t len) {
  wire_->beginTransmission(addr_);
  wire_->write(reg);
  if (wire_->endTransmission(false) != 0) return false;
  if (wire_->requestFrom(addr_, static_cast<uint8_t>(len)) != len) return false;
  for (size_t i = 0; i < len; ++i) buf[i] = wire_->read();
  return true;
}

void BMI160::spiWrite(uint8_t reg, uint8_t value) {
  spi_->beginTransaction(SPISettings(spi_hz_, MSBFIRST, SPI_MODE0));
  digitalWrite(cs_, LOW);
  spi_->transfer(reg & ~SPI_READ_BIT);
  spi_->transfer(value);
  digitalWrite(cs_, HIGH);
  spi_->endTransaction();
}

void BMI160::spiRead(uint8_t reg, uint8_t *buf, size_t len) {
  spi_->beginTransaction(SPISettings(spi_hz_, MSBFIRST, SPI_MODE0));
  digitalWrite(cs_, LOW);
  spi_->transfer(reg | SPI_READ_BIT);
  for (size_t i = 0; i < len; ++i) buf[i] = spi_->transfer(0x00);
  digitalWrite(cs_, HIGH);
  spi_->endTransaction();
}

bool BMI160::writeReg(uint8_t reg, uint8_t value) {
  if (transport_ == Transport::kSpi) {
    spiWrite(reg, value);
    return true;  // SPI gives us no acknowledge to check
  }
  return i2cWrite(reg, value);
}

bool BMI160::readRegs(uint8_t reg, uint8_t *buf, size_t len) {
  if (transport_ == Transport::kSpi) {
    spiRead(reg, buf, len);
    return true;
  }
  return i2cRead(reg, buf, len);
}

// ------------------------------------------------------------------ driver

uint8_t BMI160::chipId() {
  uint8_t id = 0;
  return readRegs(REG_CHIP_ID, &id, 1) ? id : 0;
}

bool BMI160::begin() {
  if (transport_ == Transport::kSpi) {
    pinMode(cs_, OUTPUT);
    digitalWrite(cs_, HIGH);
    if (spi_hz_ > kSpiMaxHz) spi_hz_ = kSpiMaxHz;
  }

  // The chip listens on I2C after every reset — power-on *and* soft — and only
  // commits to SPI when it sees a rising edge on CSB. So the dummy read has to
  // happen twice: once to get into SPI mode at all, and again afterwards
  // because the soft reset drops it straight back to I2C.
  uint8_t scratch = 0;
  if (transport_ == Transport::kSpi) {
    readRegs(REG_SPI_DUMMY, &scratch, 1);
    delay(1);
  }

  writeReg(REG_CMD, CMD_SOFTRESET);
  delay(20);

  if (transport_ == Transport::kSpi) {
    readRegs(REG_SPI_DUMMY, &scratch, 1);
    delay(1);
  }

  if (chipId() != kChipId) return false;

  // The PMU needs the command register to settle between mode changes;
  // the datasheet quotes 3.8 ms for the accel and 80 ms for the gyro.
  writeReg(REG_CMD, CMD_ACC_NORMAL);
  delay(10);
  writeReg(REG_CMD, CMD_GYR_NORMAL);
  delay(100);

  writeReg(REG_ACC_CONF, CONF_100HZ);
  writeReg(REG_ACC_RANGE, ACC_RANGE_4G);
  writeReg(REG_GYR_CONF, CONF_100HZ);
  writeReg(REG_GYR_RANGE, GYR_RANGE_500DPS);
  delay(10);

  acc_scale_ = 4.0f / 32768.0f;    // +-4 g over a signed 16-bit range
  gyr_scale_ = 500.0f / 32768.0f;  // +-500 deg/s
  return true;
}

bool BMI160::readSample(Sample &out) {
  uint8_t raw[15];  // gyro(6) + accel(6) + sensortime(3), one burst read
  if (!readRegs(REG_DATA_GYR_X, raw, sizeof(raw))) return false;

  out.gx = le16(raw + 0) * gyr_scale_;
  out.gy = le16(raw + 2) * gyr_scale_;
  out.gz = le16(raw + 4) * gyr_scale_;
  out.ax = le16(raw + 6) * acc_scale_;
  out.ay = le16(raw + 8) * acc_scale_;
  out.az = le16(raw + 10) * acc_scale_;

  const uint32_t ticks = static_cast<uint32_t>(raw[12]) |
                         (static_cast<uint32_t>(raw[13]) << 8) |
                         (static_cast<uint32_t>(raw[14]) << 16);
  out.t_us = ticks * 39;  // 1 tick = 39 us
  return true;
}
