// Stage 0 — board bring-up.
//
// Scans the I2C bus, greets you on the onboard OLED, and streams raw BMI160
// accelerometer + gyroscope readings over USB serial. If the IMU is not wired
// up yet the sketch keeps running and says so, so the board can be verified
// on its own first.

#include <Arduino.h>
#include <SPI.h>
#include <U8g2lib.h>
#include <Wire.h>

#include "BMI160.h"
#include "board_pins.h"

namespace {

U8G2_SSD1306_72X40_ER_F_HW_I2C display(U8G2_R0, U8X8_PIN_NONE);
SPIClass imu_spi(FSPI);
BMI160 imu(imu_spi, IMU_CS, IMU_SPI_HZ);

bool imu_ready = false;
uint32_t last_print_ms = 0;

void ledWrite(bool on) {
  digitalWrite(LED_PIN, LED_ACTIVE_LOW ? !on : on);
}

void scanI2c() {
  Serial.println("I2C scan:");
  int found = 0;
  for (uint8_t addr = 0x08; addr < 0x78; ++addr) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  0x%02X\n", addr);
      ++found;
    }
  }
  if (found == 0) Serial.println("  (nothing responded — check wiring)");
}

void showStatus(const char *line1, const char *line2) {
  display.clearBuffer();
  display.setFont(u8g2_font_5x8_tr);
  display.drawStr(0, 8, line1);
  display.drawStr(0, 18, line2);
  display.sendBuffer();
}

}  // namespace

void setup() {
  // Deselect the IMU before anything else. Until this runs, CS floats and the
  // ROM bootloader's log on GPIO21 is clocking noise at the sensor — harmless,
  // because BMI160::begin() soft-resets whatever state that left behind, but
  // there is no reason to leave the window open any longer than necessary.
  pinMode(IMU_CS, OUTPUT);
  digitalWrite(IMU_CS, HIGH);

  Serial.begin(SERIAL_BAUD);
  pinMode(LED_PIN, OUTPUT);
  ledWrite(false);

  const uint32_t started = millis();
  while (!Serial && millis() - started < 2000) delay(10);

  Wire.begin(SDA_PIN, SCL_PIN, I2C_HZ);
  imu_spi.begin(IMU_SCK, IMU_MISO, IMU_MOSI, IMU_CS);

  Serial.println();
  Serial.println("imu-from-scratch — stage 0: bring-up");
  scanI2c();

  display.begin();
  display.setContrast(255);
  showStatus("imu-from", "scratch");

  imu_ready = imu.begin();
  if (imu_ready) {
    Serial.printf("BMI160 online over SPI (chip id 0x%02X)\n", imu.chipId());
    Serial.println("ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps");
  } else {
    Serial.println("BMI160 not responding — running display-only.");
    Serial.println("  SPI: SCK=21(TX) MOSI=20(RX) MISO=1 CS=0");
    showStatus("no IMU", "check wires");
  }
}

void loop() {
  if (!imu_ready) {
    ledWrite((millis() / 500) % 2 == 0);
    delay(20);
    return;
  }

  BMI160::Sample s;
  if (!imu.readSample(s)) {
    delay(10);
    return;
  }

  // 20 Hz is plenty for eyeballing; the sensor itself samples at 100 Hz.
  if (millis() - last_print_ms >= 50) {
    last_print_ms = millis();
    Serial.printf("%.3f,%.3f,%.3f,%.2f,%.2f,%.2f\n", s.ax, s.ay, s.az, s.gx,
                  s.gy, s.gz);

    char l1[24], l2[24];
    snprintf(l1, sizeof(l1), "a %.2f %.2f", s.ax, s.ay);
    snprintf(l2, sizeof(l2), "g %.0f %.0f", s.gx, s.gy);
    showStatus(l1, l2);
    ledWrite((millis() / 1000) % 2 == 0);
  }
  delay(5);
}
