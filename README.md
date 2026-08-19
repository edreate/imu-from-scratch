# imu-from-scratch

From raw sensor data to advanced sensor fusion: a complete hands-on guide to IMUs and attitude estimation, built on an ESP32-C3 and a BMI160 — no vendor SDKs, every register write traceable to a datasheet page.

## Hardware

| | |
|---|---|
| <img src="assets/images/esp32-c3-supermini-oled-front.png" width="180"> <img src="assets/images/esp32-c3-supermini-oled-back.png" width="180"> | **ESP32-C3 SuperMini** with onboard 0.42" OLED — RISC-V MCU, WiFi/BLE, native USB. [Link](https://s.click.aliexpress.com/e/_c4tAjdXp) |
| <img src="assets/images/bmi160-module-front.png" width="180"> <img src="assets/images/bmi160-module-pins.png" width="180"> | **BMI160** — 6-DoF accelerometer + gyroscope breakout. [Link](https://s.click.aliexpress.com/e/_c4MVX2mx) |

### Wiring

The C3 has a single I2C controller (`SOC_I2C_NUM == 1`) and the onboard OLED already owns it on GPIO5/6 — wired inside the PCB, so the display works with no headers soldered at all. To keep the IMU on the left-hand header (`V5 GD V3 | RX TX 2 1 0`) it therefore runs on **SPI**, which the GPIO matrix can route anywhere.

The BMI160 breakout has 12 pads: `VIN 3V3 GND SCL SDA SDO/SA0` on one side, `CS OCS INT1 INT2 SCX SDX` on the other.

| BMI160 | SuperMini | |
|---|---|---|
| `VIN` | `V3` | power in — 3.3 V |
| `3V3` | **leave unconnected** | this is the onboard regulator's *output*, not an input |
| `GND` | `GD` | |
| `SCL` | `TX` (GPIO21) | SPI clock |
| `SDA` | `RX` (GPIO20) | MOSI |
| `SDO` / `SA0` | `1` | MISO — the same pad that selects the I2C address is data-out in SPI |
| `CS` | `0` | chip select — no pull-up resistor needed, see below |
| `OCS` `INT1` `INT2` `SCX` `SDX` | unconnected | auxiliary + interrupt pins, unused here |

`TX` carries the ROM bootloader's log at reset, which is why it drives the clock and not chip-select: a glitching SCK with CS high is ignored, a glitching CS is not.

CS does float for the few hundred milliseconds between power-on and `setup()`, so the sensor may latch garbage from that bootloader chatter. A pull-up would prevent it, but none is required: `setup()` drives CS high on its first line, and `BMI160::begin()` soft-resets the chip before configuring it, which clears anything that got in. Every wire in the table above is a plain jumper.

`OCS`, `SCX` and `SDX` belong to the BMI160's *secondary* interface, which exists so the chip can act as a bus master to an external magnetometer and present itself as 9-DoF. There is no magnetometer here, the firmware never enables that interface, and so those pins are never exercised — leave them unconnected. If the chip ID ever reads back unreliably, tying `OCS` to 3V3 (which selects the aux interface's I2C protocol, and is safe because we never make it an output) is the first thing to try.

GPIO2 stays free. It is a strapping pin — a device holding it low at reset stops the board booting — and it is the natural home for `INT1` later, with a pull-up.

<details>
<summary>Sharing the display's I2C bus instead</summary>

If you would rather solder the right-hand header and hang the IMU off the OLED's bus, the driver takes a `TwoWire`:

```cpp
BMI160 imu(Wire, BMI160::kAddrLow);
```

Then `SCL`→GPIO6, `SDA`→GPIO5, `CS`→3V3 (**must** be high or the chip switches to SPI and stops answering I2C), and `SA0`→GND for address `0x68` (3V3 gives `0x69`).

</details>

A successful `make dev` reports:

```
I2C scan:
  0x3C                                  <- onboard OLED
BMI160 online over SPI (chip id 0xD1)
```

## Quick start

```bash
make setup     # one-time: local .venv + PlatformIO
make deps      # fetch the ESP32 toolchain and libraries
make dev       # build, flash, then open the serial monitor
```

Everything lives inside the repo — `make distclean` removes the toolchain and puts the tree back to a fresh clone.

## Make targets

| | |
|---|---|
| `setup` / `deps` | install PlatformIO, then the platform + libraries |
| `build` / `size` / `check` | compile, report flash+RAM usage, run cppcheck |
| `upload` / `dev` | flash the board, or flash and monitor |
| `monitor` / `log` | serial monitor; `log` timestamps every line into `logs/` |
| `ports` / `reset` / `erase` | list serial devices, reset the board, wipe flash |
| `clean` / `distclean` | drop build artifacts, or everything generated |

The serial port defaults to `/dev/cu.usbmodem1101`; override it per call with `make dev PORT=/dev/cu.usbmodemXXXX`.

## Layout

```
platformio.ini        board, framework and library pins
include/board_pins.h  pin map for the SuperMini + OLED
lib/BMI160/           register-level BMI160 driver (I2C + SPI), from scratch
src/main.cpp          current stage
tools/serial_monitor.py  timestamped capture to logs/
```

## Stages

- [x] **0 — bring-up:** I2C scan, OLED hello, raw accel/gyro over serial
- [ ] 1 — calibration: bias, scale, temperature
- [ ] 2 — orientation from accelerometer + gyroscope alone
- [ ] 3 — complementary filter
- [ ] 4 — Madgwick / Mahony
- [ ] 5 — Kalman and error-state EKF

