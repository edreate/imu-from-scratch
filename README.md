# imu-from-scratch

Learn how phones, drones and game controllers know which way is up — by
building it yourself. A motion sensor and a tiny computer stream live numbers
to your machine, and step by step those numbers become a real orientation
estimate. No vendor SDKs; every register write traceable to a datasheet page.

No electronics experience needed, and **no soldering**: every connection is a
plain jumper wire.

![How it all fits together](docs/diagrams/system-overview.svg)

## What you need

| | | |
|---|---|---|
| <img src="assets/images/esp32-c3-supermini-oled-front.png" width="160"> <img src="assets/images/esp32-c3-supermini-oled-back.png" width="160"> | **ESP32-C3 SuperMini** with onboard 0.42" OLED | [link](https://s.click.aliexpress.com/e/_c4tAjdXp) |
| <img src="assets/images/bmi160-module-front.png" width="160"> <img src="assets/images/bmi160-module-pins.png" width="160"> | **BMI160** — accelerometer + gyroscope breakout | [link](https://s.click.aliexpress.com/e/_c4MVX2mx) |
| | 6 female-to-female jumper wires | |
| | USB-C cable — must be a **data** cable, not charge-only | |

## Before you start

You need `python3` and `make` on your machine (both preinstalled on macOS and
most Linux distros).

- **macOS** — nothing else to do. The board shows up as `/dev/cu.usbmodem*`.
- **Linux** — add yourself to the serial-port group once, then log out and
  back in: `sudo usermod -a -G dialout $USER`. The board shows up as
  `/dev/ttyACM0`.
- **Windows** — use WSL2 with [usbipd](https://learn.microsoft.com/windows/wsl/connect-usb)
  to pass the USB device through, or use the
  [PlatformIO IDE](https://platformio.org/install/ide?install=vscode) directly.

## Wire it up

![Wiring: 6 jumper wires](docs/diagrams/wiring.svg)

| BMI160 | SuperMini | |
|---|---|---|
| `VIN` | `V3` | power in — 3.3 V |
| `3V3` | **leave unconnected** | this is the onboard regulator's *output*, not an input |
| `GND` | `GD` | |
| `SCL` | `TX` (GPIO21) | SPI clock |
| `SDA` | `RX` (GPIO20) | MOSI |
| `SDO` / `SA0` | `1` | MISO |
| `CS` | `0` | chip select |
| `OCS` `INT1` `INT2` `SCX` `SDX` | unconnected | unused here |

Curious why these exact pins, and why SPI instead of I2C? The full reasoning
lives in [docs/wiring-notes.md](docs/wiring-notes.md).

## Install and flash

```bash
make setup     # one-time: creates a local .venv with all the tools
make deps      # one-time: downloads the ESP32 toolchain and libraries
make dev       # build, flash the board, then open the serial monitor
```

Everything installs inside this folder — nothing touches your system.
`make distclean` puts it back to a fresh clone.

## What you should see

A successful `make dev` prints:

```
I2C scan:
  0x3C                                  <- onboard OLED
BMI160 online over SPI (chip id 0xD1)
ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps
0.012,-0.004,1.002,0.31,-0.24,0.08
...
```

Those six numbers are the sensor speaking, 20 times a second: acceleration on
three axes (in g) and rotation rate on three axes (in °/s). With the board
resting flat, `az` reads about **1.0** — that's gravity. Tilt the board and
watch that 1.0 trade places between the axes. The gyro values sit near zero
until you actually rotate the board.

## Watch it live

```bash
make plot
```

![The plotter in five steps](docs/diagrams/serial-plotter-simple.svg)

A window opens with one live graph per signal. Tap the board, shake it, tilt
it — you'll see it instantly. Press **space** to pause; close the window to
quit.

Two extra graphs appear alongside the raw ones: **roll** and **pitch**, the
board's actual tilt in degrees. They come from a *complementary filter* — the
first real piece of sensor fusion in this project. Hold the board still for
one second after the window opens so it can measure the gyro's bias.

![How the complementary filter works](docs/diagrams/complementary-filter.svg)

The whole filter is ~100 lines of commented Python:
[`tools/complementary_filter.py`](tools/complementary_filter.py). Its
docstring is the best place to start reading.

To record a session instead, `make log` saves every line, timestamped, into
`logs/`.

## Troubleshooting

| Symptom | Fix |
|---|---|
| `no serial port found` | Try another USB cable (many are charge-only) and another port. On Linux, check you're in the `dialout` group. `make ports` lists what's attached. |
| `several ports found` | Pick one: `make dev PORT=/dev/cu.usbmodemXXXX` or `make plot ARGS="--port /dev/ttyACM0"`. |
| `BMI160 not responding` | Re-check the wires: `VIN` (not `3V3`) to `V3`, `SDO`→`1`, `CS`→`0`. Still flaky? Tie `OCS` to 3V3 ([why](docs/wiring-notes.md)). |
| OLED says `no IMU / check wires` | Same as above — the display works, the sensor wiring doesn't. |
| `no CSV rows within 15s` | Run `make monitor` to see what the board is actually printing; press its reset button. |
| `matplotlib has no display backend (Agg)` | You're in a headless session (e.g. SSH). Run it on your desktop, or try `MPLBACKEND=TkAgg make plot`. |

## Stages

- [x] **0 — bring-up:** I2C scan, OLED hello, raw accel/gyro over serial
- [ ] 1 — calibration: bias, scale, temperature
- [ ] 2 — orientation from accelerometer + gyroscope alone
- [x] **3 — complementary filter** *(runs on your computer via `make plot`; moves onto the board in a later stage)*
- [ ] 4 — Madgwick / Mahony
- [ ] 5 — Kalman and error-state EKF

## Repo map

```
platformio.ini                   board, framework and library pins
include/board_pins.h             pin map for the SuperMini + OLED
lib/BMI160/                      register-level BMI160 driver (I2C + SPI), from scratch
src/main.cpp                     current stage's firmware
tools/serial_plotter.py          live graphs of the sensor stream (make plot)
tools/complementary_filter.py    roll & pitch from accel + gyro — start reading here
tools/serial_monitor.py          timestamped capture to logs/ (make log)
tools/serial_io.py               shared port autodetect + open
docs/                            wiring deep-dive and the diagrams
```

## Make targets

| | |
|---|---|
| `setup` / `deps` | install the toolchain, then the platform + libraries |
| `build` / `upload` / `dev` | compile, flash, or flash-and-monitor |
| `plot` / `monitor` / `log` | live graphs; plain monitor; timestamped capture |
| `ports` / `reset` / `erase` | list serial devices, reset the board, wipe flash |
| `size` / `check` | flash+RAM usage, static analysis |
| `clean` / `distclean` | drop build artifacts, or everything generated |

The serial port is autodetected by the Python tools; the PlatformIO targets
default to `/dev/cu.usbmodem1101` — override per call with
`make dev PORT=/dev/ttyACM0`.

## Going deeper

- [docs/wiring-notes.md](docs/wiring-notes.md) — why SPI, why these pins, the
  I2C alternative
- [`lib/BMI160/`](lib/BMI160/) — the driver, one datasheet register at a time
- [`tools/complementary_filter.py`](tools/complementary_filter.py) — the math,
  explained in its docstring
