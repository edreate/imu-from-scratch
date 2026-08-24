# Wiring notes — the why behind every pin

The README tells you *what* to connect. This page keeps the reasoning, for when
you're curious or when something misbehaves.

## Why SPI and not I2C?

The C3 has a single I2C controller (`SOC_I2C_NUM == 1`) and the onboard OLED
already owns it on GPIO5/6 — wired inside the PCB, so the display works with no
headers soldered at all. To keep the IMU on the left-hand header
(`V5 GD V3 | RX TX 2 1 0`) it therefore runs on **SPI**, which the GPIO matrix
can route anywhere.

## Why does TX carry the clock?

`TX` carries the ROM bootloader's log at reset, which is why it drives the
clock and not chip-select: a glitching SCK with CS high is ignored, a
glitching CS is not.

## Doesn't CS need a pull-up?

CS does float for the few hundred milliseconds between power-on and `setup()`,
so the sensor may latch garbage from that bootloader chatter. A pull-up would
prevent it, but none is required: `setup()` drives CS high on its first line,
and `BMI160::begin()` soft-resets the chip before configuring it, which clears
anything that got in. Every wire is a plain jumper.

## What are OCS, SCX and SDX for?

They belong to the BMI160's *secondary* interface, which exists so the chip
can act as a bus master to an external magnetometer and present itself as
9-DoF. There is no magnetometer here, the firmware never enables that
interface, and so those pins are never exercised — leave them unconnected. If
the chip ID ever reads back unreliably, tying `OCS` to 3V3 (which selects the
aux interface's I2C protocol, and is safe because we never make it an output)
is the first thing to try.

## Why does GPIO2 stay free?

It is a strapping pin — a device holding it low at reset stops the board
booting — and it is the natural home for the IMU's `INT1` interrupt later,
with a pull-up.

## Sharing the display's I2C bus instead

If you would rather solder the right-hand header and hang the IMU off the
OLED's bus, the driver takes a `TwoWire`:

```cpp
BMI160 imu(Wire, BMI160::kAddrLow);
```

Then `SCL`→GPIO6, `SDA`→GPIO5, `CS`→3V3 (**must** be high or the chip switches
to SPI and stops answering I2C), and `SA0`→GND for address `0x68` (3V3 gives
`0x69`).
