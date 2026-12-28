# WALL-E 2.0 — ESP32 sensor board wiring

Board: **ESP32 DevKit V1** (30-pin). Status: wired and running the `walle` firmware (updated 2026-11-08).
Installing everything from scratch: [INSTALL.md](INSTALL.md).

## What goes where

| Connected to | Hardware |
|---|---|
| **ESP32** | both motor encoders, ADS1115 (battery voltage sensor, ACS712 current sensor, cliff sensor), three VL53L1X laser ToF sensors (the sonars are gone), HuskyLens, OLED, and later the INA219 |
| **Pi 4** | Robot HAT (PCA9685: motors, steering, pan/tilt; MPU6050 IMU; buzzer; WS2812 LED port; IR receiver port), Codec Zero sound board (I2S), camera (CSI ribbon), ESP32 (serial link), heatsink fan (GPIO26), RPLIDAR C1 (USB) |

The lidar (USB) and the sound board (I2S) stay on the Pi; the fan
is switched by the Pi's own kernel.

## Overview

```
                         Pi 4 + Robot HAT
                            GND (pin 6)   TXD (pin 8)   RXD (pin 10)
                                │             │              │
          ┌─────────────────────┴─────────────┴──────────────┴──────┐
          │  (VIN from buck) GND        GPIO23 (RX)    GPIO14 (TX)   │
          │                     ESP32 DevKit V1                     │
          │                                                         │
          │  VIN (5 V out) ── HuskyLens +, ACS712 VCC,              │
          │                   cliff sensor VCC (if 5 V)             │
          │  3V3 ──────────── ADS1115, OLED, ToF ×3, encoders,      │
          │                   (INA219 later)                        │
          │                                                         │
          │  I2C bus 1  SDA 21 / SCL 22 ── ADS1115, OLED, ToF head, │
          │                                (INA219 later)           │
          │  I2C bus 2  SDA 16 / SCL 27 ── ToF front, ToF rear,     │
          │                                HuskyLens                │
          │  Encoders   25/26 left, 32/33 right                     │
          │  XSHUT      4 front ToF, 13 rear ToF                    │
          │  ADS ALERT  27 (optional)                               │
          └─────────────────────────────────────────────────────────┘
```

## Pin map

Full drawing with every device's wiring (November 2026 upgrade): https://claude.ai/artifact/Ct5nQosdQVVcyVZhVeyMPC

| ESP32 GPIO | Function | Connects to |
|---|---|---|
| **21** | I2C bus 1 SDA | ADS1115, OLED, head VL53L1X (head cable), battery INA219 0x40 (temporary gauge) |
| **22** | I2C bus 1 SCL | same as above |
| **16** | I2C bus 2 SDA | front + rear VL53L1X, charger INA219, HuskyLens |
| **27** | I2C bus 2 SCL | same as bus 2 SDA (moved from GPIO17 on 2026-11-28: GPIO17 is shorted to ground on this board) |
| 17 | **Do not use on this board** | stuck low (shorted to GND) |
| **4** | XSHUT, front VL53L1X | front ToF XSHUT |
| **13** | XSHUT, rear VL53L1X | rear ToF XSHUT |
| **25** | Left encoder B (A/B swapped in firmware after the 2026-11-29 rewiring) | left motor encoder |
| **26** | Left encoder A | left motor encoder |
| **32** | Right encoder A | right motor encoder |
| **33** | Right encoder B | right motor encoder |
| **14** | UART2 TX → Pi | Pi header pin 10 (GPIO15 / RXD) |
| **23** | UART2 RX ← Pi | Pi header pin 8 (GPIO14 / TXD) |
| VIN | 5 V in from the MP1584 (5.1 V), and the 5 V rail for sensors | HuskyLens (through the P-FET), radar, both cliff sensors, D4184 |
| 3V3 | 3.3 V out (board regulator) | ADS1115, OLED, ToF ×3, encoders, INA219, LTC2944 header |
| GND | common ground | Pi, every sensor, battery negative |
| **18** | HuskyLens power | D4184 module PWM (high = on) |
| **19** | UART1 TX → radar | HLK-LD2450 RX |
| **34** | UART1 RX ← radar | HLK-LD2450 TX |
| 35, 36, 39 | Spare (input only) | — |
| 0, 2, 5, 12, 15 | **Do not use** (boot strapping pins) | — |
| 1, 3 | **Do not use** (USB serial, used for flashing) | — |

The HC-SR04 sonars have been removed: the three VL53L1X ToF sensors replace
them, so GPIO 18, 19, 34 and 35 are free. (The first ESP32 had a faulty
GPIO25; it was replaced, and the right encoder stays on 25/26.)

## I2C devices

| Bus | Device | Address | Notes |
|---|---|---|---|
| 1 | ADS1115 ADC | 0x48 | ADDR to GND |
| 1 | OLED (SH1106) | 0x3C | the Pi sends its text over the serial link |
| 1 | **INA219 (reserved, later)** | 0x40 | nothing else uses 0x40 |
| 1 | VL53L1X head | 0x29 | the only ToF on bus 1, no XSHUT needed |
| 2 | VL53L1X front | 0x29 → 0x30 at boot | XSHUT on GPIO4 |
| 2 | VL53L1X rear | 0x29 → 0x31 at boot | XSHUT on GPIO13 |
| 2 | HuskyLens | 0x32 | set Protocol Type to I2C in its menu; straight on bus 2 (no mux) |

Pin names vary between modules but mean the same two wires: **SCL = SCK =
CLK** (clock) always goes to GPIO22 (bus 1) or GPIO27 (bus 2), and **SDA =
DAT** (data) to GPIO21 or GPIO16. The order printed on a module doesn't
matter: match the names, not the positions.

On the ESP32 itself it is different: a pin labelled **SCK** (GPIO18, and
GPIO14 on some diagrams) is the **SPI** clock, not I2C. Never wire an I2C
clock to it; use GPIO22 (printed D22, "SCL" on pinout charts).

Both bumper ToF sensors (bus 2) start at 0x29. At boot the firmware holds
both in reset, wakes the front one and gives it a new address, then wakes the
rear one. The new addresses (0x30, 0x31) must not be 0x32: that one is the
HuskyLens's. The head ToF is the only 0x29 on bus 1, so it keeps its address.
The HuskyLens on bus 2 means a HuskyLens fault can only upset the bumper ToFs,
not the ADS1115 and OLED. Run both buses at 100 kHz: the wires to the bumpers and up the mast are
long.

## Device by device

### Link to the Pi 4

Three wires. The ESP32's VIN comes from its own 5 V buck converter, **not**
from the Pi: never connect both.

| ESP32 | Pi 4 header |
|---|---|
| GND | pin 6 (GND) — needed even though both share the battery − |
| GPIO14 (TX) | pin 10 (GPIO15 / RXD) |
| GPIO23 (RX) | pin 8 (GPIO14 / TXD) |

TX and RX cross over. Both sides are 3.3 V: no level shifter. Tested
2026-11-07: 300/300 lines echoed intact at 115200.

On the Pi this is `/dev/ttyS0` (the mini UART; Bluetooth keeps the PL011).
The serial login console must be off: no `console=serial0` in
`/boot/firmware/cmdline.txt` and `serial-getty@ttyS0` disabled.

Firmware: `firmware/esp32/walle` (`firmware/esp32/esp.sh flash walle` over
USB). It streams text frames, `$<type>,<fields>*<checksum>`: encoder counts
and the cliff reading at 100 Hz, each ToF reading as it arrives, battery and
current pin voltages at 4 Hz, device status at 1 Hz; the Pi sends OLED pages
back. Frame list: the top of `walle.ino` and
`walle_hardware/drivers/esp32_link.py`. On the Pi the `esp32` node owns the
port and publishes `/range/front`, `/range/rear`, `/range/head`,
`/esp32/encoders`, `/esp32/cliff_v` and `/esp32/analog`; the power node
(`adc_type: esp32`), base node (`encoder.source: esp32`) and OLED node
(`transport: esp32`) read through it.

Optional later: two Pi GPIOs to the ESP32's EN and GPIO0 to re-flash it over
this link.

### MPU6050 IMU — stays on the Pi HAT

The IMU stays where it is, on the Pi's I2C bus (GPIO2/3) next to the HAT's
PCA9685 (0x5F). It keeps its address 0x68, its driver on the Pi and its
calibration: nothing changes. It is not wired to the ESP32.

### ADS1115 analog inputs

| ADS1115 | Connects to |
|---|---|
| VDD | ESP32 3V3 (**never 5 V**: its inputs must stay below its supply) |
| GND | GND |
| SDA / SCL | GPIO21 / GPIO22 |
| ADDR | GND (address 0x48) |
| ALRT | GPIO27 (optional) |
| **A0** | battery voltage (Voltage Sensor module, S pin) |
| **A1** | ACS712 current sensor, through its divider |
| **A2** | cliff sensor output |
| **A3** | spare |

**A0 — battery voltage**, using the blue "Voltage Sensor" module (30 kΩ /
7.5 kΩ inside, divides by 5):

```
Battery + (BMS P+) ──► VCC ┐
                           ├ [Voltage Sensor] ── S ──► ADS1115 A0
Battery −          ──► GND ┘                  ── − ──► GND
                                                 + ── not connected
```

8.4 V full → 1.68 V at A0; about 6.0 V empty → 1.20 V. Its "VCC" is only
the divider input (draws ~0.2 mA), not a supply. On the carrier PCB, leave
R1/R2 out, bridge R1 with a wire and bring S to J14's BAT+ pin.

**A1 — ACS712 current sensor**, in the battery's + lead:

```
BMS P+ ──► IP+ [ACS712] IP- ──► HAT battery input (+) and the charge socket (+)

ACS712 VCC ── ESP32 VIN (5 V: the ACS712 needs 4.5-5.5 V)
ACS712 GND ── GND
ACS712 OUT ── 10 kΩ ──┬── ADS1115 A1
                      │
                    10 kΩ   (as built: halves the voltage; firmware uses ×2)
                      │
                     GND
```

As built: an ACS712ELC-30A (66 mV per amp at 5 V), with a 10k/10k divider.
At 5 V it reads 2.5 V at 0 A, so A1 sits at 1.25 V; at 30 A, A1 stays below
2.5 V: safe.

- The ACS712's output swings 0.5-4.5 V around 2.5 V at zero current. The
  10k/20k divider scales it to ~0.33-3.0 V (1.67 V at zero), safe for the
  ADS1115 on 3.3 V.
- The charge socket must connect **after** the ACS712 (on the HAT side), so
  charging current flows backwards through it and reads negative: that is
  how the robot knows it is charging.
- **Test it before fitting:** this one was once powered with VCC and GND
  swapped. With 5 V on VCC and no current flowing, OUT should read about
  2.5 V. If it reads 0 V, 5 V, or the chip gets warm, it is damaged:
  replace it.
- After fitting, calibrate once: `ros2 run walle_tools current_cal`.

**A2 — cliff sensor:**

| Cliff sensor | Connects to |
|---|---|
| VCC | ESP32 VIN (5 V module) or 3V3 (3.3 V module): whichever it uses now |
| GND | GND |
| analog OUT | ADS1115 A2 (it reads at most ~1.7 V: safe) |

### INA219: charger current (fitted 2026-11-08)

Stock module, stock 0.1 Ω (R100) shunt: ±3.2 A, enough for a 2 A charger.
VCC 3V3, GND, SDA GPIO21, SCL GPIO22 (address 0x40). **VIN+ ← charger
socket +, VIN- → BMS P+** (where the ACS712's IP+ joins). The ACS712 now
sits between BMS P+ and the HAT and reads only the robot's load.

### INA219 as a pack sensor (the original plan, not used)

When it replaces the ACS712 and the voltage sensor module:

| INA219 | Connects to |
|---|---|
| VCC | 3V3 |
| GND | GND (also the battery negative) |
| SDA / SCL | GPIO21 / GPIO22 (address 0x40) |
| VIN+ | BMS P+ |
| VIN- | HAT battery input (+) and charge socket (+) |

Swap its 0.1 Ω shunt (R100) for 0.01 Ω first: an R010 2512 resistor, or a
length of copper wire between VIN+ and VIN- (about 19 cm of 22 AWG, 30 cm
of 20 AWG or 48 cm of 18 AWG), calibrated once against a multimeter.

### OLED (SH1106, 128×64)

| OLED | ESP32 |
|---|---|
| VCC | 3V3 |
| GND | GND |
| SDA | GPIO21 |
| SCK (= SCL) | GPIO22 |

### Motor encoders

| Encoder wire | Left motor | Right motor |
|---|---|---|
| VCC | 3V3 | 3V3 |
| GND | GND | GND |
| A | GPIO25 | GPIO32 |
| B | GPIO26 | GPIO33 |

As built and spin-tested (2026-11-07): both count up when their wheel turns
forward. Powered from 3V3, their outputs stay at 3.3 V: safe for the ESP32. The
motor power wires (M+/M-) stay on the HAT's motor ports.

### VL53L1X laser ToF sensors

| VL53L1X | Front | Rear | Head (pan/tilt) |
|---|---|---|---|
| VIN | 3V3 | 3V3 | 3V3 (head cable) |
| GND | GND | GND | GND (head cable) |
| SDA | GPIO16 | GPIO16 | GPIO21 (head cable) |
| SCL | GPIO27 | GPIO27 | GPIO22 (head cable) |
| XSHUT | GPIO4 | GPIO13 | not connected |
| GPIO1 (interrupt) | not connected | not connected | not connected |

The firmware only ever pulls XSHUT low or leaves it floating; it never
drives it high.

### HuskyLens (on the pan/tilt head)

The head VL53L1X is mounted on the HuskyLens's lower tab, between its two mounting
holes: about 2.5 cm under the HuskyLens lens, facing the same way. Its distance is
the distance to whatever is in the middle of the HuskyLens picture. The console
labels the centre box with it, and "find the son" will use it.

| HuskyLens wire | In I2C mode | ESP32 |
|---|---|---|
| + (red) | power | VIN (5 V, head cable) |
| − (black) | GND | GND (head cable) |
| T (green) | SDA | GPIO16 (bus 2, head cable) |
| R (blue) | SCL | GPIO27 (bus 2, head cable) |

No I2C mux. A PCA9548A was tried on 2026-12-28 and removed the same day:
through it the HuskyLens was never found with 4.7k pull-ups on the channel
(channels 0 and 4 alike), and without them it answered for a few seconds and
then held bus 2 low, taking the bumper ToFs and charger INA219 down with it.
Straight on bus 2 it ran for minutes without a fault, and switched off
(GPIO18) it does not load the bus. 0x32 clashes with nothing on bus 2.

Fw 13 frees a stuck bus 2 by itself: SDA or SCL held low, or every bus 2 chip
silent, for two checks a second apart -> HuskyLens power off, nine clock
pulses and a STOP, power back on. Repeats back off (5 s, 30 s, then every
2 min). The console's device check shows the count ("I2C bus 2").

Before connecting T and R: power it (+ and − only), then measure T and R to
GND. At 3.3 V or less, connect directly; at about 5 V, put a BSS138 level
shifter in between.

### Head cable (up the pan/tilt mast)

Seven wires, twisted or bundled, away from the motor wires. Twist each SDA
with its own SCL if you can:

| Wire | From ESP32 | Feeds |
|---|---|---|
| 5 V | VIN | HuskyLens + |
| 3V3 | 3V3 | head VL53L1X VIN |
| GND | GND | both |
| SDA1 | GPIO21 (bus 1) | head VL53L1X SDA |
| SCL1 | GPIO22 (bus 1) | head VL53L1X SCL |
| SDA2 | GPIO16 (bus 2) | HuskyLens T |
| SCL2 | GPIO27 (bus 2) | HuskyLens R |

## Power

The ESP32 board is the power hub for all of the above. Its 5 V comes from a
buck converter set to 5.0 V (not from the Pi); every sensor takes power from
VIN or 3V3.

| Supply | Load | Total | Limit |
|---|---|---|---|
| ESP32 3V3 | ESP32 80 + ToF ×3 120 + encoders 40 + ADS/OLED ~20 mA | **~260 mA** | 800 mA (regulator warm, ~0.45 W: fine) |
| VIN (5 V, from the buck) | 3V3 side 260 + HuskyLens 320 + ACS712 10 + cliff 40 mA | **~630 mA peak** | the buck converter: fine |

- **Feed VIN from the buck, not from USB.** On USB, VIN only gives about 4.7 V
  and roughly 500 mA: not enough for the HuskyLens and everything else.
- Disconnect the buck from VIN before plugging in USB to flash, unless your
  board has a diode between USB 5 V and VIN (many clones do not).
- Keep the ESP32's Wi-Fi off: it adds up to 250 mA peaks on 3V3 and is not
  needed.
- **Nothing may put more than 3.3 V on an ESP32 pin**: ACS712 OUT through its divider (to the ADS1115), ADS1115 on 3V3,
  HuskyLens checked first.
- Common ground everywhere, including the battery negative.

I2C pull-ups: every module brings its own. On bus 1 (ADS1115, OLED, head
ToF) and bus 2 (two ToF boards, HuskyLens) they come to roughly 2-3 kΩ in
parallel. Both are fine. If you add many more modules, remove the pull-up
resistors from some of them.

## Pi 4 after the move

| Pi pin / port | Used by |
|---|---|
| I2C (GPIO2/3) | the HAT's PCA9685 (0x5F), the MPU6050 IMU (0x68), the Codec Zero's DA7212 (0x1A) |
| GPIO14 / 15 (pins 8 / 10) | serial link to the ESP32 |
| GPIO18 / 19 / 20 / 21 | I2S to the Codec Zero: BCLK, LRCLK, mic data in, speaker data out. The HAT buzzer that shared GPIO18 is disconnected; beeps play on the speaker |
| GPIO12 | IR receiver (HAT port) |
| GPIO10 (SPI MOSI) | WS2812 LEDs (HAT port) |
| GPIO26 | heatsink fan (NPN switch, kernel gpio-fan) |
| GPIO25 | reserved: night-vision IR LEDs |
| CSI | camera |
| USB | RPLIDAR C1, ESP32 (only for flashing) |
| **Freed** | GPIO 4, 5, 6, 7, 13, 23, 24 (encoders and the removed sonars) |
