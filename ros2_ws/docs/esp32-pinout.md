# WALL-E 2.0 — ESP32 sensor board wiring

Board: **ESP32 DevKit V1** (30-pin). Status: being wired (updated 2026-11-06).

## What goes where

| Connected to | Hardware |
|---|---|
| **ESP32** | both motor encoders, ADS1115 (battery divider, cliff sensor, ACS712 current sensor), both HC-SR04 sonars, three VL53L1X laser ToF sensors, HuskyLens, OLED, and later the INA219 |
| **Pi 4** | Robot HAT (PCA9685: motors, steering, pan/tilt; MPU6050 IMU; buzzer; WS2812 LED port; IR receiver port), camera (CSI ribbon), ESP32 (serial link), heatsink fan (GPIO26), RPLIDAR C1 (USB), Pi Zero audio (USB) |

The lidar and the Pi Zero are USB devices and stay on the Pi; the fan
is switched by the Pi's own kernel.

## Overview

```
                         Pi 4 + Robot HAT
             5V (pin 2/4)   GND (pin 6)   TXD (pin 8)   RXD (pin 10)
                  │             │             │              │
          ┌───────┴─────────────┴─────────────┴──────────────┴──────┐
          │  VIN           GND          GPIO23 (RX)    GPIO14 (TX)   │
          │                     ESP32 DevKit V1                     │
          │                                                         │
          │  VIN (5 V out) ── HuskyLens +, sonars VCC, ACS712 VCC,  │
          │                   cliff sensor VCC (if 5 V)             │
          │  3V3 ──────────── ADS1115, OLED, ToF ×3, encoders,      │
          │                   (INA219 later)                        │
          │                                                         │
          │  I2C bus 1  SDA 21 / SCL 22 ── ADS1115, OLED, ToF head, │
          │                                (INA219 later)           │
          │  I2C bus 2  SDA 16 / SCL 17 ── ToF front, ToF rear,     │
          │                                HuskyLens                │
          │  Encoders   32/33 left, 25/26 right                     │
          │  Sonars     TRIG 18 / ECHO 34 front, TRIG 19 / ECHO 35  │
          │  XSHUT      4 front ToF, 13 rear ToF                    │
          │  ADS ALERT  27 (optional)                               │
          └─────────────────────────────────────────────────────────┘
```

## Pin map

| ESP32 GPIO | Function | Connects to |
|---|---|---|
| **21** | I2C bus 1 SDA | ADS1115, OLED, INA219 (later), head VL53L1X (head cable) |
| **22** | I2C bus 1 SCL | same as above |
| **16** | I2C bus 2 SDA | front + rear VL53L1X, HuskyLens T (head cable) |
| **17** | I2C bus 2 SCL | front + rear VL53L1X, HuskyLens R (head cable) |
| **4** | XSHUT, front VL53L1X | front ToF XSHUT |
| **13** | XSHUT, rear VL53L1X | rear ToF XSHUT |
| **27** | ADS1115 ALERT (optional) | ADS1115 ALRT |
| **32** | Left encoder A | left motor encoder |
| **33** | Left encoder B | left motor encoder |
| **25** | Right encoder A | right motor encoder |
| **26** | Right encoder B | right motor encoder |
| **18** | Front sonar TRIG | HC-SR04 front TRIG |
| **34** | Front sonar ECHO (input only) | HC-SR04 front ECHO **via 1k/2k divider** |
| **19** | Rear sonar TRIG | HC-SR04 rear TRIG |
| **35** | Rear sonar ECHO (input only) | HC-SR04 rear ECHO **via 1k/2k divider** |
| **14** | UART2 TX → Pi | Pi header pin 10 (GPIO15 / RXD) |
| **23** | UART2 RX ← Pi | Pi header pin 8 (GPIO14 / TXD) |
| VIN | 5 V in from the Pi, and 5 V out to sensors | Pi pin 2 or 4; HuskyLens, sonars, ACS712, cliff |
| 3V3 | 3.3 V out (board regulator, 800 mA) | ADS1115, OLED, ToF ×3, encoders, INA219 |
| GND | common ground | Pi, every sensor, battery negative |
| 36, 39 | Spare (input only) | — |
| 0, 2, 5, 12, 15 | **Do not use** (boot strapping pins) | — |
| 1, 3 | **Do not use** (USB serial, used for flashing) | — |

The sonars are temporary: once the ToF sensors replace them, GPIO 18, 19,
34 and 35 become free.

## I2C devices

| Bus | Device | Address | Notes |
|---|---|---|---|
| 1 | ADS1115 ADC | 0x48 | ADDR to GND |
| 1 | OLED (SH1106) | 0x3C | the Pi sends its text over the serial link |
| 1 | **INA219 (reserved, later)** | 0x40 | nothing else uses 0x40 |
| 1 | VL53L1X head | 0x29 | the only ToF on bus 1, no XSHUT needed |
| 2 | VL53L1X front | 0x29 → 0x30 at boot | XSHUT on GPIO4 |
| 2 | VL53L1X rear | 0x29 → 0x31 at boot | XSHUT on GPIO13 |
| 2 | HuskyLens | 0x32 | set Protocol Type to I2C in its menu |

Pin names vary between modules but mean the same two wires: **SCL = SCK =
CLK** (clock) always goes to GPIO22 (bus 1) or GPIO17 (bus 2), and **SDA =
DAT** (data) to GPIO21 or GPIO16. The order printed on a module doesn't
matter: match the names, not the positions.

On the ESP32 itself it is different: a pin labelled **SCK** (GPIO18, and
GPIO14 on some diagrams) is the **SPI** clock, not I2C. Never wire an I2C
clock to it; use GPIO22 (printed D22, "SCL" on pinout charts). GPIO18 is the
front sonar's TRIG here.

Both bumper ToF sensors (bus 2) start at 0x29. At boot the firmware holds
both in reset, wakes the front one and gives it a new address, then wakes the
rear one. The new addresses (0x30, 0x31) must not be 0x32: that one is the
HuskyLens's. The head ToF is the only 0x29 on bus 1, so it keeps its address.
The HuskyLens on bus 2 means a HuskyLens fault can only upset the bumper ToFs,
not the ADS1115 and OLED. Run both buses at 100 kHz: the wires to the bumpers and up the mast are
long.

## Device by device

### Link to the Pi 4

| ESP32 | Pi 4 header |
|---|---|
| VIN | pin 2 or 4 (5 V) — short, thick wire |
| GND | pin 6 (GND) |
| GPIO14 (TX) | pin 10 (GPIO15 / RXD) |
| GPIO23 (RX) | pin 8 (GPIO14 / TXD) |

TX and RX cross over. Both sides are 3.3 V: no level shifter. Pi setup
(done when connecting): `dtoverlay=disable-bt` in the boot config and the
serial login console off. Optional later: two Pi GPIOs to the ESP32's EN and
GPIO0 to re-flash it over this link.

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
| **A0** | battery voltage divider |
| **A1** | cliff sensor output |
| **A2** | spare |
| **A3** | ACS712 output, through its divider |

**A0 — battery voltage** (the existing 4k/1k divider):

```
Battery + (after the BMS) ── 4 kΩ ──┬── A0          8.4 V full → 1.68 V at A0
                                    │
                                  1 kΩ
                                    │
                                   GND
```

**A1 — cliff sensor:**

| Cliff sensor | Connects to |
|---|---|
| VCC | ESP32 VIN (5 V module) or 3V3 (3.3 V module): whichever it uses now |
| GND | GND |
| analog OUT | ADS1115 A1 (it reads at most ~1.7 V: safe) |

**A3 — ACS712 current sensor**, in the battery's + lead:

```
BMS P+ ──► IP+ [ACS712] IP- ──► HAT battery input (+) and the charge socket (+)

ACS712 VCC ── ESP32 VIN (5 V: the ACS712 needs 4.5-5.5 V)
ACS712 GND ── GND
ACS712 OUT ── 10 kΩ ──┬── ADS1115 A3
                      │
                    20 kΩ
                      │
                     GND
```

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

### INA219 (reserved for later)

When it replaces the ACS712 and the A0 divider:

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
| A | GPIO32 | GPIO25 |
| B | GPIO33 | GPIO26 |

Powered from 3V3, their outputs stay at 3.3 V: safe for the ESP32. The
motor power wires (M+/M-) stay on the HAT's motor ports.

### HC-SR04 sonars (temporary)

| HC-SR04 | Front | Rear |
|---|---|---|
| VCC | VIN (5 V) | VIN (5 V) |
| GND | GND | GND |
| TRIG | GPIO18 | GPIO19 |
| ECHO | 1 kΩ → GPIO34 | 1 kΩ → GPIO35 |

```
ECHO ── 1 kΩ ──┬── GPIO34 (or 35)       5 V echo → 3.3 V at the pin
               │
             2 kΩ
               │
              GND
```

### VL53L1X laser ToF sensors

| VL53L1X | Front | Rear | Head (pan/tilt) |
|---|---|---|---|
| VIN | 3V3 | 3V3 | 3V3 (head cable) |
| GND | GND | GND | GND (head cable) |
| SDA | GPIO16 | GPIO16 | GPIO21 (head cable) |
| SCL | GPIO17 | GPIO17 | GPIO22 (head cable) |
| XSHUT | GPIO4 | GPIO13 | not connected |
| GPIO1 (interrupt) | not connected | not connected | not connected |

The firmware only ever pulls XSHUT low or leaves it floating; it never
drives it high.

### HuskyLens (on the pan/tilt head)

| HuskyLens wire | In I2C mode | ESP32 |
|---|---|---|
| + (red) | power | VIN (5 V, head cable) |
| − (black) | GND | GND (head cable) |
| T (green) | SDA | GPIO16 (bus 2, head cable) |
| R (blue) | SCL | GPIO17 (bus 2, head cable) |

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
| SCL2 | GPIO17 (bus 2) | HuskyLens R |

## Power

The ESP32 board is the power hub for all of the above. Its 5 V comes from
the Pi over the VIN wire; every sensor takes power from VIN or 3V3.

| Supply | Load | Total | Limit |
|---|---|---|---|
| ESP32 3V3 | ESP32 80 + ToF ×3 120 + encoders 40 + ADS/OLED ~20 mA | **~260 mA** | 800 mA (regulator warm, ~0.45 W: fine) |
| VIN (5 V, from the Pi) | 3V3 side 260 + HuskyLens 320 + sonars 30 + ACS712 10 + cliff 40 mA | **~660 mA peak** | the Pi's 5 V, fed by the HAT: fine |

- **Feed VIN from the Pi, not from USB.** On USB, VIN only gives about 4.7 V
  and roughly 500 mA: not enough for the HuskyLens and the sonars.
- Unplug the VIN wire before plugging in USB to flash, unless your board has
  a diode between USB 5 V and VIN (many clones do not).
- Keep the ESP32's Wi-Fi off: it adds up to 250 mA peaks on 3V3 and is not
  needed.
- **Nothing may put more than 3.3 V on an ESP32 pin**: sonar ECHO through the
  divider, ACS712 OUT through its divider (to the ADS1115), ADS1115 on 3V3,
  HuskyLens checked first.
- Common ground everywhere, including the battery negative.

I2C pull-ups: every module brings its own. On bus 1 (ADS1115, OLED, head
ToF) and bus 2 (two ToF boards, HuskyLens) they come to roughly 2-3 kΩ in
parallel. Both are fine. If you add many more modules, remove the pull-up
resistors from some of them.

## Pi 4 after the move

| Pi pin / port | Used by |
|---|---|
| I2C (GPIO2/3) | the HAT's PCA9685 (0x5F) and the MPU6050 IMU (0x68) |
| GPIO14 / 15 (pins 8 / 10) | serial link to the ESP32 |
| GPIO18 | buzzer (on the HAT) |
| GPIO12 | IR receiver (HAT port) |
| GPIO10 (SPI MOSI) | WS2812 LEDs (HAT port) |
| GPIO26 | heatsink fan (NPN switch, kernel gpio-fan) |
| GPIO25 | reserved: night-vision IR LEDs |
| CSI | camera |
| USB | RPLIDAR C1, Pi Zero audio link, ESP32 (only for flashing) |
| **Freed** | GPIO 4, 5, 6, 7, 13, 19, 23, 24 (encoders and sonars) |
