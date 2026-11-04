# WALL-E 2.0 — ESP32 sensor board pinout

Board: **ESP32 DevKit V1** (30-pin). Status: planned, not wired yet (2026-11-03).

The ESP32 takes over the encoders, IMU, battery/cliff ADC, sonars and the
three VL53L1X laser ToF sensors, and reports to the Pi 4 over a 3-wire UART.
Motors, steering, gimbal (PCA9685), LEDs, buzzer, IR receiver, OLED, lidar
and camera stay on the Pi.

## Pin map

| ESP32 GPIO | Function | Connects to |
|---|---|---|
| **21** | I2C bus 1 SDA (chassis) | MPU6050, ADS1115, front + rear VL53L1X |
| **22** | I2C bus 1 SCL (chassis) | MPU6050, ADS1115, front + rear VL53L1X |
| **16** | I2C bus 2 SDA (head, 100 kHz) | head VL53L1X, HuskyLens |
| **17** | I2C bus 2 SCL (head, 100 kHz) | head VL53L1X, HuskyLens |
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
| 36, 39 | Spare (input only) | — |
| 0, 2, 5, 12, 15 | **Do not use** (boot strapping pins) | — |
| 1, 3 | **Do not use** (USB serial, used for flashing) | — |

The sonars are temporary: they are removed once the ToF sensors replace them,
which frees GPIO 18, 19, 34 and 35.

## I2C devices

| Bus | Device | Address | Notes |
|---|---|---|---|
| 1 | MPU6050 IMU | 0x68 | |
| 1 | INA219 power monitor | 0x40 | battery voltage + charge/discharge current (planned, replaces the ACS712 and the A0 divider) |
| 1 | ADS1115 ADC | 0x48 | A1 cliff; A0 battery and A3 current until the INA219 is fitted |
| 1 | VL53L1X front | 0x29 → re-addressed at boot | XSHUT on GPIO4 |
| 1 | VL53L1X rear | 0x29 → re-addressed at boot | XSHUT on GPIO13 |
| 2 | VL53L1X head (gimbal) | 0x29 | alone on its bus, no XSHUT needed |
| 2 | HuskyLens | 0x32 | set to I2C mode in its menu |

Both chassis ToF sensors start at 0x29. At boot the firmware holds both in
reset, wakes the front one and gives it a new address, then wakes the rear one.

**Head cable** (up the pan/tilt mast, 5 wires): 3V3, GND, SDA2, SCL2, 5V
(for the HuskyLens).

## Link to the Pi 4

| ESP32 | Pi 4 header |
|---|---|
| GPIO14 (TX) | pin 10 — GPIO15 / RXD |
| GPIO23 (RX) | pin 8 — GPIO14 / TXD |
| GND | pin 6 — GND |
| VIN | pin 2 or 4 — 5 V |

- TX and RX cross over. Both sides are 3.3 V logic: wire them directly, no level shifter.
- Baud rate: about 1 Mbit/s.
- Pi setup (done when connecting): `dtoverlay=disable-bt` in the boot config and
  the serial login console switched off.
- Optional later: two Pi GPIOs to the ESP32's **EN** and **GPIO0** let the Pi
  re-flash the ESP32 over this same link, without USB.

## Power

| Rail | Feeds |
|---|---|
| Pi 5 V → ESP32 **VIN** | the ESP32 itself |
| Pi 5 V | both HC-SR04 sonars, HuskyLens |
| ESP32 **3V3** | MPU6050, ADS1115, all three VL53L1X |
| Encoders | keep their current supply |
| **GND** | common to the Pi, ESP32 and every sensor |

- Don't plug in USB while VIN is connected. Use USB only for flashing.
- Sonar ECHO outputs are 5 V. Always pass them through the 1k/2k divider
  (1k from ECHO to the GPIO, 2k from the GPIO to GND).
- ADS1115 inputs must stay below its 3.3 V supply. The battery's 4k/1k divider
  gives at most ~1.7 V at 8.4 V, which is fine.

## Voltage per device

ESP32 pins are 3.3 V only and **not 5 V tolerant**. Nothing may drive a
GPIO above 3.3 V.

| Device | Power from | Logic level at the ESP32 | Current | Notes |
|---|---|---|---|---|
| ESP32 DevKit V1 | 5 V → VIN | 3.3 V | ~80 mA (Wi-Fi off) | onboard regulator makes 3V3 |
| INA219 | 3V3 | 3.3 V | ~1 mA | shunt in the pack's + lead, VIN+/VIN- rated to 26 V; swap the 0.1 Ω shunt for 0.01 Ω 2 W |
| MPU6050 (GY-521) | 3V3 | 3.3 V | ~4 mA | |
| ADS1115 | **3V3 only** | 3.3 V | <1 mA | on 5 V its I2C pull-ups would sit at 5 V; inputs must stay below 3.3 V |
| VL53L1X ×3 | 3V3 | 3.3 V | up to ~40 mA each | drive XSHUT low or float it (input mode); never drive it high |
| HuskyLens | 5 V | 3.3 V | ~230 mA | check SDA/SCL idle at ≤3.3 V with a meter first; level shifter if 5 V |
| HC-SR04 ×2 | 5 V | TRIG 3.3 V OK; ECHO 5 V | ~15 mA each | ECHO through the 1k/2k divider |
| Motor encoders | 3.3 V (as now) | 3.3 V | ~10 mA each | check A/B output peaks at ≤3.3 V |
| Battery divider | — | ≤1.7 V | — | 8.4 V × 1/5 |
| Cliff sensor | as now | ≤1.7 V | — | into ADS1115 A1 |
| Current sensor | as now | must be ≤3.3 V | — | into ADS1115 A3; check its output range |

ESP32 3V3 budget: ESP32 ~80 mA plus sensors ~130 mA, about 210 mA. That's
well inside the onboard regulator's limit. The HuskyLens stays on 5 V
because it would overload that regulator.

## Pi pins freed after the move

Encoders (BCM 4, 7, 13, 19), sonars (BCM 5, 6, 23, 24) and the I2C load from
the IMU and ADS1115 leave the Pi. The PCA9685 and OLED stay on Pi I2C bus 1.
