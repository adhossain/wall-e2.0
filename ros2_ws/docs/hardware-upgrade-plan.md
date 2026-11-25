# Hardware upgrade plan (November 2026)

Parts bought or on the way, and how they connect. Nothing below is wired yet.
When it is, the software changes at the end get done together.

## Power

```
cells + ─ fuse (7.5–10 A) ─ LTC2944 S+ ─[R005]─ S− ── "+ bus" ─┬─ DC switch (≥25 V) ─ big buck (7.8 V) ─┬─ Pi HAT
                                                               │                                       └─ MP1584 (5.1 V) ─ ESP32 VIN + 5 V sensors
                                                               ├─ green BMS B+  (its DC jack: 21 V CC/CV brick)
              USB-C PD45W "+" ─ ideal diode ─ INA219 (R100) ───┘
cells − ─ HXYP B− and green BMS B−;  robot ground + USB-C "−" ─ HXYP P−;  green BMS P− unconnected
```

Two BMS boards share the cells (balance wires B1–B4 to both): the **HXYP-5S-B530** protects the robot and USB-C port, the **green power-tool BMS** only its own DC jack. Their P− pads must never be joined. The green board's B+ power pad connects **only** to the + bus (remove any direct link to the cells' + / HXYP B+, or jack charging bypasses the LTC2944). The HXYP P+ pad (right edge, upper, printed upside down as "+d") stays unconnected: on this low-side BMS it is the cells' + passed through (confirm by continuity to the balance plug's B+). The LTC2944 is first on the cells' +, so it counts both chargers and the load; the switch is on the robot branch only, so charging works with the robot off. Wiring drawing: https://claude.ai/artifact/Gie76DgNELJGpa5grJX4UX

- **Pack:** 5S2P, its own 5S BMS. Match the cells before building; check the balance-lead order.
- **Fuse** right at pack +, about 7.5–10 A. **Main switch** must be DC rated, 25 V or more.
- **Big buck** (CW-082 board, two heatsinks):
  - First confirm it is step-down: fed 12 V, its output must go below 12 V.
  - Input capacitors must be rated 35 V or more.
  - Set it to **7.8 V** before connecting the HAT, and check again on the 5S pack.
  - No reverse-polarity protection, so check + and − carefully.
- **MP1584** (5.1 V, ESP32 and its 5 V sensors): fed from the 7.8 V rail, **not** the raw pack (its maximum is 28 V and connection spikes kill it). Load is about 1 A. (The Pi Zero is gone: the sound board now runs on the Pi 4.)
- **Future sleep power gate:** switch only the HAT branch, after the split, so the ESP32 stays on.
- Thick wire (18 AWG or heavier) and XT30/XT60 connectors on the battery path.

## Battery gauge: LTC2944 (CJMCU-294-style board, printed LTC2944)

- **Shunt:** remove the stock **R050** (2512) and solder the **R005** (3920; it overhangs the pads). Calibrate afterwards.
- **S+** → battery side. **S− / S1** → load node. Both the robot **and** the charger connect here.
- One thin GND wire to battery − for reference. Solder the thick main wires to the shunt ends (the terminal holes are small).
- **Header:**
  - VCC → ESP32 3.3 V (board pull-ups only; the chip runs from the battery),
  - GND → GND,
  - SCL → GPIO17, SDA → GPIO16 (**bus 2**, where the HuskyLens used to be, with the front/rear ToFs),
  - ALC → leave unconnected.
- I2C address 0x64.
- **Before connecting 21 V:** power S+ from 5 V and check that it reads about 5 V. That rules out a mislabelled LTC2941/2942/2943, which would die at 21 V.

## Charger: 45 W USB-C PD board (2S–6S)

- On the back, bridge **5S only**; remove solder from 4S/3S/2S. Leave **Li-Fe open**. **30W** pad open = full 45 W (check the listing).
- Charger **+** → ideal diode (LM74700 / LTC4357 / LM5050 type, ≥30 V, ≥3 A) → INA219 VIN+; INA219 VIN− → the + bus (LTC2944 S−). **Not** straight to the cells.
- Charger **−** → the BMS **P−** pad (with the big buck's IN−), **not** B− or the cells' −: this BMS (HXYP-5S-B530) switches the negative side, so only on P− can it stop charging when a cell is full.
- **Second charger (redundancy, never at the same time):** a 21 V Li-ion CC/CV brick in the green BMS board's own DC jack. The green board is **not modified**. The jack already blocks reverse current (measured 2026-11-25: 7.5 V open, 0.033 V with 10 kΩ across). A thin sense wire from its **C+** goes to a **150 kΩ / 15 kΩ divider → ADS A0** (×11; plugged in above ~15 V). The jack's charging current comes from the LTC2944 (exact with the robot off, net when on).
- Use a 45 W or bigger PD brick that supplies 20 V.
- The board may work as a power bank: don't plug a phone into it, and don't press its button.

## Current and voltage sensors

| Part | Fate |
|---|---|
| INA219 (charger line, 0x40, R100) | **keep**: USB-C charger current (about 2.1 A at 45 W, range 3.2 A) |
| ACS712 (ADS A1) | **remove** |
| ×5 voltage sensor (ADS A0) | **remove**: 21 V ÷ 5 = 4.2 V would damage the 3.3 V ADS1115 |
| ADS1115 | **keep**: cliff sensors |

## ADS1115 inputs after the upgrade

| Input | Use |
|---|---|
| A0 | **DC jack charger voltage**: 150 kΩ from the green BMS **C+**, 15 kΩ to GND, ratio ×11 (21 V reads 1.91 V). Separate from the A3 divider; never join their inputs. Plugged in above ~15 V. |
| A1 | **rear cliff sensor** (5 V from ESP32 VIN; aim at the floor just behind the rear wheels) |
| A2 | front cliff sensor |
| A3 | **USB-C input voltage**: 150 kΩ from the + leg of the charger's 10 µF/100 V input capacitor (VBUS), 15 kΩ to GND, ratio ×11 (20 V reads 1.82 V). Optional 100 nF across the 15 kΩ. The 150 kΩ goes on the USB side. |

## HuskyLens power switch (wiring drawing: https://claude.ai/artifact/PxR7isdJbQ1RwFVHiZhV93)

- **NDP6020P** (TO-220, front view, legs G–D–S):
  - **S** → 5 V (ESP32 VIN rail)
  - **D** → HuskyLens + (red)
  - **G** → module **LOAD**
  - **10 kΩ** between G and S
- **D4184 module** (optocoupler version):
  - **+** → 5 V, **−** → GND
  - **PWM** → ESP32 **GPIO18**, input **GND** → ESP32 GND
- HuskyLens − stays on GND.
- GPIO18 high = HuskyLens on; low, or while the ESP32 boots = off. Until the firmware is updated, the HuskyLens stays **off**.
- **Test before connecting the HuskyLens:** PWM to 3.3 V gives about 5 V on D; PWM off gives about 0 V.

## I2C multiplexer: PCA9548A (0x70) (wiring drawing: https://claude.ai/artifact/9V5rxtYLLqyPvkrX1nzLeA)

- **Changed (2026-11-22): on bus 1**, GPIO21 SDA / GPIO22 SCL, with the OLED, the head (camera) ToF, ADS1115 and INA219. VIN → 3.3 V, GND.
- HuskyLens T → **SD0**, R → **SC0** (never straight onto the bus). Bus 2 (GPIO16/17) now has the front and rear ToFs and the LTC2944.
- Firmware: drop bus 1 from 400 kHz to 100 kHz (long head cable, HuskyLens). Select channel 0 only while talking to the HuskyLens, so it can't block the cliff sensor's ADS1115.
- A0/A1/A2 to GND, RST unconnected. If the HuskyLens is not found, add 4.7 kΩ pull-ups from SD0 and SC0 to 3.3 V.
- The firmware turns channel 0 off before cutting the HuskyLens power.

## Human radar: HLK-LD2450

- 5 V → ESP32 VIN, GND, **radar TX → GPIO34**, **radar RX → GPIO19** (ESP32 UART1, 256000 baud, 3.3 V signals).
- Mount it on the body facing forward, with no metal in front. It sees moving people best; it fades on people who stay still and gets confused while the robot drives.

## IR LEDs
Wired straight to 5 V, always on (their light sensor keeps them dark in daylight). Not switched.

## ESP32 pins after the upgrade

| GPIO | Use |
|---|---|
| 18 | HuskyLens power (D4184 PWM) |
| 19 | radar RX (UART1 TX) |
| 34 | radar TX (UART1 RX) |
| 16 / 17 | bus 2 (100 kHz): front ToF 0x30, rear ToF 0x31, LTC2944 0x64 |
| 21 / 22 | bus 1: ADS1115, OLED, INA219, head ToF, PCA9548A (HuskyLens on ch0) |
| 35, 36, 39 | spare (input only) |

## Parts to have on hand
- 10 kΩ ×1 (HuskyLens gate); 2 × (150 kΩ + 15 kΩ): A3 USB-C input and A0 DC jack (green BMS C+) dividers.
- 1 ideal diode module (≥30 V, ≥3 A) for the USB-C charger; a 21 V Li-ion CC/CV charger brick for the green board's jack.
- Heat-shrink or Kapton tape (shunt and BMS are at full pack voltage).
- Dupont/JST leads, standoffs.

## Power-up order
1. Pack + BMS + fuse + switch + big buck. **Measure 7.8 V.**
2. LTC2944: 5 V identity test, then on the pack.
3. MP1584 at 5.1 V, measured with no load.
4. HAT, then the ESP32 and the rest.

## Software to do once wired
- **Firmware:** LTC2944 driver, rear cliff sensor (A1), USB-C input (A3, ×11), DC jack input (A0, ×11, green BMS C+), PCA9548A channel switching, HuskyLens power pin, radar reader.
- **esp32_node / power_node:** LTC2944 as the main battery source, `cells: 5`, warning about 16 V, `internal_ohm` measured on the new pack, ACS712 and divider removed, INA219 kept as charger current.
- **Battery:** coulomb counting with capacity learning (stored in `~/.walle/battery/`). Re-anchor from rest voltage after a gauge reset. UI shows time left / time to full and the adapter voltage.
- **Safety:** rear cliff guard on reversing; calibrate with `cliff_cal`.
- **Sleep:** HuskyLens off in sleep mode.
- **Radar:** `/radar/targets`, dots on the lidar map, a "who's around" tool for Claude.
- **Docs:** pin map (`esp32-pinout.md`), health check rows.
