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

## Temporary battery gauge: INA219 #2 (the LTC2944 blew, 2026-11-28)

- Spare INA219 with the **R005** (3920) as its shunt: 2 mA steps; firmware sets PGA ±80 mV → 16 A range. Remove the board's R100.
- Mount the R005 **in the main battery wire** (thick wires soldered to its ends: cells + side / + bus side), not on the INA219 board. Two thin Kelvin sense wires from the resistor body's ends → **VIN+** (cells side) and **VIN−** (+ bus side). Header: VCC 3V3, GND → system ground (HXYP P−), SDA/SCL → **bus 1** (GPIO21/22), default address **0x40** (no jumper; the charger INA219 is also 0x40 but on bus 2).
- Zero offset (a few mA) measured once with the robot off and subtracted in software.
- Discharge reads positive, charge negative. Bus voltage limit 26 V (pack max 21 V).
- No counting while the robot is off (the ESP32 adds up the current); after a start the % is re-anchored from the rest voltage.
- Firmware to do: read the bus 1 INA219 (0x40) as the battery source.
- Before buying another LTC2944: find out why it died (mislabelled LTC2941/2942 on 21 V?).

## Battery gauge: LTC2944 (blown; kept for reference) (CJMCU-294-style board, printed LTC2944)

- **Shunt:** remove the stock **R050** (2512) and solder the **R005** (3920; it overhangs the pads). Calibrate afterwards.
- **S+** → battery side. **S− / S1** → load node. Both the robot **and** the charger connect here.
- One thin GND wire to battery − for reference. Solder the thick main wires to the shunt ends (the terminal holes are small).
- **Header:**
  - VCC → ESP32 3.3 V (board pull-ups only; the chip runs from the battery),
  - GND → GND,
  - SCL → GPIO27, SDA → GPIO16 (**bus 2**, where the HuskyLens used to be, with the front/rear ToFs),
  - ALC → leave unconnected.
- I2C address 0x64.
- **Before connecting 21 V:** power S+ from 5 V and check that it reads about 5 V. That rules out a mislabelled LTC2941/2942/2943, which would die at 21 V.

## Charger: 45 W USB-C PD board (2S–6S)

- On the back, bridge **5S only**; remove solder from 4S/3S/2S. Leave **Li-Fe open**. **30W** pad open = full 45 W (check the listing).
- Charger **+** → ideal diode (LM74700 / LTC4357 / LM5050 type, ≥30 V, ≥3 A) → INA219 VIN+; INA219 VIN− → the + bus (LTC2944 S−). **Not** straight to the cells.
- Charger **−** → the BMS **P−** pad (with the big buck's IN−), **not** B− or the cells' −: this BMS (HXYP-5S-B530) switches the negative side, so only on P− can it stop charging when a cell is full.
- **Second charger (redundancy, never at the same time):** a 21 V Li-ion CC/CV brick in the green BMS board's own DC jack. The green board is **not modified**. The jack already blocks reverse current (measured 2026-11-25: 7.5 V open, 0.033 V with 10 kΩ across). A thin sense wire from its **C+** goes to a **500 kΩ / 25 kΩ (15k + 10k) divider → ADS A0** (as built 578 kΩ / 19.5 kΩ, ×30.6; plugged in above ~15 V). The jack's charging current comes from the LTC2944 (exact with the robot off, net when on).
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
| A0 | **DC jack charger voltage**: green BMS **C+** → top resistor → A0 → bottom resistor → GND. **As built (measured 2026-11-27): 578 kΩ / 19.5 kΩ, ratio ×30.6** (21 V reads 0.69 V). Fine-tune the ratio against a multimeter on C+ once the firmware reads it. Separate from the A3 divider; never join their inputs. Plugged in above ~15 V. |
| A1 | **rear cliff sensor** (5 V from ESP32 VIN; aim at the floor just behind the rear wheels) |
| A2 | front cliff sensor |
| A3 | **USB-C input voltage** (as built: **102 kΩ / 15 kΩ, ×7.8**; 20 V reads 2.56 V): 102 kΩ from the + leg of the charger's 10 µF/100 V input capacitor (VBUS), 15 kΩ to GND, ratio ×11 (20 V reads 1.82 V). Optional 100 nF across the 15 kΩ. The 150 kΩ goes on the USB side. |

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

- **Changed (2026-11-28): on bus 2**, GPIO16 SDA / GPIO27 SCL, with the front/rear ToFs, LTC2944 and INA219. VIN → 3.3 V, GND.
- HuskyLens T → **SD0**, R → **SC0** (never straight onto the bus). Bus 1 (GPIO21/22) has only the head ToF, OLED and ADS1115.
- Firmware: select channel 0 only while talking to the HuskyLens, so it can't block the rest of bus 2. Bus 1 keeps the long head cable: 100 kHz there too.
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
| 16 / 27 | bus 2 (100 kHz): front ToF 0x30, rear ToF 0x31, LTC2944 0x64, INA219 0x40, PCA9548A 0x70 with the HuskyLens on channel 0 (SCL moved from 17 to 27: GPIO17 shorted on this board) |
| 21 / 22 | bus 1: ADS1115, OLED, head ToF, battery INA219 0x40 (temporary gauge) |
| 35, 36, 39 | spare (input only) |
| 17 | do not use (shorted to ground on this board) |

## Parts to have on hand
- 10 kΩ ×1 (HuskyLens gate); 150 kΩ + 15 kΩ (A3 USB-C divider, ×11); A0 DC jack divider: built as 578 kΩ / 19.5 kΩ (×30.6).
- 1 ideal diode module (≥30 V, ≥3 A) for the USB-C charger; a 21 V Li-ion CC/CV charger brick for the green board's jack.
- Heat-shrink or Kapton tape (shunt and BMS are at full pack voltage).
- Dupont/JST leads, standoffs.

## Power-up order
1. Pack + BMS + fuse + switch + big buck. **Measure 7.8 V.**
2. LTC2944: 5 V identity test, then on the pack.
3. MP1584 at 5.1 V, measured with no load.
4. HAT, then the ESP32 and the rest.

## Charging dock (planned)

See [docking-plan.md](docking-plan.md): lidar + retroreflective tape (chosen) or an IR beacon to line up, rear spring contacts, 24 V dock into the robot's XL4015, docking detected on the A0 divider.

## Software status (2026-11-29)

Done: ESP32 fw 8 (all devices, raw frames, mux, HuskyLens power, radar, both INA219s, rear cliff); Pi parser, esp32/power/base nodes, battery INA219 as the gauge (5S), charger detection (A0 ×30.6, A3 ×7.8), `/radar/targets`, radar people on the lidar page, Claude `find_people` + radar in `who_is_there` / `get_surroundings`, rear cliff guard (reverse, after `cliff_cal --rear`), HuskyLens off in sleep, device check with raw values. Charger INA219 offset measured (−2.3 mA).

Still to do: run `cliff_cal` (front: saved threshold is from the old sensor) and `cliff_cal --rear`; measure `internal_ohm` on the 5S pack from the battery log; LTC2944 driver when a working one arrives.

## Software to do once wired (original list)
- **Firmware:** LTC2944 driver, rear cliff sensor (A1), USB-C input (A3, ×11), DC jack input (A0, ×30.6 as built, green BMS C+), PCA9548A channel switching, HuskyLens power pin, radar reader.
- **esp32_node / power_node:** LTC2944 as the main battery source, `cells: 5`, warning about 16 V, `internal_ohm` measured on the new pack, ACS712 and divider removed, INA219 kept as charger current.
- **Battery:** coulomb counting with capacity learning (stored in `~/.walle/battery/`). Re-anchor from rest voltage after a gauge reset. UI shows time left / time to full and the adapter voltage.
- **Safety:** rear cliff guard on reversing; calibrate with `cliff_cal`.
- **Sleep:** HuskyLens off in sleep mode.
- **Radar:** `/radar/targets`, dots on the lidar map, a "who's around" tool for Claude.
- **Docs:** pin map (`esp32-pinout.md`), health check rows.
