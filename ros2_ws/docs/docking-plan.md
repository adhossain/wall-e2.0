# Charging dock plan (planned, December 2026)

Goal: when the battery is low, WALL-E drives to its charging dock, reverses
onto it, charges, and knows that it is charging. The house map (lidar) and
"where the dock is" are software; this page is the hardware to find the dock
precisely and to connect to it.

The charging contacts are at the **back** of the robot. No rear camera is
needed: the 360° lidar and the rear ToF already see behind it.

## How docking works

1. **Approach (map):** navigate to a pre-dock pose about 60–80 cm in front of
   the dock, facing away from it (a car-like robot cannot turn on the spot, so
   reversing straight in is the natural final move).
2. **Line up while reversing:** option A (lidar + reflective tape, chosen) or
   option B (IR beacon) below.
3. **Last centimetres:** the rear ToF gives the distance to the dock face;
   reverse slowly until it reads the stop distance or the contacts touch.
4. **Docked = charging voltage on the contacts:** the ADS1115 A0 divider (the
   old DC-jack input, ×30.6) reads the dock's ~24 V the moment the contacts
   touch, and the battery INA219 shows current going in. No extra sensor.

## Option A (chosen): lidar + retroreflective tape

The RPLIDAR C1 reports reflection strength (intensity) with every point.
Retroreflective tape returns far more light than walls or furniture, so it
appears as bright spikes. A known pattern of strips gives the dock's exact
position and angle.

- **Tape:** retroreflective tape (the silver/white "prismatic" kind used on
  vehicles and safety vests), about BDT 100–200. Use **silver/white**: coloured
  versions reflect less of the lidar's infrared. A 1 m × 5 cm honeycomb roll
  (Daraz, ~BDT 70) is plenty; cut it in half lengthwise for 2.5 cm strips.
- **Pattern:** three vertical strips on the dock's front face, each **2.5 cm
  wide**, at **−6 cm, 0 and +4 cm** from the dock's centre line. The spacing is
  deliberately unequal so the software can tell left from right.
- **Height:** the strips must cross the **lidar's scan plane, 20.5 cm above
  the floor** (laser_joint in the URDF). Make them about 10 cm tall, from 15 to
  26 cm, so small tilts don't matter. The dock's back panel must therefore be
  at least ~28 cm tall.
- **Matte background:** paint or cover the panel around the strips in matte
  black or dark fabric, so only the strips are bright.
- **Software (later):** find intensity peaks in the scan, match the 3-strip
  pattern, compute the dock pose, steer the reverse approach on it.

## Option B (backup / no-map): IR beacon

Like a robot vacuum: the dock sends two coded infrared beams; the robot steers
to where both overlap.

- **Dock:** a small controller (ESP8266 or ATtiny/Arduino) drives **two 940 nm
  IR LEDs** at 38 kHz, the left LED sending code "L", the right one code "R".
  Each LED sits in a short tube or behind a divider, so the two beams overlap
  only in a narrow band along the centre line.
- **Robot:** **two IR receivers (TSOP38238 or similar)** at the rear corners,
  outputs to spare ESP32 input pins **GPIO35 and GPIO36** (input-only, fine for
  receivers), 3.3 V and GND.
- **Steering:** hearing only "L" → the dock is to one side, only "R" → the
  other, both → on the centre line, reverse straight.
- Coarser than option A, but works without a map, in the dark, and at a few
  metres.

## Contacts and charging path

- **Robot rear:** two **spring contacts** (pogo pins or springy brass/steel
  leaves), about **5 cm above the floor** (to be set by the rear's shape),
  **8 cm apart**: + on the right, − on the left when you stand behind the robot
  looking at its back. Facing the dock's front (from where the robot comes), the
  dock's **+ plate is therefore on the left**.
- Drawing: https://claude.ai/artifact/4NwsLwhksC4KJ9XmuLYQrC
- **Dock:** two **copper or brass plates**, **5 cm wide × 3 cm tall**, at the
  same height and spacing, wide enough to accept ±2 cm of misalignment.
  A gentle slope or guide rails help centre the robot.
- **Dock power:** a **24 V, 2–3 A** mains adapter → (2–3 A fuse) → the plates.
- **In the robot:** contacts → **XL4015 CC/CV** (21.0 V, 1.5 A; set as in the
  charger notes: CV measured after the diode at a ~20 mA load) → **diode**
  (regular is OK when set that way; ideal diode better) → the + bus.
- **Important:** the contact **−** goes only to the XL4015's **IN−** (its R050
  current sense is between IN− and OUT−), never straight to the robot's ground,
  or its current limit is bypassed.
- **Safe when undocked:** the diode keeps the battery off the contacts, so the
  exposed rear contacts are dead when the robot drives around.
- **Detection:** the A0 divider's top resistor goes to the contact **+** (after
  the contact, before the XL4015). 24 V reads ≈ 0.78 V at A0.

## Shopping list

| Item | For |
|---|---|
| Retroreflective tape | option A |
| 2 spring contacts (pogo pins or brass leaves) | robot rear |
| 2 copper/brass plates (5 × 3 cm) | dock |
| 24 V 2–3 A adapter + fuse | dock power |
| XL4015 (you have one) + diode | robot charging |
| *Option B only:* 2 × 940 nm IR LEDs, small controller, 2 × TSOP38238 | IR beacon |
