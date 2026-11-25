# WALL-E 2.0: building and installing the whole system

This guide takes you from blank SD cards and a blank ESP32 to a working robot.
It covers the hardware, how it's wired, what each piece of software does, how
to install it and how to check that it works.

The more detailed references are linked where they apply:

| Document | What's in it |
|---|---|
| [esp32-pinout.md](esp32-pinout.md) | every ESP32 wire, the sensor dividers, the power budget |
| [ros2-camera-setup.md](ros2-camera-setup.md) | why the camera needs a source-built libcamera |
| [../README.md](../README.md) | the ROS 2 software: packages, topics, modes, Claude mode |
| [carrier/wall-e-carrier.html](carrier/wall-e-carrier.html) | the ESP32 carrier board layout (open it in a browser) |
| `../../firmware/esp32/walle/walle.ino` | the ESP32 firmware; its top comment lists the serial protocol |

---

## 1. The system at a glance

```
                     Wi-Fi ── browser: https://<pi>:5000 (web console)
                                │
   ┌────────────────────────────┴───────────────────────────────┐
   │  Raspberry Pi 4 (4 GB), Ubuntu 24.04, ROS 2 Jazzy          │
   │   + Adeept Robot HAT V3.1                                  │
   │       PCA9685 0x5F: rear motors, steering servo, pan/tilt  │
   │       MPU6050 0x68: IMU                                    │
   │       buzzer (unused), WS2812 LEDs, IR receiver            │
   │   + Codec Zero sound board on I2S: speaker + mic           │
   │   + camera (CSI), heatsink fan (GPIO26)                    │
   │   USB: RPLIDAR C1, ESP32 (flashing only)                   │
   │   UART /dev/ttyS0 (GPIO14/15) ─────────────┐               │
   └────────────────────────────────────────────┼───────────────┘
                                                │ 3 wires, 115200 baud
   ┌────────────────────────────────────────────┴───────────────┐
   │  ESP32 DevKit V1: the sensor board                         │
   │   I2C bus 1: ADS1115 (battery, current, cliff), OLED,      │
   │              head VL53L1X                                  │
   │   I2C bus 2: front + rear VL53L1X, HuskyLens               │
   │   GPIO: both wheel encoders                                │
   └────────────────────────────────────────────────────────────┘
```

Why the ESP32: the encoders produce thousands of edges a second, and the cliff
sensor has to be sampled steadily. Both are easy for a microcontroller and
costly on a Pi running Linux. The ESP32 reads every sensor and sends the
results to the Pi as text lines. The Pi keeps the motors, servos, camera,
lidar, IMU and all the decision-making.

## 2. Parts

| Part | Notes |
|---|---|
| Hiwonder Ackermann chassis | rear-wheel drive, servo steering, 6 V motors with quadrature encoders |
| Raspberry Pi 4 Model B, 4 GB | 32 GB+ SD card |
| Adeept Robot HAT V3.1 | PCA9685 at **0x5F** (not 0x40), motor driver, MPU6050, buzzer, WS2812 and IR ports, UART connector |
| 2S Li-ion pack + BMS | 8.4 V full; the console counts 7.7 V (loaded) as full and 6.0 V as empty |
| ESP32 DevKit V1 (30-pin) | the current board has a CH343 USB chip (`/dev/ttyACM0`); a CP2102 board works the same |
| Buck converter | feeds the ESP32's VIN at **5.0 V** |
| ADS1115 module | 16-bit ADC, address 0x48 |
| "Voltage Sensor" module | 30k/7.5k divider (÷5), battery voltage on ADS A0 |
| ACS712ELC-30A | robot load current (battery → HAT) on ADS A1, through a 10k/10k divider |
| INA219 module (stock 0.1 Ω shunt) | charger current (charger → battery), I2C 0x40; up to 3.2 A |
| Cliff sensor (analog IR) | ADS A2; floor reads ~2.2 V, a drop reads low |
| 3 × VL53L1X ToF | front and rear bumpers, and one on the pan/tilt head, mounted on the HuskyLens's lower tab (~2.5 cm under its lens, looking the same way), so it ranges whatever is in the middle of the HuskyLens picture |
| HuskyLens | on the pan/tilt head, in **I2C** protocol mode |
| SH1106 OLED 128×64 | status screen, mounted upside down |
| RPLIDAR C1 | USB (CP2102N chip) |
| Pi camera (OV5647, wide IR lens) | CSI |
| Raspberry Pi Codec Zero (DA7212) | speaker and mic, wired to the Pi 4's I2S pins (section 7) |
| 5 V fan + NPN transistor | Pi heatsink, switched by GPIO26 |

## 3. Wiring

### 3.1 On the Pi and the HAT

| Pi / HAT | Goes to |
|---|---|
| I2C (GPIO2/3) | the HAT's own PCA9685 (0x5F) and MPU6050 (0x68), and the Codec Zero's DA7212 (0x1A). |
| PCA9685 channels 8-15 | the HAT's motor driver: left motor = port 1 (M2), right = port 2 (M1) |
| PCA9685 channel 3 | steering servo (the header printed "CH4": the silkscreen is offset by one) |
| PCA9685 channels 2 / 4 | gimbal pan / tilt |
| GPIO18, 19, 20, 21 | I2S to the Codec Zero (section 7). The HAT buzzer, which shared GPIO18, is disconnected (2026-11-25); beeps play on the speaker |
| GPIO12 | IR receiver (HAT port) |
| GPIO10 (SPI MOSI) | WS2812 LED strip (HAT port), 16 LEDs |
| GPIO26 | heatsink fan, through an NPN switch (the kernel's gpio-fan overlay: on at 60 °C) |
| GPIO14 / GPIO15 | the ESP32 link (the HAT's UART connector carries these directly) |
| CSI | camera |
| USB | RPLIDAR C1, ESP32 (only when flashing) |

### 3.2 The ESP32 sensor board

The full table, with every sensor's wiring and why, is in
[esp32-pinout.md](esp32-pinout.md). In short:

| ESP32 | Function | Goes to |
|---|---|---|
| 21 / 22 | I2C bus 1 SDA / SCL, 400 kHz | ADS1115 0x48, OLED 0x3C, head VL53L1X 0x29, INA219 0x40 |
| 16 / 17 | I2C bus 2 SDA / SCL, 100 kHz | front VL53L1X (0x30), rear VL53L1X (0x31), HuskyLens 0x32 (T = SDA, R = SCL) |
| 4 / 13 | XSHUT front / rear ToF | the bumper ToFs' XSHUT pins |
| 25 / 26 | left encoder A / B | left motor encoder |
| 32 / 33 | right encoder A / B | right motor encoder |
| 14 | UART2 TX | Pi pin 10 (GPIO15, RXD) |
| 23 | UART2 RX | Pi pin 8 (GPIO14, TXD) |
| GND | | Pi pin 6, and every sensor |
| VIN | 5 V in from the buck, 5 V out | HuskyLens, ACS712, cliff sensor |
| 3V3 | 3.3 V out | ADS1115, OLED, the three ToFs, both encoders |
| 18, 19, 27, 34, 35, 36, 39 | spare | |

ADS1115 channels: **A0** battery (voltage sensor module), **A1** ACS712 (via
10k/10k), **A2** cliff sensor, **A3** spare. Run the ADS1115 from **3.3 V**:
its inputs must never exceed its supply.

Rules that matter:

- **Common ground everywhere:** battery −, buck, ESP32, Pi.
- **The ESP32's VIN comes from the buck only**, never from the Pi's 5 V as
  well. USB for flashing is fine at the same time (same ground).
- **TX goes to RX** across the link. Both sides are 3.3 V: no level shifter.
- I2C names: SCL = SCK = CLK (clock), SDA = DAT (data). Match names, not
  positions. The ESP32's own "SCK" pin (GPIO18) is SPI: don't use it for I2C.
- **Two current sensors, one per direction:**

  ```
                  ┌── ACS712 IP+ → IP- ──► HAT battery input     (robot load)
  BMS P+ ─────────┤
                  └── INA219 VIN- ◄ VIN+ ◄── charger socket +    (charge current)
  ```

  "Charging" comes from the INA219 alone, so the robot's own draw can't
  flip it. Battery net = charger − load. The INA219's VIN- reads the pack
  voltage even with the charger unplugged; if it floats, a power wire is off.

### 3.3 Power

| Supply | Feeds |
|---|---|
| 2S pack via BMS → ACS712 → HAT | motors, servos, the Pi (HAT regulator) |
| buck converter (5.0 V) → ESP32 VIN | the ESP32 and every sensor on it (~630 mA peak) |
| ESP32 3V3 regulator | ToFs, ADS1115, OLED, encoders (~260 mA) |

## 4. The software

### 4.1 What's in the repository

```
wall-e/
├── firmware/esp32/          ESP32 code (Arduino sketches)
│   ├── walle/               THE firmware: streams every sensor to the Pi
│   ├── esp.sh               build / flash / monitor / reset from the Pi
│   ├── setup_toolchain.sh   installs arduino-cli, the esp32 core, libraries
│   └── diag, test, ...      bench-test sketches (see 6.4)
├── ros2_ws/                 the ROS 2 workspace
│   ├── src/
│   │   ├── walle_hardware/  one node per device + drivers
│   │   ├── walle_behaviors/ autonomy, vision, lidar filter
│   │   ├── walle_web/       web console, audio, Claude mode
│   │   ├── walle_interfaces/ messages
│   │   ├── walle_tools/     calibration tools
│   │   ├── walle_bringup/   launch files, walle.yaml, URDF, services, setup_pi.sh
│   │   └── camera_ros/      camera driver (git submodule, patched at setup)
│   ├── camera/setup_camera.sh   ROS 2 + libcamera install (run first)
│   ├── patches/             the camera_ros patch
│   └── docs/                this guide and the references
└── oldfirmware/             the pre-ROS firmware, for reference
```

### 4.2 What runs on the Pi

Two systemd services:

| Service | Runs |
|---|---|
| `walle.service` | `ros2 launch walle_bringup robot.launch.py`: every robot node, each its own process (a crash restarts that node only) |
| `wall-e-camera.service` | `ros2 launch walle_bringup camera.launch.py`: camera_ros, publishing `/camera/image_raw`. It's separate so video survives robot restarts. |

The main nodes:

| Node | Does |
|---|---|
| `esp32` | owns `/dev/ttyS0`. Publishes `/range/front`, `/range/rear`, `/range/head`, `/esp32/encoders`, `/esp32/cliff_v`, `/esp32/analog`; forwards the OLED picture |
| `base` | motors, steering, odometry, and **every safety guard** (cliff, collision, stall). All driving goes through it |
| `power` | battery voltage, charging current, cliff detection (reads the ADS1115 through `esp32`) |
| `imu` | MPU6050 → `/imu/data` |
| `lidar`, `scan_filter` | RPLIDAR C1 → `/scan` → `/scan_filtered` |
| `gimbal`, `leds`, `buzzer`, `ir_remote`, `oled` | the HAT's devices; the OLED picture goes through `esp32` |
| `behaviours`, `vision` | autonomy modes, camera modes, follow |
| `husky_track` | keeps a HuskyLens target centred with the gimbal |
| `web` | the console on port 5000, health checks, audio, Claude mode |

**CPU.** The nodes run on rclpy's `EventsExecutor`, which costs much less per
callback on the Pi than the standard executor. It's still marked experimental
in Jazzy. If a node misbehaves, set `Environment=WALLE_EXECUTOR=single` in
`walle.service` to go back to the standard one.

While asleep, the ESP32 goes quiet, and node status and idle timers slow down.
Awake rates are untouched. Measured on this robot: about 8% CPU asleep and
about 45% awake (with the camera streaming to a browser).

Settings live in `ros2_ws/src/walle_bringup/config/walle.yaml`. Measured values
(steering, IMU level, cliff threshold, gimbal limits) are saved to
`~/.walle/calibration.json` and override the YAML at start-up. **Back that
file up; never delete it.**

### 4.3 The ESP32 firmware and the serial link

`firmware/esp32/walle/walle.ino`:

- Encoders are decoded in interrupts (full quadrature, x4). Both count up
  going forward.
- The ADS1115 runs in its own task at 860 samples/s. Every conversion is the
  cliff sensor, except every 8th, which goes to battery, current or spare in
  turn.
- The ToFs run continuously (long mode, 33 ms timing budget). If one goes
  silent for 1.5 s (for example after a power blip resets it), the firmware
  sets it up again.
- A watchdog restarts the board if its main loop stalls for 5 s.
- If the cliff reading is ever more than 50 ms old, it's reported as "none",
  never as the last value. A stuck ADC must not keep saying "floor".

Every frame is a text line, `$<type>,<fields>*<checksum>`, where the checksum is
the XOR of the characters between `$` and `*`, as in NMEA:

| Frame | Rate | Content |
|---|---|---|
| `$S,ms,encL,encR,cliff_mV` | 100 Hz | encoder counts (cumulative), cliff reading (−1 = none) |
| `$T,id,mm,status` | ~27 Hz per sensor | one ToF reading: `h` head, `f` front, `r` rear; VL53L1X status (0 = valid, 254 = timeout) |
| `$A,a0_mV,a1_mV,a3_mV` | 4 Hz | ADS pin voltages, before the dividers (the Pi applies them) |
| `$P,shunt_uV,bus_mV` | 10 Hz | INA219: shunt voltage (÷ 0.1 Ω = amps into the battery) and VIN- voltage |
| `$I,fw,uptime,flags,badL,badR,rx_bad,tof_restarts,quiet` | 1 Hz | firmware version, which devices are working |
| `$H,algo,frame,learned,n,[k,id,x,y,w,h]…` | 10 Hz | HuskyLens results (fw 6): up to 8 objects, `b` = box (centre, size), `a` = line arrow; 320×240, id 0 = not learned |
| `$D,page,hex` (Pi → ESP32) | on change | one 128-byte OLED page |
| `$O,0/1` (Pi → ESP32) | | OLED off / on |
| `$K,algo` `$L,id` `$F` `$N,id,name` (Pi → ESP32) | | HuskyLens mode (0 face … 6 classify), learn, forget all, screen name |
| `$Z,0/1` (Pi → ESP32) | every 5 s while asleep | quiet mode (fw 7). Sensors keep running, but frames slow to S 4 Hz, ToF 2 Hz each, P 2 Hz, A/H 1 Hz. It lapses on its own 15 s after the last `$Z,1`. |

The Pi side is `walle_hardware/drivers/esp32_link.py` (parser, unit-tested in
`test/test_esp32_link.py`) and `walle_hardware/esp32_node.py`. If the ESP32
restarts, its counts start from zero again. The node folds that into an
offset, so odometry doesn't jump.

**HuskyLens.** The ESP32 asks it for results 10 times a second over I2C and
forwards them as `$H`. The `esp32` node publishes them on `/huskylens/results`
(JSON) and takes `/huskylens/command`:
- `mode face|tracking|objects|line|colour|tag|classify`
- `learn <id> [name]`
- `name <id> <name>`
- `forget`

The mode and the names you give learned IDs are kept per mode in
`~/.walle/huskylens.json`. They're re-applied when the board restarts.

In the console, the **HuskyLens** panel selects the mode and learns or names
IDs. **Show on video** draws its boxes over the Pi camera picture
(`/api/huskylens`, polled 8×/s). Known IDs are green, unlearned ones amber.
The HuskyLens can't stream its own video; only its results come over the
wire.

**Tracking.** The `husky_track` node (walle_behaviors) turns the gimbal to keep
the chosen target in the middle of the HuskyLens picture. The head ToF sits just
under the lens, so the distance it reads is then the target's distance. You
start it from the console: tap a box on the video, or press **Track this ID**.
Over HTTP it's `huskyTrack id <n> | near <x> <y> | off`.

Any manual gimbal move pauses tracking for 2 s. If the head turns *away* from
the target, flip `husky_track.pan_sign` / `tilt_sign` in `walle.yaml`. While
tracking is on, the robot doesn't fall asleep.

## 5. Installing the Pi 4 from scratch

### 5.1 The operating system

1. With Raspberry Pi Imager, write **Ubuntu Server 24.04 LTS (64-bit)** to the
   SD card. In its settings, set the hostname (`wall-e`), your user, Wi-Fi
   and SSH.
2. Boot, log in over SSH, update:

   ```bash
   sudo apt update && sudo apt full-upgrade -y && sudo reboot
   ```

### 5.2 Get the code

```bash
sudo apt install -y git
git clone --recurse-submodules https://github.com/adhossain/wall-e2.0.git ~/wall-e
```

(Already cloned without `--recurse-submodules`? `setup_pi.sh` fetches the
camera driver submodule itself.)

### 5.3 ROS 2 and the camera library

```bash
cd ~/wall-e/ros2_ws/camera
./setup_camera.sh        # ~1 hour: ROS 2 Jazzy, then libcamera built from source
```

This installs ROS 2 Jazzy, builds the **Raspberry Pi fork of libcamera** into
`/usr/local` and adds you to the `video` group. Never install
`ros-jazzy-camera-ros` or `ros-jazzy-libcamera` from apt: their libcamera
shadows the Pi fork and the camera crashes on start. The script refuses to
continue if it finds them. Background:
[ros2-camera-setup.md](ros2-camera-setup.md).

### 5.4 The robot

```bash
cd ~/wall-e/ros2_ws
src/walle_bringup/scripts/setup_pi.sh
sudo reboot
```

The script is safe to run again. It:

1. installs the apt packages (hardware libraries, Flask, OpenCV, espeak-ng, ...)
2. adds the boot config lines: I2C, SPI, `enable_uart=1`, the fan overlay
3. **turns the serial console off**: removes `console=serial0` from
   `/boot/firmware/cmdline.txt` (backup `cmdline.txt.bak-serial`) and masks
   `serial-getty@ttyS0`. The port belongs to the ESP32.
4. adds your user to `dialout`, `video` and the other hardware groups
5. installs `uhubctl`, the sleep-mode governor access, the `walle-power` sudo
   rule (power buttons, plus USB-A port power so the lidar stops while asleep)
   and the sound board (`scripts/audio_setup.sh`, section 7)
6. installs the **ESP32 toolchain** (`firmware/esp32/setup_toolchain.sh`)
7. checks out and patches `camera_ros`, runs `rosdep`, builds the workspace
8. creates the HTTPS certificate and installs and enables both services

After the reboot:

```bash
systemctl status walle wall-e-camera
journalctl -u walle -f
```

The console is at `https://wall-e.local:5000` (or the Pi's IP). Accept the
self-signed certificate.

### 5.5 Optional extras

- **Claude mode:** install Claude Code for the same user and log in once.
  Details: [../README.md](../README.md) (Claude mode).
- **Voices:** Piper voices go in `~/.local/share/piper` (`en_US-lessac`,
  `bn_BD-google`), and the Vosk English model in `~/.local/share/vosk`. Without
  them, speech falls back to espeak-ng and "Hey WALL-E" is unavailable.

## 6. The ESP32

### 6.1 Toolchain

`setup_pi.sh` already ran `firmware/esp32/setup_toolchain.sh`. It installs
arduino-cli 1.1.1 in `~/.local/bin`, the `esp32:esp32` core 3.3.12 and the
libraries VL53L1X 1.3.1 (Pololu), Adafruit ADS1X15 2.6.2, Adafruit BusIO 1.17.4
and U8g2 2.36.19. These are the versions the robot was built and tested with.

### 6.2 Flash the firmware

Plug the ESP32 into a Pi USB port. The buck converter can stay connected.

```bash
cd ~/wall-e/firmware/esp32
./esp.sh ports           # lists USB serial ports; the lidar's CP2102N is skipped
./esp.sh flash walle     # compile (first time ~15 min: U8g2 is big) and write
./esp.sh reset           # only if it stays silent afterwards (see 9)
```

Then unplug USB if you like: the robot only uses the 3-wire serial link.

### 6.3 Check it

With the robot service running:

```bash
source /opt/ros/jazzy/setup.bash && source ~/wall-e/ros2_ws/install/setup.bash
ros2 topic echo --once /esp32/status --field data   # link_up, devices, rates
ros2 topic echo /range/front
```

The console's **health** check (`/api/health`) lists the ESP32 board, the
ADC, battery, current sensor, all three ToFs and the HuskyLens.

Without ROS, you can watch the raw frames over USB with `./esp.sh monitor`.
Opening the USB port restarts the ESP32.

### 6.4 The bench sketches

| Sketch | For |
|---|---|
| `walle` | the robot firmware |
| `diag` | full hardware check printed over USB once a second; `./esp.sh enc` shows live encoder counts from it |
| `test` | blink + I2C scan of both buses |
| `uarttest` | Pi link check (echo); `AUTOSWAP 1` also tries crossed TX/RX |
| `diag2`, `xshut`, `xpin`, `pintest`, `linecheck` | I2C line levels, ToF address sequencing, individual pins |

After any bench sketch, flash `walle` again before running the robot.

## 7. The sound board (Raspberry Pi Codec Zero)

The Codec Zero (DA7212 codec, on-board mic, speaker connector) is wired to the
Pi 4 with jumper wires, since the Robot HAT covers the header. (Until
2026-11-24 it sat on a separate Pi Zero that served it over USB.)

| Codec Zero | Pi 4 pin | GPIO |
|---|---|---|
| 3V3 / GND | 1 / 6 | |
| SDA / SCL | 3 / 5 | GPIO2 / GPIO3 (codec at 0x1A) |
| BCLK | 12 | GPIO18 |
| LRCLK (WS) | 35 | GPIO19 |
| codec DOUT (mic data) | 38 | GPIO20 |
| codec DIN (speaker data) | 40 | GPIO21 |

The pins are fixed: the Pi 4's I2S only comes out on GPIO18-21. The HAT's
buzzer used GPIO18, so it is disconnected, and the `buzzer` node plays its
beeps on the speaker. Nothing else may claim GPIO18 as a GPIO.

`setup_pi.sh` runs `walle_bringup/scripts/audio_setup.sh`, which:

1. builds and installs our overlay `walle_bringup/alsa/walle-codeczero.dts` and
   adds `dtoverlay=walle-codeczero` to `/boot/firmware/config.txt` (reboot).
   It makes the Pi the I2S clock master. The official `rpi-codeczero` makes
   the codec the master, and that failed here ("I2S SYNC error") while the
   HAT's buzzer was still on GPIO18, loading the codec's bit clock,
2. installs `walle_bringup/alsa/asound.conf` as `/etc/asound.conf`: shared
   devices `walle_out` (dmix) and `walle_in` (dsnoop), so speech, beeps and
   the mic work from several programs at once,
3. adds your user to the `audio` group (reboot),
4. after the reboot (run it again): restores the on-board-mic + speaker mixer
   preset from `walle_bringup/alsa/`, unmutes the speaker stage
   (`Headphone`), sets the mic gain (`Mic 2 Volume` 7, `ADC HPF` on) and saves
   it with `alsactl store`, so it comes back at every boot.

At boot, `walle-audio-check.service` (also installed by `audio_setup.sh`)
checks that the card came up with its DMA buffer and rebuilds it if not: a
start-up race once left it refusing every open with "Invalid argument".

Test: `aplay -D walle_out some.wav`, `arecord -D walle_in -f S16_LE -r 48000
-c 2 -d 3 test.wav`. The speaker volume is the web console's slider (saved in
`~/.walle/audio_volume`).

## 8. Calibration: once after building, again after moving a sensor

With the robot running (`sudo systemctl restart walle` after saving each):

1. **Steering:** console → Drive → Calibrate steering → Save.
2. **IMU level and yaw sign:** `ros2 run walle_tools imu_level`.
3. **Cliff threshold:** `ros2 run walle_tools cliff_cal`, over every floor
   type and a real edge.
4. **Current sensors:** ACS712 zero with `ros2 run walle_tools current_cal`
   (until then: 1.25 V at 0 A, 33 mV/A at the ADS pin). INA219 zero: with the
   charger unplugged, put the reading (about −0.002 A) in
   `esp32.ina219.offset_a`. Live view of both: `firmware/esp32/esp.sh power`.
5. **Battery voltage:** compare the console with a meter at the pack and set
   `power.battery.calibration` in `walle.yaml`.
6. **Encoder counts per metre:** drive a measured distance and set
   `base.encoder.counts_per_m_left/right`.
7. **Lidar pose and self mask:** URDF `laser_joint`, then
   `ros2 run walle_tools lidar_mask`.
8. **ToF positions:** URDF frames `front_sonar` / `rear_sonar` (the bumper
   ToFs use them) and the collision distances in `walle.yaml`.

## 9. Troubleshooting

| Symptom | Cause and fix |
|---|---|
| ESP32 status `link_up: false`, but the board has power | Most likely something opened its USB port and left it in the **bootloader**. The usual culprit is a lidar driver set to probe every port (`lidar.port` must name the C1's by-id path). Fix: `firmware/esp32/esp.sh reset`, or press EN. |
| Lidar keeps spinning while asleep | This C1 ignores "motor speed 0", so the lidar node cuts USB-A power (`lidar.usb_power_off`). `/lidar/status` → `usb_power.error` says why it failed. Usually the `walle-power` sudoers rule isn't installed. All four USB-A ports go off together, ESP32 USB included. That's harmless: it runs on UART + HAT power. Plug into the ESP32 to flash it only while the robot is awake. |
| `Permission denied: /dev/ttyS0` | A serial login is on the port. Check `systemctl is-enabled serial-getty@ttyS0` says `masked` and `cmdline.txt` has no `console=serial0`. Reboot after changing it. |
| Failed logins on ttyS0 in the journal | Same: the getty is reading the ESP32's frames as user names. |
| A ToF reads NaN | The firmware restarts silent ToFs by itself (`tof_restarts` in `/esp32/status` counts it). If it stays NaN: wiring, or two sensors at the same address (XSHUT wires swapped). |
| A ToF reads +inf | Not a fault: nothing within range ("no echo"). |
| HuskyLens missing | Its menu → General Settings → Protocol Type must be **I2C**. T = SDA (GPIO16), R = SCL (GPIO17). |
| Cliff guard: "cliff sensor silent" | No cliff readings: ESP32 link down, or ADS1115 missing (check `devices.ads`). Driving forward is refused until it's back. That's the safe failure. |
| Encoders count the wrong way | Swap A and B at the ESP32, or set `base.encoder.left_invert/right_invert`. |
| Camera service crashes on start | An apt libcamera is shadowing the Pi fork: `apt remove ros-jazzy-libcamera ros-jazzy-camera-ros`, then rebuild camera_ros. |
| camera_ros build fails with `-Werror` / `dynamic_extent` | The patch wasn't applied or the flags weren't passed: rerun `setup_pi.sh`. |
| `esp.sh: several free ports` | Set `ESP_PORT=/dev/ttyACM0` (or whichever `esp.sh ports` names). |
| Wrong I2C device names | See the naming rule in 3.2. |

Logs: `journalctl -u walle -f`, `journalctl -u wall-e-camera -f`. Every node's
health: `ros2 topic echo /diagnostics`, or the console's health page.

## 10. Day to day

```bash
sudo systemctl restart walle                    # after changing walle.yaml or Python code
cd ~/wall-e/ros2_ws && colcon build --symlink-install --packages-select <pkg>   # new files / C++
cd ~/wall-e/firmware/esp32 && ./esp.sh flash walle     # after changing the firmware
python3 -m pytest src/walle_hardware/test        # tests (source ROS first)
```

Python packages are installed with `--symlink-install`, so edits to existing
`.py` files only need a service restart. New files, new entry points and
C++ changes need a rebuild.
