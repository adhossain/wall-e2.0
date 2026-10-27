# RaspTank firmware for Raspberry Pi OS Trixie

A ground-up rewrite of [adeept/adeept_rasptank2](https://github.com/adeept/adeept_rasptank2)
for **Raspberry Pi OS 13 (Trixie)**, **Raspberry Pi 4**, and the **Adeept Robot HAT V3**.

Every feature of the original is here. The dependency stack that stopped it
installing is not.

---

## This build is configured for a specific robot

The defaults in `rasptank/config.py` are set for a RaspTank2 on a Pi 4 with
Robot HAT V3, after some field repairs:

- **ADC**: external ADS1115 at 0x48 (`ADC_TYPE = "ads1115"`), with a 5:1
  battery divider. The on-board ADS7830 was lost to a wiring short.
- **OLED and MPU6050**: disabled (`OLED_ENABLED`, `IMU_ENABLED` = False) --
  both modules were damaged by the same short. Set them back to True when
  you fit replacements; the drivers are unchanged.
- **Motors**: left track = port 1, right track = port 2.
- **Ultrasonic**: reads non-blocking, so a missing HC-SR04 no longer stalls
  anything. Reconnect a working sensor to restore range readings.

Everything else works: drive, arm, gimbal, WS2812, buzzer, line sensor,
camera, and the web console. To adapt this for a different robot, the
tuning table near the end of this file lists what to change.

## Why the original stopped working

| What broke | Why | What this does instead |
|---|---|---|
| `pip install` fails | Trixie enforces PEP 668, and several pinned packages have no wheels for Python 3.13 | Everything comes from `apt`, inside a venv created with `--system-site-packages` |
| `rpi_ws281x` | Needs root and `/dev/mem`; unreliable on current kernels | WS2812 driven from SPI MOSI, no root needed |
| `RPi.GPIO` era pin access | gpiozero on Trixie defaults to the `lgpio` backend | Uses gpiozero/lgpio directly, and reports "pin busy" honestly |
| `adafruit-blinka` chain | Pulls in the fragile RPi.GPIO plumbing | Self-contained PCA9685, ADS7830, SSD1306 and MPU6050 drivers over SMBus |
| `mpu6050-raspberrypi` | Unmaintained, no Python 3.13 support | Own MPU6050 driver, ~90 lines |
| `websockets==13` + `asyncio.get_event_loop()` | Both APIs removed | Plain HTTP for the browser; the legacy WebSocket bridge is optional and rewritten |
| Vue `dist/` bundle + PyQt client | Needs npm and Qt to change anything | One self-contained HTML page, no build step |
| **PCA9685 at `0x40`** | **HAT V3 moved it to `0x5F`** | **Correct address, and the self-test tells you if it is wrong** |

It also fixes bugs that were in the original regardless of OS: six PCA9685
objects fighting over one chip, a new `Servo` object allocated on every angle
write, `steadyCamera` calling a method that did not exist, and behaviour
threads that kept driving after you switched modes.

---

## Install

On a fresh Raspberry Pi OS Trixie install, with the camera and HAT connected:

```bash
git clone <this-repo> ~/rasptank
cd ~/rasptank
./install.sh
```

Run it as your normal user — **not** with `sudo`. It asks for sudo where it
needs it and uses your username for the service file, so it works whether your
user is `pi`, `adnan` or anything else.

The installer will:

1. install the apt packages listed below,
2. enable I2C, SPI and the camera in `/boot/firmware/config.txt`,
3. add you to the `i2c`, `spi`, `gpio` and `video` groups,
4. create `.venv` with `--system-site-packages`,
5. disable the old `Adeept_Robot.service` if it is still around,
6. install `rasptank.service`, plus the `rasptank` and `rasptank-selftest` commands.

Reboot when it asks, then:

```bash
rasptank-selftest            # check every subsystem, nothing moves
rasptank-selftest --motion   # also twitch the servos and tracks
sudo systemctl start rasptank
```

Open **`http://<pi-address>:5000`**.

### Packages, if you would rather do it by hand

```bash
sudo apt update
sudo apt install -y --no-install-recommends \
    python3-full python3-venv python3-pip \
    python3-flask python3-numpy python3-pil python3-psutil \
    python3-gpiozero python3-lgpio python3-spidev \
    python3-picamera2 python3-opencv \
    python3-smbus2 python3-websockets \
    i2c-tools

python3 -m venv --system-site-packages .venv
.venv/bin/python -m rasptank
```

`python3-smbus2` and `python3-websockets` are the only two that might be
missing from your mirror; `pip install smbus2 websockets` inside the venv
covers that, and the installer does it automatically.

### Boot configuration

The installer appends these to `/boot/firmware/config.txt`:

```
dtparam=i2c_arm=on
dtparam=spi=on
dtoverlay=spi0-1cs,no_miso
camera_auto_detect=1
```

`no_miso` matters: it frees GPIO9 so LED port 1 on the HAT stays usable while
SPI drives the WS2812 chain.

---

## The one hardware conflict you should know about

The HAT wires the WS2812 data line to **GPIO10**, which is SPI0 MOSI. While the
SPI driver is loaded it also owns GPIO9 (MISO) and GPIO11 (SCLK), and the
kernel will not let anything else claim them.

- **LED port 2 (GPIO25)** — always available.
- **LED port 1 (GPIO9)** — available thanks to `no_miso`.
- **LED port 3 (GPIO11)** — not available; SPI needs the clock line.

The firmware detects this and disables port 3 rather than crashing. If you
would rather have all three LED ports and no WS2812, set
`WS2812_ENABLED = False` in `rasptank/config.py` and remove the SPI lines from
`config.txt`.

---

## Robot HAT V3 pinout as used here

| Function | Connection |
|---|---|
| PCA9685 | I2C `0x5F` |
| ADS7830 ADC | I2C `0x48` (A0 battery, A1/A2 light module) |
| SSD1306 OLED | I2C `0x3C` (optional) |
| MPU6050 | I2C `0x68` (optional) |
| Servos | PCA9685 ch 0 arm, 1 hand, 2 pan, 3 grip, 4 camera tilt |
| Motors | PCA9685 ch 8–15; M1 = right track, M2 = left track |
| Ultrasonic | GPIO23 trigger, GPIO24 echo |
| Line tracker | GPIO22 left, GPIO27 middle, GPIO17 right |
| WS2812 | GPIO10 (SPI0 MOSI) |
| LED ports | GPIO9, GPIO25, GPIO11 |
| Buzzer | GPIO18 |
| IR receiver | GPIO12 |
| RGB modules | GPIO13/19/0 left, GPIO1/5/6 right (off by default) |

Battery: 2S pack behind a 3k/1k divider, so pack volts = pin volts × 4.

---

## Using it

### Web console

`http://<pi>:5000` gives you live video, a drive pad, arm and gimbal controls,
all the autonomous modes, lighting, the buzzer, servo trim, and a telemetry
strip showing battery, range, CPU temperature, tilt and the last IR key.

Keyboard: `W A S D` to drive, `Q E` to spin, arrow keys to aim the camera,
space to stop everything.

### Following an object

Pick **Follow object**, then tap the thing you want in the video. The camera
locks onto its colour and the pan/tilt gimbal keeps it centred.

It uses CamShift on a hue histogram -- core OpenCV, so no contrib package is
needed. Two consequences worth knowing: it follows *colour*, so it works best
on something distinctly coloured against its background (a red ball beats a
grey cat), and if it loses the target it searches the whole frame to
re-acquire rather than sitting on the last known position.

*Follow* moves the gimbal; *Watch only* tracks without moving; *Clear* drops
the target.

### Wi-Fi and the robot's own access point

The robot can either join your Wi-Fi or be its own access point, and it
picks between them on its own. Three modes, selectable from the **Network**
bay in the console:

| Mode | Behaviour |
|---|---|
| **Auto** (default) | Joins a known network when one is in range; runs its own AP when none is. Covers indoors and outdoors with no switching. |
| **Own AP** | Always an access point. Use for outdoors when you want it up in seconds with no scan delay. |
| **Wi-Fi only** | Never runs an AP. |

The choice is saved to `~/.rasptank/wifi_mode` and survives reboots.

**Connecting to the robot's AP:**

1. Join the Wi-Fi network **`rasp-tank`**, password **`hq6k2q99`**
2. Open **http://192.168.50.1:5000**

Both are set in `config.py` (`AP_SSID`, `AP_PASSWORD`). The console shows the
current SSID and password in a banner whenever the AP is running, so you can
read them off a phone.

**Password length matters:** WPA2-PSK requires 8-63 characters. A shorter
value makes NetworkManager refuse to start the AP, which would leave the
robot with no network at all -- so an invalid `AP_PASSWORD` is rejected at
start-up and `AP_PASSWORD_FALLBACK` is used instead, with a warning in the
log. Set `AP_PASSWORD = None` if you deliberately want an open AP.

**How Auto decides.** Rather than only counting failed connections, it scans
for your *saved* networks. If none are visible -- you are outdoors -- there
is nothing to wait for, so the AP starts on the first check (about 30
seconds) instead of after `AP_FAIL_CHECKS`. Indoors, a brief router reboot
still gets the full failure count before the AP appears. Set
`AP_SCAN_FOR_KNOWN = False` for failure-count-only behaviour.

**Switching without any network.** `wifi_ap` and `wifi_auto` are bindable to
the infrared remote, so you can put the robot into AP mode from across the
garden with no console access at all. Commands: `wifi_ap` `wifi_auto`
`wifi_client`.

One radio means one role: the robot cannot serve the AP and be on your
network simultaneously, so joining a network drops the AP and your phone
must reconnect.

Requires NetworkManager (`nmcli`), standard on Raspberry Pi OS Trixie.

### Night vision

For a NoIR camera with an infrared illuminator. Which wiring you have decides
whether you need any of this:

- **Built-in light sensor** (an LDR on the camera board, LEDs switch by
  themselves) -- nothing to configure. Leave `NIGHT_VISION_ENABLED = False`.
  This includes the **Arducam OV5647 motorized IR-CUT** module (B003503, the
  one with two IR spotlight boards on a red/black flying lead): both the
  IR-cut filter and the illuminators switch themselves. Plug it in and it
  works, and leave `NIGHT_DAYLIGHT_GAINS = None` -- that camera corrects the
  daylight colour with a real filter, so software gains would fight it.
- **Always-on LEDs** -- also nothing to configure, though they will run in
  daylight too.
- **Switched LEDs** (a control pin, or LEDs behind a transistor) -- set
  `NIGHT_VISION_ENABLED = True` and `IR_LED_PIN` in `config.py`, then use the
  Night vision panel in the console.

A GPIO pin sources about 16 mA; an IR array wants 100-300 mA. Drive it through
a transistor or a driver board, never straight off the pin.

Automatic switching uses **the camera image itself** as the light meter, so no
extra photoresistor is needed. Because the illuminator brightens the scene it
is measuring, three guards stop it oscillating: separate on/off thresholds
(`NIGHT_ON_LUMA`, `NIGHT_OFF_LUMA`), a dwell period the condition must hold
for (`NIGHT_DWELL_S`), and a minimum time in each state (`NIGHT_MIN_HOLD_S`).
Manual on/off overrides auto until you hand control back.

A NoIR sensor has no infrared-cut filter, so daylight looks pink. Fixed white
balance gains (`NIGHT_DAYLIGHT_GAINS`) correct that while the illuminator is
off, and auto white balance is restored under IR where the scene is
effectively monochrome.

Commands: `night_auto` `night_on` `night_off` `night_manual`.

### Infrared remote

The HAT has an IR receiver the original firmware never touched. It decodes
both common protocols -- **NEC** (most cheap remotes) and **Sony SIRC-12** --
and picks between them automatically from the leader pulse, so any remote in
a drawer is a candidate.

**From the web console** (easiest): open the control panel, find the
**Remote control** bay, and press *Configure buttons*. Each action gets a
*Learn* button -- press it, then press the key on your remote. The robot is
held still while you map keys, so binding "forward" will not send it off the
bench. *Save to robot* writes the map; *Reset all* returns to defaults.

**Or from the command line:**

```bash
python3 tools/ir_learn.py          # drive keys + light modes
python3 tools/ir_learn.py --all    # every available action
python3 tools/ir_learn.py --show   # print the current map
python3 tools/ir_learn.py --clear  # back to built-in defaults
```

It asks you to press a button per action and saves the result to
`~/.rasptank/ir_keymap.json`, which the firmware loads at start-up. Changing
remotes needs no code edit. The web console's "IR key" cell also shows any
unmapped press as `0x0NN (unmapped)` if you prefer to read codes off directly.

Bindable actions: `forward` `backward` `left` `right` `stop` `home`
`arm_up` `arm_down` `grip_open` `grip_close` `speed_up` `speed_down`
`lights_toggle` `lights_breathe` `lights_police` `lights_rainbow`
`lights_flow` `lights_off` `buzzer` `buzzer_tune` `buzzer_alert` `buzzer_mute`

Drive and arm keys are hold-to-move; the rest fire once per press. Remote
turns pivot at `IR_TURN_SCALE` (default 0.45) of the drive speed, since the
remote has no speed slider.

### HTTP API

```bash
curl "http://<pi>:5000/api/command?c=forward"
curl "http://<pi>:5000/api/command?c=DS"
curl -X POST http://<pi>:5000/api/command -H 'Content-Type: application/json' \
     -d '{"title":"tank","data":{"left":60,"right":-60}}'
curl http://<pi>:5000/api/telemetry
curl http://<pi>:5000/api/commands     # everything the dispatcher accepts
```

| Endpoint | Purpose |
|---|---|
| `GET /` | control panel |
| `GET /video_feed` | MJPEG stream |
| `GET /snapshot.jpg` | single frame |
| `GET/POST /api/command` | run a command |
| `GET /api/telemetry` | full state |
| `GET /api/health` | which subsystems answered |

### Legacy clients

The original protocol is preserved exactly — `forward`, `DS`, `armUp`,
`Switch_1_on`, `wsB 60`, `CVFLL1 440`, `findColorSet`, and the rest. A
WebSocket bridge on port 8888 speaks the old handshake, so the Adeept PyQt
desktop client still works. Turn it off with `WS_COMPAT_ENABLED = False`.

---

## Command reference

**Driving** — `forward` `backward` `left` `right` `DS` `TS` `spinleft`
`spinright` `stop` `coast` `wsB <0-100>` `speed_up` `speed_down`

**Arm and gimbal** — `armUp` `armDown` `armStop` `handUp` `handDown` `handStop`
`grab` `loose` `GLstop` `lookleft` `lookright` `LRstop` `up` `down` `UDstop`
`home` `servo <arm|hand|pan|grip|tilt> <angle>`

**Autonomy** — `automatic`/`avoid` `trackLine` `KD`/`keepDistance`
`steadyCamera` `findColor` `motionGet` `CVFL` `trackObject` `stopCV`
`cvDriveOn` `cvDriveOff` `trackClear` `trackFollowOn` `trackFollowOff`

**Vision tuning** — `CVFLSP <20-220>` threshold, `CVFLL1 <row>` `CVFLL2 <row>`
sample rows, `CVFLColorSet <0|255>` black or white line

**Lights and sound** — `police` `policeOff` `lights_breathe` `lights_rainbow`
`lights_flow` `lights_off` `lights_solid <r> <g> <b>` `brightness <0-255>`
`beep` `song` `mute` `Switch_1_on` … `Switch_3_off`

**Calibration and info** — `SiLeft <ch>` `SiRight <ch>` `trim_save`
`trim_reset` `PWMINIT` `PWMD` `get_info` `i2c_scan` `imu_calibrate`

---

## Tuning

Everything lives in `rasptank/config.py`.

| Symptom | Change |
|---|---|
| Robot drives backwards | flip both `MOTOR_LEFT_INVERT` and `MOTOR_RIGHT_INVERT` |
| One track runs backwards | flip that side's invert flag |
| Left and right are swapped | swap `MOTOR_LEFT_PORT` and `MOTOR_RIGHT_PORT` |
| Veers off straight | adjust `MOTOR_LEFT_TRIM` / `MOTOR_RIGHT_TRIM` |
| Tracks buzz but do not move at low speed | raise `MOTOR_DEADBAND` |
| An arm joint moves the wrong way | flip its entry in `SERVO_DIRECTION` |
| Arm hits the chassis | tighten `SERVO_LIMITS` |
| Battery percentage reads wrong | measure the 5V rail and set `ADC_VREF` |
| Camera upside down | `CAMERA_VFLIP` / `CAMERA_HFLIP` |
| Video is choppy | lower `CAMERA_FPS_LIMIT` or `CAMERA_JPEG_QUALITY` |

Servo home positions set through the web UI's trim panel are saved to
`~/.rasptank/calibration.json` and survive reboots and reinstalls.

---

## Troubleshooting

**Self-test reports "GPIO busy" on everything**

The firmware is already running and holding those pins. Two processes cannot
own a GPIO line at once. Stop it, test, start it again:

```bash
sudo systemctl stop rasptank
rasptank-selftest
sudo systemctl start rasptank
```

The self-test now detects this and offers to do it for you.

**Battery reads 0.00 V but the ADC is found**

The ADS7830 is working; there is simply no voltage on Vin. Check the battery is
plugged into **Power In** and the HAT's slide switch is **ON**. That switch only
gates Vin — USB alone will boot the Pi and read 0 V here, and neither the motors
nor the servos will move.

**Nothing responds, no I2C devices found**
```bash
i2cdetect -y 1
```
You should see `5f` and `48`. If the bus is empty, check that the HAT is seated
and that the switch is on. If you see `40` instead of `5f`, you have a HAT V2 —
set `PCA9685_ADDRESS = 0x40` in `config.py`.

**Motors do nothing but servos work** — the HAT's Vin needs a battery. USB
power alone runs the Pi but not the motor rail.

**Robot reboots when it starts moving** — not enough current. A Pi 4 plus
motors wants a pack that can supply 4 A; look for high-drain 18650 cells.

**OLED shows random noise / static**

The panel is working and receiving data, but the controller is wrong. Two
chips are sold under the same label and both answer at 0x3C: SSD1306 (usually
0.96 inch) and SH1106 (usually 1.3 inch). The SH1106 has no addressing-mode
command and needs each page positioned by hand, so an SSD1306-style frame
leaves its RAM uninitialised -- which looks exactly like static. Flip
`OLED_CONTROLLER` in `config.py` between `"ssd1306"` and `"sh1106"` and
restart.

**WS2812 stays dark**
```bash
ls /dev/spidev*
```
No `spidev0.0` means SPI is not enabled; check `config.txt` and reboot.

**"GPIO busy" on port 3** — expected. See the hardware conflict section above.

**Camera not detected**
```bash
rpicam-hello --list-cameras
```
If that finds nothing, it is a cable or connector problem, not software.

**Service will not start**
```bash
journalctl -u rasptank -n 50 --no-pager
sudo systemctl stop rasptank && rasptank -v   # run in the foreground
```

**Port 5000 already in use** — `rasptank --port 8080`, and edit
`ExecStart` in `/etc/systemd/system/rasptank.service` to match.

---

## Layout

```
rasptank/
  config.py            every pin, address and tuning constant
  robot.py             subsystem owner, command dispatcher, telemetry
  behaviours.py        avoid, line follow, hold distance, steady, light seek
  server.py            Flask routes
  ws_compat.py         optional legacy WebSocket bridge
  ui/index.html        the control panel, no build step
  hal/
    i2c.py             one locked bus for everything
    pca9685.py         PWM driver
    motors.py          track drive
    servos.py          one thread for all joints
    leds.py            WS2812 over SPI
    gpio_devices.py    switch ports, buzzer, ultrasonic, line sensor, RGB
    adc.py             ADS7830 and battery monitoring
    oled.py            SSD1306 status screen
    imu.py             MPU6050
    ir.py              NEC remote decoder
  vision/
    camera.py          capture, MJPEG, colour tracking, motion, line following
    filters.py         PID and Kalman
tools/selftest.py      hardware check
install.sh             installer
```

Adeept brand and hardware are theirs. This firmware is an independent rewrite
for their board.
