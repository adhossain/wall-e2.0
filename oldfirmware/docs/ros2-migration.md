# ROS2 migration notes

This firmware is being retired in favour of ROS2. Most of the calibration
has to be redone, because almost every sensor has physically moved. The
exception is the drivetrain, and those numbers were hard to get, so they are
recorded here in full.

Everything below was measured on the hardware between 24 and 28 October
2026. Where a datasheet disagreed with a measurement, the measurement won —
on this build the datasheets were wrong more than once.

---

## 1. Carry these over: drivetrain and encoders

**Nothing about the drivetrain moved, so these stay valid.** They are also
the most expensive numbers here to re-derive, because the obvious shortcuts
all give wrong answers.

### Encoder scale

| | Left | Right |
|---|---|---|
| Counts per metre | **2766** | **2756** |

Measured under power over a marked distance, three runs, 1.0% and 1.4%
spread, sides differing 0.4%.

**Do not measure this by pushing the robot by hand.** Hand-pushing
back-drives the gearbox and skips teeth: on the previous chassis three
pushed runs gave ratios of 1.10, 0.86 and 1.14 — useless. Drive it under
power.

For ROS2 controllers that want ticks and a radius rather than counts/m:

| | |
|---|---|
| Counts per wheel revolution | **590** (measured directly, one turn by hand with the wheel lifted) |
| Rolling circumference | **0.214 m** |
| **Rolling radius** | **0.0341 m** |
| Free wheel diameter | 0.070 m (tyre unloaded) |

The rolling radius is 2.7% smaller than the free radius because the tyre
compresses under load. Use the rolling figure — it is what actually
converts turns into ground distance, and no datasheet gives it.

### Encoder wiring

| | Channel A | Channel B | Invert |
|---|---|---|---|
| Left | **BCM 4** | **BCM 7** | no |
| Right | **BCM 19** | **BCM 13** | no |

Both verified by hand: turning a wheel forward counts up, zero skipped
transitions. Full 4-transition quadrature decode.

**BCM 7 is SPI0 CE1.** It needs `dtoverlay=spi0-1cs,no_miso` in
`/boot/firmware/config.txt` or the SPI driver holds the pin and the claim
fails with "GPIO busy". See section 4.

### Chassis geometry

| | |
|---|---|
| Wheelbase (front axle to rear axle) | **0.16 m** |
| Rear track (wheel centre to centre) | **0.12 m** |

Valid as long as the chassis itself is unchanged. These feed the Ackermann
kinematics: turn radius is `wheelbase / tan(steering angle)`, and the rear
wheel speed split is `k = track * tan(angle) / (2 * wheelbase)`.

### Motors

JGA27-310 Hall-encoder gear motors, rated 6 V, running on a 2S pack.

**The datasheet we have does not match these units.** It describes a
JGA27-310R20: 20:1, 13-line encoder, which works out to 1040 counts per
wheel turn. The measurement is 590. The gear ratio and encoder line count
are therefore both unknown, and it does not matter — only their product
matters, and that is what 590 counts/turn measures end to end.

Measured performance, full throttle, charged pack:

| | |
|---|---|
| Top speed | **0.70 m/s** |
| Braking distance from full speed | **0.09 m** |

Braking scales roughly with the square of speed.

---

## 2. Redo all of these: everything positional

Every one of these depends on where a sensor physically sits, and the
mounts have changed. The old values are given only as a sanity check on
the new ones — if a fresh measurement lands wildly away from these, suspect
the measurement.

| What | Old value | Why it must be redone |
|---|---|---|
| Lidar forward offset | 0° | Which scan bearing is robot-forward |
| Lidar height | 0.16 m | Sets what it can and cannot see |
| Lidar position | 0.10 m ahead of rear axle, centred | Frame transform |
| Lidar self mask | per-bearing, see §3 | Depends entirely on the mast layout |
| Cliff sensor geometry | ~10 cm up, ~30–45° forward | Beam path sets the whole threshold |
| Cliff threshold | 0.86 V | Only valid for that beam path |
| Sonar heights | front 0.13 m, rear 0.12 m | Beam cone vs floor |
| IMU level offsets | pitch −1.37°, roll −178.50° | Board orientation |
| Steering centre | 1610 µs | Moved when the steering arms were adjusted |
| Steering locks | 2000 µs / 960 µs | Same |
| Steering lock angles | 23.1° left, 28.7° right | Already stale |

### Three traps worth knowing before you repeat them

**The IMU is mounted upside down.** Roll reads about −178° when level, and
the gyro Z axis is inverted — a left turn integrates negative. On the old
firmware this was corrected once at the source so every consumer saw one
convention. Check the sign before trusting any heading, and check it
*before* tuning any controller: a heading loop fed an inverted rate becomes
positive feedback and steers harder into the error.

**The steering resolution is coarser than the errors you want to correct.**
The PCA9685 is 12-bit at 50 Hz, so one step is 4.88 µs, and this linkage is
only 15–24 µs per degree. The finest steering change available is
0.20–0.32°, which moves the car's curvature by 1.3–2.0 °/m. The open-loop
drift being corrected is about 1.6 °/m. A heading controller therefore
cannot make a correction smaller than the error, and will oscillate. If
ROS2 is to hold a heading, the steering needs finer control — a higher PWM
frequency, or more servo travel per degree of wheel angle.

**The cliff sensor stops being trustworthy on a flat battery.** It runs off
the 5 V rail; as the 2S pack sags the rail droops and the Sharp's reading
collapses toward the cliff threshold, producing false detections. The old
firmware disabled the guard below 7.0 V and flashed a warning rather than
believing bad data.

---

## 3. What is NOT in this repo and will be needed

### `~/.rasptank/calibration.json`

Measured values that override the config at runtime: steering centre and
locks, camera servo home angles, and the lidar self mask. A copy is saved
alongside this note as `calibration-2026-10-28.json` for reference.

The **lidar self mask** deserves explanation. It is a per-bearing radius,
5° per bucket starting at −180°, marking how far the robot's own mast,
camera and wiring reach in each direction. Returns inside that radius are
the robot seeing itself.

A single radius does not work here. The structure reaches 7 cm at some
bearings and 22 cm at others. Set one number small and the robot reads
itself as an obstacle and refuses to move; set it large and whole sectors
go blind — which made obstacle avoidance steer into a wall rather than the
gap beside it. ROS2 will need the same treatment, whatever form it takes
(`laser_filters` has an angular range filter that fits).

**The mask depends on where the camera gimbal is pointing.** Moving the
camera invalidated it once already. Measure it with the gimbal swept
through its full range.

### Boot configuration — `/boot/firmware/config.txt`

```
dtparam=i2c_arm=on
dtparam=spi=on
dtoverlay=spi0-1cs,no_miso     # frees BCM7 (CE1) for the right encoder
```

Without the last line the right encoder cannot claim its pin.

### I2C bus layout

| Address | Device |
|---|---|
| 0x3C | SSD1306 OLED |
| 0x48 | ADS1115 ADC — battery on A0, cliff sensor on A1 |
| 0x5F | PCA9685 — **not the usual 0x40**; servos on channels 0–7, motor driver on 8–15 |
| 0x68 | MPU6050 IMU |

The PCA9685 at 0x5F catches people out. Servos and the motor H-bridge share
it, so they share one PWM frequency — 50 Hz, because that is what the servos
need. That is also what limits the steering resolution described above.

### Battery sensing

Divider is 4k/1k (5:1), **not** the 3k/1k the HAT V3.1 schematic shows. The
reading also needed a 2.6% calibration factor to match a meter.

The pack sags about 0.4 V the moment the switch closes — roughly 230–400
mΩ of internal resistance between cells, holder springs and switch. That
sag, not capacity, is what limits runtime, and it browns out the Pi under
motor load. A low-resistance pack is the single biggest reliability
improvement available to this robot.

---

## 4. The Pi Zero audio link — USB ethernet

Audio does not run on this Pi. It runs on a **Raspberry Pi Zero connected
over USB**, which presents itself as a USB ethernet gadget.

```
   Pi 4  ───USB───  Pi Zero
192.168.7.1       192.168.7.2
                  audio service on :8081
```

| | |
|---|---|
| Interface on the Pi 4 | `usb0`, created by `cdc_ether` when the Zero enumerates |
| Pi 4 address | **192.168.7.1/24**, static |
| Pi Zero address | **192.168.7.2**, audio service on port **8081** |
| Configured by | NetworkManager profile named **`usb-link`** |

The profile:

```
connection.interface-name: usb0
connection.autoconnect:    yes
ipv4.method:               manual
ipv4.addresses:            192.168.7.1/24
ipv4.gateway:              (none — deliberately, so it never becomes the default route)
```

Recreate it with:

```sh
nmcli con add type ethernet ifname usb0 con-name usb-link \
    ipv4.method manual ipv4.addresses 192.168.7.1/24
```

Leaving the gateway empty matters. With one set, the Pi would try to route
internet traffic down a USB cable to a Pi Zero.

The Zero has **its own power supply from the battery via its own HAT** — it
is not powered from the Pi 4's USB port. The USB cable carries data only.

### Known fault

**This link is intermittent and recovers on a power cycle of the Zero.**
Seen several times. The signature when it fails:

- `usb0` is up with the right address, and the gadget is on the USB bus
- The Pi 4 reports no undervoltage, no TX watchdog timeout
- But an IPv6 all-hosts ping on the link returns **only our own address**,
  and ARP for 192.168.7.2 fails

So the Zero boots far enough to bring up its USB gadget, and then its
network stack does not come up. Diagnosed from the Pi 4 side only; nobody
has yet got onto the Zero while it was failing. Next time it happens, check
the Zero's own `ip -br addr`, `vcgencmd get_throttled` and audio service
*before* power-cycling — that is the only way to separate its own brownout
from a software failure.

---

## 5. Mapping the old firmware onto ROS2

Rough correspondences, for orientation:

| This firmware | ROS2 equivalent |
|---|---|
| `hal/encoders.py` + `hal/odometry.py` | `ros2_control` hardware interface; encoders for distance, **gyro for heading** |
| `hal/motors.py` `steer(speed, angle)` | `ackermann_steering_controller` |
| `hal/steering.py` | servo limits and the per-side pulse interpolation |
| `hal/lidar.py` | `rplidar_ros` (unit is an RPLIDAR C1) |
| Cliff + collision guards in `motors.steer()` | a safety node, or `nav2` collision monitor |
| `mapping/recorder.py` | `rosbag2` |

Two design decisions worth carrying over rather than rediscovering:

**Heading comes from the gyro, not from the wheels.** Wheel-derived heading
was wrong on the previous chassis and is only slightly better here; the gyro
measures the rotation directly.

**Every path that moves the robot went through one function**, so the cliff
and collision guards sat in exactly one place and no caller could forget
them. Earlier versions guarded further up and leaked — the command
dispatcher, the behaviours and the camera modes each had to remember, and
one of them always did not. Whatever the ROS2 shape is, keep a single choke
point.

---

## 6. Still open at the time of migration

- **Mechanical straight-line alignment.** The car tracks about 4.5 cm off
  over 180 cm whether pushed with the power off or driven — so it is the
  rolling geometry, not the motors. Roughly 1.6 °/m. Check front wheel toe
  and whether the rear axle is square.
- **Low obstacles are invisible to everything.** Sonars sit at 12–13 cm,
  lidar at 16 cm. Nothing sees a doorsill, a cable or a book. The old
  firmware caught these with an encoder-based stall detector — if the
  wheels are driving and the robot is not moving, something is in the way.
  Cheap, sensor-independent, and worth reimplementing.
- **Rear sonar is intermittent** and recovers on a power cycle.
- **The battery pack** — see §3.
