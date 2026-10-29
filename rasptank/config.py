"""
Single source of truth for every pin, address and tuning constant.

Everything the original firmware scattered across ten files lives here.
If your robot drives backwards, turns the wrong way, or an arm joint runs
the wrong direction, change it here and nowhere else.

Pinout is taken from the Adeept Robot HAT V3 documentation and the V3
example code, NOT from the older HAT V2 that the original firmware
targeted. The most important difference: the PCA9685 sits at 0x5F on V3
(it was 0x40 on V2).
"""

from __future__ import annotations

import json
import os
from pathlib import Path
# --------------------------------------------------------------------------
# Heading hold (hal/drive.py)
# --------------------------------------------------------------------------
# OFF, and not because it is untuned -- it cannot work on this chassis.
#
# Measured 2026-10-27: the car tracks 4.5 cm off over 180 cm whether pushed
# with the power off or driven, so the drift is mechanical, about 1.59 deg/m.
# Cancelling that needs 0.255 deg of steering trim. But the PCA9685 is 12-bit
# at 50 Hz, so one step is 4.88 us, and this linkage is only 15-24 us/deg --
# the finest step the hardware can make is 0.20-0.32 deg, which moves the
# car's curvature by 1.27-2.01 deg/m. The smallest correction available is
# bigger than the error being corrected, so the loop can only bang past the
# target in both directions. Closed-loop runs drifted 3, 8 then 18 cm while
# open-loop runs stayed within 1-3 cm.
#
# To make it work you would need finer steering: a higher PWM frequency
# (the servos and motors share this PCA9685, and PWM_FREQUENCY is 50 Hz
# because that is what the servos want), or a linkage with more servo travel
# per degree of wheel angle. Fixing the mechanical alignment is the cheaper
# answer -- it removes the error instead of chasing it.
DRIVE_CLOSED_LOOP = False
DRIVE_SAMPLE_HZ = 100.0       # gyro reads per second; one per control step is mostly vibration
# Measured 2026-10-27, wheels driven at 50% on blocks: the raw rate wanders
# by sd 0.119 deg/s, peak 0.40. The tank saw +/-5 deg/s against a 3 deg/s
# drift signal -- SNR near 1 -- and needed alpha 0.15 to see anything at all.
# Rubber wheels are ~40x quieter than track links, so that filter now buys
# nothing and costs 67 ms of lag, which a heading loop pays for in weaving.
# 0.5 leaves 0.094 deg/s of residual noise at 20 ms of lag, still far below
# any drift worth correcting.
DRIVE_YAW_SMOOTHING = 0.5
# Kept at 0.3: with the filter above the residual noise is sd 0.094, so this
# sits at ~3 sigma. Tightening it would make the loop chase its own noise.
DRIVE_YAW_DEADBAND = 0.3      # deg/s; filtered driving noise is sd 0.094
DRIVE_UPDATE_HZ = 20.0
DRIVE_MIN_SPEED = 15          # below this the yaw signal is lost in vibration
# Degrees of steering per deg/s of yaw, and the steady-state steering trim
# the loop starts from. All UNMEASURED.
DRIVE_STEER_KP = 0.5
DRIVE_STEER_KI = 1.0
DRIVE_STEER_MAX_DEG = 8.0
# Measured 2026-10-27, open loop, three 1.45 m runs at speed 60: steady
# drift +0.33, -0.34, +0.56 deg/m. They disagree on direction, so the mean
# (+0.18, spread 0.90) is not distinguishable from zero -- there is no
# standing steering bias to cancel and the tool's -0.03 suggestion is noise.
# Left at 0. The run-to-run wander it does show, roughly 1-3 cm of lateral
# offset per 1.5 m, is random rather than systematic, which is precisely
# what the heading loop exists to catch.
DRIVE_STEER_TRIM_DEG = 0.0
# --------------------------------------------------------------------------
# I2C bus and addresses
# --------------------------------------------------------------------------
I2C_BUS = 1                 # GPIO2 = SDA, GPIO3 = SCL
PCA9685_ADDRESS = 0x5F      # HAT V3. (HAT V2 used 0x40.)
ADS7830_ADDRESS = 0x48      # 8-channel 8-bit ADC
OLED_ADDRESS = 0x3C         # SSD1306 on the IIC header
MPU6050_ADDRESS = 0x68      # optional module on the MPU6050 header

# --------------------------------------------------------------------------
# PCA9685
# --------------------------------------------------------------------------
# Servos and motors share one PCA9685, so they must share one PWM frequency.
# 50 Hz is what servos need. Motors are therefore also driven at 50 Hz --
# that is a property of the board, not a bug. Raising this will make the
# motors quieter and smoother but will destroy servo positioning.
PWM_FREQUENCY = 50

SERVO_MIN_PULSE_US = 500
SERVO_MAX_PULSE_US = 2400
SERVO_RANGE_DEG = 180

# --------------------------------------------------------------------------
# HTTPS
# --------------------------------------------------------------------------
# Required for the browser mic: getUserMedia only exists in a secure context.
# Cert covers every address the Pi answers on; re-run make_cert.sh if the IP
# changes.
HTTPS_ENABLED = True
TLS_CERT = "certs/cert.pem"
TLS_KEY = "certs/key.pem"

# --------------------------------------------------------------------------
# Audio (Pi Zero over the USB gadget link)
# --------------------------------------------------------------------------
AUDIO_ENABLED = True
AUDIO_ZERO_URL = "http://192.168.7.2:8081"
AUDIO_RATE = 48000          # DA7212 does 48k stereo only
AUDIO_CHANNELS = 2
AUDIO_BROWSER_RATE = 16000  # downsampled on the Pi 4 for the browser
AUDIO_CHUNK = 4096

# --------------------------------------------------------------------------
# Wheel encoders
# --------------------------------------------------------------------------
# Counts are rising edges on channel A only. Calibrated 2026-09-18 over a
# 1.00 m hand-pushed run: 5234 edges/m left, 5350 right across all four
# channels, so a quarter of that per channel-A cycle. Directions differed
# ~10% between forward and reverse runs, so treat these as provisional.
ENCODER_ENABLED = True
# 2026-10-24: Hiwonder motors rewired. Left encoder moved to BCM4/7 and
# checked by hand: forward turn counts up uninverted, 0 skipped edges.
# Counts/m below are from the old tracks -- re-measure (T-093c).
ENCODER_LEFT_A = 4
ENCODER_LEFT_B = 7           # CE1, needs the spi0-1cs,no_miso overlay
ENCODER_RIGHT_A = 19
ENCODER_RIGHT_B = 13
# Measured 2026-10-27 on the car, under power over a marked distance, three
# runs: spread 1.0% left / 1.4% right, sides differing 0.4%. Hand-pushing is
# useless here -- it back-drives the gearbox and skips teeth (the tank gave
# 1.10/0.86/1.14 across three pushed runs). Replaces the tank's 5241/4745;
# the car's larger wheels cover more ground per encoder cycle.
ENCODER_COUNTS_PER_M_LEFT = 2766
ENCODER_COUNTS_PER_M_RIGHT = 2756
ENCODER_LEFT_INVERT = False  # flip if counts go negative driving forward
ENCODER_RIGHT_INVERT = False # unchecked until the right encoder is wired
ENCODER_TRACK_WIDTH_M = 0.12
ENCODER_UPDATE_HZ = 20.0
ENCODER_SPEED_WINDOW_S = 0.25

# --------------------------------------------------------------------------
# Lidar (RPLIDAR C1 on USB)
# --------------------------------------------------------------------------
LIDAR_ENABLED = True
LIDAR_PORT = ""                  # blank: first /dev/serial/by-id or /dev/ttyUSB*
# Task T-004. The lidar-frame angle (clockwise, C1's own zero mark) that points
# at robot forward -- read it off the Forward offset slider on the /lidar page.
# Checked 2026-10-28 with an object placed on the car's centreline: it already
# sat on the FORWARD mark with the slider at 0, so the C1's zero mark lines up
# with robot forward and no correction is needed. Note 0 is also the default,
# so this reads as "unmeasured" unless you know it was checked -- it was.
LIDAR_FORWARD_OFFSET_DEG = 0.0
# Measured 2026-10-28. X is from the rear-axle centre, which is the origin
# the Ackermann geometry works from; the lidar sits dead centre across the
# car, so Y is zero. At 0.16 the scan plane is lower than the tank's 0.28,
# so this car sees obstacles the tank was blind to -- anything shorter than
# the scan plane is still invisible.
LIDAR_X_M = 0.10                 # lidar ahead of the rear-axle centre
LIDAR_Y_M = 0.0                  # lidar left of that point (centred)
LIDAR_HEIGHT_M = 0.16            # scan plane above the floor
# Confirmed 2026-10-28 against a live scan: the robot's own returns run from
# 25 to 125 mm (95 points), then NOTHING until 300 mm where real obstacles
# begin. 150 clears the robot by 25 mm and discards nothing real. The gap is
# wide enough that anything from 130 to 290 would do, so this is not
# sensitive -- re-check only if the mast or wiring changes.
# Raised from 0.15 on 2026-10-28: the collision guard started refusing to
# move with the sonar reporting 60 cm of clear floor, because six lidar
# returns sat at 150-158 mm in a narrow band at bearing -21 to -25 deg --
# the robot's own structure, just outside the old cutoff. The morning's
# histogram stopped at 125 mm, so something moved; the camera gimbal is the
# likely candidate, and it can move again. 0.22 clears the 175-200 mm band
# and still leaves the gap before real returns at 275 mm.
LIDAR_SELF_M = 0.22              # fallback when no mask is measured
# A single radius is the wrong shape for this problem. The robot's own
# structure reaches different distances in different directions -- measured
# 2026-10-28, from 26 mm at some bearings to 142 mm at others -- so one
# number is either too small somewhere (the robot sees itself and refuses
# to move, which happened) or too large everywhere else (a third of the
# forward fan went blind at 22 cm, so avoidance chose a wall over a gap).
#
# LIDAR_SELF_MASK is a per-bearing radius in metres, LIDAR_MASK_STEP_DEG
# wide, starting at -180. Measured by tools/lidar_mask.py with the car in
# clear space and stored in calibration.json, so it is data rather than
# source. None falls back to LIDAR_SELF_M everywhere.
LIDAR_MASK_STEP_DEG = 5
LIDAR_MASK_MARGIN_M = 0.03       # added to every measured bearing
LIDAR_SELF_MASK: list[float] | None = None
LIDAR_MAX_RANGE_M = 12.0         # C1 spec: 12 m on white, ~6 m on black
LIDAR_STALE_S = 0.5
LIDAR_BLIND_WINDOW = 20          # rotations (~2 s) used to judge blind sectors

# --------------------------------------------------------------------------
# Odometry: encoders for distance, gyro for heading
# --------------------------------------------------------------------------
# Tracks skid when turning and this chassis also has a misaligned track that
# the encoders cannot see, so heading comes from the gyro, not the encoders.
ODOM_RATE_HZ = 50.0
# Measured 2026-10-27: turning the car a quarter turn LEFT integrated to
# -84.5 deg, so this IMU reads negative for a leftward yaw. Consistent with
# it reading roll ~ -178 deg, i.e. the board is mounted upside down.
# Applied once in hal/imu.py, at the source, so EVERY consumer is corrected.
# It used to live in odometry.py alone, which would have left the yaw loop
# in drive.py reading the raw inverted rate -- that loop steers to cancel
# the yaw it sees, so an inverted input makes it positive feedback and it
# turns harder into the error instead of out of it.
IMU_GYRO_SIGN = -1.0             # after this, +gyro Z = left turn

# Pitch and roll read on a LEVEL surface, subtracted so level reads zero.
# The board is mounted upside down, so roll sits near -180 rather than 0,
# and the mapping recorder's tilt check is max(|pitch|, |roll|) > 2 deg --
# which 178 deg of standing roll fails on every single scan, making the
# check useless. Measure with the car on a flat floor and paste the values.
# Measured 2026-10-28 on a flat surface, six samples, dead steady.
IMU_PITCH_OFFSET_DEG = -1.37
IMU_ROLL_OFFSET_DEG = -178.50
ODOM_GYRO_DEADBAND = 0.3         # deg/s; measured bias is ~0.02 at rest
ODOM_HISTORY_S = 5.0             # kept so a scan can be placed at its own time

# --------------------------------------------------------------------------
# Mapping run recorder (task T-010)
# --------------------------------------------------------------------------
MAPS_DIR = "~/.rasptank/maps"
MAP_ODOM_HZ = 20.0
MAP_TILT_LIMIT_DEG = 2.0         # scans beyond this are flagged (task T-006)
MAP_MIN_FREE_MB = 200            # refuse to start, or stop, below this

# Servo channels (PCA9685 0-7 are wired to the 16x servo header; header
# CHn is PCA channel n-1). The arm and claw are gone: 0 and 1 are free, 3 is
# the steering servo (STEER_CHANNEL below).
CH_PAN = 2      # camera pan  (web UI: "look left / right")
CH_TILT = 4     # camera tilt (web UI: "camera up / down")

SERVO_NAMES = {
    CH_PAN: "pan",
    CH_TILT: "tilt",
}
SERVO_COUNT = 8             # channels 8-15 belong to the motor driver

# Per-channel direction. Flip a 1 to -1 if a joint moves the wrong way.
SERVO_DIRECTION = {CH_PAN: -1, CH_TILT: -1}

# Safe travel limits in degrees. Tighten these if the camera hits the body.
SERVO_LIMITS = {
    CH_PAN: (0, 180),
    CH_TILT: (40, 160),
}

# Neutral ("home") angles. Overridden at runtime by calibration.json.
SERVO_HOME = {CH_PAN: 90, CH_TILT: 90}

# --------------------------------------------------------------------------
# Motors -- PCA9685 channels 8..15 feed the on-board dual H-bridge
# --------------------------------------------------------------------------
MOTOR_CHANNELS = {          # port: (IN1, IN2)
    1: (15, 14),
    2: (12, 13),
    3: (11, 10),
    4: (8, 9),
}

# Rear wheels. Firmware port numbers, not the board's printed M labels.
MOTOR_LEFT_PORT = 1
MOTOR_RIGHT_PORT = 2

# If one wheel runs backwards, flip its invert flag. If the whole car
# drives backwards, flip both. If left/right are swapped, swap the ports.
MOTOR_LEFT_INVERT = False
MOTOR_RIGHT_INVERT = False

# Percentage added to one side to compensate for mechanical drag, so the
# robot drives straight. Range roughly -20..20.
MOTOR_LEFT_TRIM = 0
MOTOR_RIGHT_TRIM = 0

# Below this the motors buzz but do not turn. Speeds are scaled into
# MOTOR_DEADBAND..100 so slow commands still produce motion.
MOTOR_DEADBAND = 18

DEFAULT_SPEED = 55          # web UI speed slider default, 0-100

# Steering for the IR remote and the autonomous modes, as a fraction of the
# usable lock. The remote has no analogue control, so full lock is hard to
# aim with; the browser steers with its own control, up to full lock.
IR_STEER_FRACTION = 0.6
TURN_FRACTION = 0.6         # behaviours' and camera modes' "left"/"right"

# --------------------------------------------------------------------------
# Chassis: Hiwonder Ackermann car (task T-093)
# --------------------------------------------------------------------------
# Rear wheels driven, front wheels steered by one servo. Cannot turn in
# place: spin requests are refused, the tightest manoeuvre is a full-lock
# arc, and reverse is the only way out of a cliff or a corner.

# Everything below is UNMEASURED until a value says otherwise. Without the
# wheelbase and track both rear wheels run at one speed in a turn.
# Measured 2026-10-27, tape measure.
ACKERMANN_WHEELBASE_M = 0.16       # front axle to rear axle
ACKERMANN_TRACK_M = 0.12           # rear wheel centre to centre
# Confirmed 2026-10-27: 7 cm diameter (the 22 cm first reported was the
# circumference). Nothing in the firmware uses this -- counts/m is measured
# directly, so the drive maths does not depend on it.
ACKERMANN_WHEEL_DIAMETER_M = 0.070
# Motors: JGA27-310R20, from the Hiwonder datasheet. Rated 7.4 V, 0.65 A,
# 1.4 A stalled. Gear ratio 20:1 -- 9000 rpm before reduction, 450 after --
# NOT the 1:48 quoted here before, which belongs to the yellow TT motor and
# to the old tank. Encoder: 13-line AB hall, so 13 x 4 x 20 = 1040 counts
# per wheel turn.
#
# RESOLVED 2026-10-27: that datasheet is NOT these motors. One wheel turned
# by hand gave 590 counts, against the datasheet's 1040 -- a factor of 1.76.
#
# 590 counts/turn with 2756 counts/m gives a 21.4 cm rolling circumference,
# i.e. 6.81 cm rolling diameter against the 7.0 cm measured off the car:
# the tyre rolls 2.7% under its free size, which is what a loaded rubber
# tyre does. So ENCODER_COUNTS_PER_M is confirmed by two independent routes.
#
# The ratio itself stays unknown and does not matter: 590 fits 7 lines x 21:1
# (588) or 3 x 48:1 (576) equally well within the accuracy of turning a
# wheel by hand. Only counts per metre is used, and it is measured.

# Steering servo. The header silkscreen is offset by one: count by firmware
# channel. Kept out of SERVO_HOME so the gimbal's servo thread never writes
# it. 2026-10-24: plugged into header "CH4", which is PCA channel 3.
STEER_CHANNEL = 3
if STEER_CHANNEL is not None:
    for _table in (SERVO_NAMES, SERVO_HOME, SERVO_DIRECTION, SERVO_LIMITS):
        _table.pop(STEER_CHANNEL, None)
STEER_CENTER_US = 1650             # measured 2026-10-24: wheels straight (horn as fitted)
# Lock each way: the angle the wheels reach at the stop, and the pulse that
# gets them there. NOT MEASURED (T-093d). Until then both sides are a
# cautious 250 us either side of the measured centre -- about 22 degrees of
# servo travel, a little more than Hiwonder's own +/-20 degree demo -- so
# the servo cannot be driven into a stop. Left is assumed to be the longer
# pulse (Hiwonder's convention); if the UI steers the wrong way, swap the
# two pulses. The LD-1501MG is rated 6-8.4 V; the HAT's servo headers carry
# 5 V shared with the Pi, so a stall at a stop can reset the Pi.
# Pulses measured 2026-10-27 against the mechanical stops, backed off until
# the servo stopped buzzing. Strongly asymmetric -- 410 us of travel to the
# left of centre against 630 us to the right -- because the horn sits off
# its spline centre (which is also why STEER_CENTER_US is 1590, not 1500).
# pulse_us() interpolates each side separately, so this works, but the left
# side has noticeably less resolution. Re-seating the horn one tooth would
# even it up and is worth doing if the steering ever feels coarse one way.
# Angles measured 2026-10-27 from the turning circle, pushed by hand: the
# OUTER rear wheel traced 87 cm across at full left and 70.5 cm at full
# right, less the 6 cm half-track to reach the rear-axle centre, then
# atan(wheelbase / radius). The car genuinely steers ~5.6 deg harder right
# than left, which matches the servo having 630 us of travel that way
# against 410 us to the left.
STEER_LEFT_LOCK_DEG = 23.1
STEER_LEFT_LOCK_US = 2000
STEER_RIGHT_LOCK_DEG = 28.7
STEER_RIGHT_LOCK_US = 960
STEER_MARGIN_DEG = 2.0             # stay this far inside each stop

# The mast makes this chassis top-heavy and it leans into arcs, so speed is
# capped hardest at full lock and eased linearly toward straight ahead.
# Normal driving is also capped well below full throttle: braking distance
# grows with speed squared and the sonar only updates every ~120 ms.
ACKERMANN_MAX_SPEED = 100           # UNMEASURED placeholder
ACKERMANN_SPEED_AT_LOCK = 35       # UNMEASURED placeholder

# --------------------------------------------------------------------------
# GPIO (BCM numbering)
# --------------------------------------------------------------------------
ULTRASONIC_TRIG = 23
ULTRASONIC_ECHO = 24
ULTRASONIC_MAX_M = 2.0
# Consecutive max-range readings before the sensor is judged faulty. A dead
# HC-SR04 reports maximum range rather than an error, so without this the
# robot reads "wide open" forever and drives into things.
ULTRASONIC_PINNED_LIMIT = 40
# Consecutive good readings before it is trusted again. Deliberately
# asymmetric with the limit above: recovering on a single valid echo let a
# sensor sitting in open space flap between faulty and healthy roughly once
# a second, and would let a genuinely dead one be declared healthy again on
# one stray reflection.
ULTRASONIC_RECOVERY_READS = 5

# Rear HC-SR04 (BCM5/6, 1k/2k divider on echo)
ULTRASONIC_REAR_ENABLED = True
ULTRASONIC_REAR_TRIG = 5
ULTRASONIC_REAR_ECHO = 6

# Front and rear both work at 40 kHz and can hear each other. Measured on
# this tank, a 30 ms gap gives 0.1-0.2 cm of spread on both.
RANGER_INTERLEAVE_SECONDS = 0.03
RANGER_STALE_SECONDS = 1.0


BUZZER_PIN = 18             # passive buzzer, tonal
IR_RECEIVER_PIN = 12        # on-board 38 kHz receiver

# The three "LED / switch" ports on the HAT. EMPTY: nothing is wired to them
# on this car (2026-10-26), so GPIO9, GPIO25 and GPIO11 stay free and the
# self-test stops reporting port 3 as unavailable.
#
# To use them again, restore: {1: 9, 2: 25, 3: 11}. Port 3 (GPIO11) is also
# SPI0 SCLK, so it is refused whenever the WS2812 chain is on -- which is
# what "LED ports off: 3" meant. GPIO9 (SPI0 MISO) is freed by the
# `dtoverlay=spi0-1cs,no_miso` line that install.sh adds to config.txt.
SWITCH_PINS: dict[int, int] = {}
SPI_RESERVED_PINS = (10, 11)    # claimed by spi0 whenever WS2812 is on

# 2x RGB LED module headers (common-anode: 0.0 = full brightness).
RGB_LEFT = {"r": 13, "g": 19, "b": 0}
RGB_RIGHT = {"r": 1, "g": 5, "b": 6}
RGB_ENABLED = False         # GPIO0/1 are the HAT ID EEPROM pins; opt in only

# --------------------------------------------------------------------------
# WS2812 (driven from SPI0 MOSI = GPIO10, no root and no rpi_ws281x needed)
# --------------------------------------------------------------------------
WS2812_ENABLED = True
WS2812_COUNT = 16           # 2 on-board + whatever you chained on
WS2812_BRIGHTNESS = 130     # 0-255
WS2812_ORDER = "GRB"
WS2812_SPI_BUS = 0
WS2812_SPI_DEVICE = 0

# --------------------------------------------------------------------------
# Battery (ADS7830 channel 0 behind a 3k/1k divider)
# --------------------------------------------------------------------------
# Which ADC chip is fitted. "ads7830" is the HAT's on-board part. If it is
# damaged, wire an external ADS1115 breakout to the I2C bus (ADDR->GND for
# 0x48), feed the battery-divider signal into the ADS1115's A0, and set
# this to "ads1115". Both drivers share the 0x48 address and the same
# read_voltage()/read_fraction() interface; only the protocol differs.
ADC_TYPE = "ads1115"        # "ads7830" or "ads1115"

ADC_VREF = 5.05             # ADS7830 only: measured 5V rail, trim to calibrate
ADC_BATTERY_CHANNEL = 0     # A0 on either chip
ADC_LIGHT_LEFT_CHANNEL = 1  # UNUSED: lightSeek removed; A1 is the cliff sensor
ADC_LIGHT_RIGHT_CHANNEL = 2 # UNUSED: A2 reserved for a future rear cliff sensor
BATTERY_DIVIDER_R_TOP = 4000.0     # 5:1 divider (4k:1k) as on RaspTank Pro
BATTERY_DIVIDER_R_BOTTOM = 1000.0
# Measured 2026-10-26: 7.70 V at the battery terminals against 7.50 V
# reported, so the reading ran 2.6% low. The resistor values above are left
# at what is actually fitted and the correction is applied separately, so
# nobody later reads R_TOP as a measurement of the part.
#
# This was calibrated against the BATTERY TERMINALS. If some of that 2.6%
# is really volt-drop in the leads, switch or connector rather than ADC
# error, this now hides it -- the reported voltage will read true at the
# cells while the HAT actually sees less under load. Re-measure at the
# HAT's own power input if the brownouts come back on a healthy pack.
BATTERY_CALIBRATION = 7.70 / 7.50
# The gauge reads LOADED voltage, so this is the loaded full mark, not the
# 8.4 V a 2S pack reaches off-charge. Measured 2026-10-26: this pack sags
# ~0.4 V the moment the switch goes on, and the highest the firmware ever
# sees is ~7.7 V -- against an 8.4 V scale the gauge could never reach 100%
# and read 65% on a nearly full pack. Raise this back toward 8.4 if the
# pack is replaced with one that does not sag (see the battery notes in
# docs/tasks.md).
BATTERY_FULL_V = 7.7        # 2S li-ion, under load
BATTERY_EMPTY_V = 6.0
BATTERY_WARN_V = 6.4
BATTERY_POLL_SECONDS = 2.0
CLIFF_ENABLED = True
CLIFF_ADC_CHANNEL = 1              # ADS1115 A1
# 2026-10-26, remounted on the car: ~10 cm up on the front of the lower deck,
# tilted ~30-45 deg forward, so the beam path is ~13 cm instead of the old
# 33 cm. Floor reads 1.32-1.33 V, a table edge ~0.20 V: 1.12 V of separation
# against 0.19 V on the tank. Threshold sits 60% of the way up from the edge
# reading, biased toward the floor side because a missed cliff is
# unrecoverable and a false one is merely annoying. PROVISIONAL: measured on
# one surface by hand, not a cliff_cal.py run across every floor.
# 2026-10-26, cliff_cal.py across four surfaces: floors 1.314-1.382 V (lowest
# kitchen 1.314, bed carpet 1.325), table edge up to 0.176 V. 1.138 V of
# separation, so the threshold sits 0.68 V above the worst edge and 0.45 V
# below the worst floor.
CLIFF_THRESHOLD_V = 0.86
CLIFF_CONFIRM_SAMPLES = 4          # ~49 ms to trip, and the same to clear
CLIFF_POLL_SECONDS = 0.0           # back to back; one conversion is ~12 ms
CLIFF_STALE_SECONDS = 0.5          # older than this and the reading is not trusted
# How erratic a steady floor reading may be before the sensor is called
# faulty, as a FRACTION of the reading itself rather than a fixed voltage.
# It was 0.030 V absolute, set against the tank's 0.78 V floor. On the car
# the floor reads 1.33 V, where the same proportional noise is a far bigger
# number, and driving vibration alone measured sd 0.027-0.040 V -- so the
# old limit tripped constantly while driving and refused to go forward.
# Measured 2026-10-26: parked 0.002-0.003 V (~0.2%), driving 0.027-0.040 V
# (~2-3%). 10% leaves room for a rough floor at full speed while still
# catching a sensor that is genuinely thrashing.
#
# This no longer has to detect a disconnected sensor: an open A1 floats at
# 0.77-0.82 V, below CLIFF_THRESHOLD_V, so it already reads as a cliff and
# fails safe. The 1 MOhm pulldown from A1 to GND would make that margin
# comfortable rather than the measured 0.04 V.
CLIFF_NOISE_LIMIT_FRACTION = 0.10
# The Sharp emits spurious high spikes when nothing is in range. A spike
# decodes as a very close target, i.e. floor, so without this the sensor
# reports clear ground over a void. Anything above the floor reading plus a
# margin is an artifact and is discarded. 2026-10-26: raised from 1.00,
# which was set for the tank's 33 cm beam path -- on the car's ~13 cm path
# the floor itself reads 1.32 V, so the old ceiling was throwing away every
# real floor reading and the guard saw nothing but discards. Measured again
# with the motors turning: the PWM on the shared 5 V rail lifts the floor
# reading to 1.494 V, so the ceiling clears that by 0.2 V. Measured at 32%
# duty -- if the spike count climbs while driving flat out, raise this.
CLIFF_MAX_PLAUSIBLE_V = 1.70
# Manual driving is covered too, not just the autonomous modes -- someone
# steering the tank off a table is the likelier way it happens.
CLIFF_BLOCKS_MANUAL = True
CLIFF_GUARD_SECONDS = 0.02         # manual reflex rate; the command watchdog's
                                   # 250 ms would be 22 cm of travel at full speed
CLIFF_BACKUP_SECONDS = 0.6         # reverse after a cliff, rather than parking on it
# Once tripped, the cliff stays tripped until the encoders show the robot
# has reversed or turned away. Braking from the reflex leaves the beam on
# the boundary, where readings straddle the threshold and the sensor clears
# itself -- and then repeated forward presses walk the robot over the edge
# a few cm at a time. The "cliffReset" command releases it by hand.
CLIFF_CLEAR_REVERSE_M = 0.05       # back up this far to release
CLIFF_LATCH_FALLBACK_S = 10.0      # without encoders: hold this long, then release

# Below this pack voltage the Sharp's reading cannot be trusted, so the
# guard switches OFF rather than refusing to move on bad data. The sensor
# runs off the 5 V rail; as a 2S pack sags the regulator loses headroom and
# the rail droops and ripples under motor load, and the Sharp's output
# tracks its supply. Measured 2026-10-26: at 7.46 V the floor read a steady
# 1.33 V (sd 0.003); at 6.63 V it swung 0.78-1.34 V (sd 0.128) and latched
# the guard on a cliff that was not there.
#
# OWNER'S CHOICE, and the trade is real: below this voltage the car will
# drive forward with NO fall protection, and the UI flashes to say so.
# Watch it yourself or charge it.
#
# Re-scaled 2026-10-26 when BATTERY_CALIBRATION was added. These compare
# against the REPORTED voltage, which now runs 2.6% higher for the same
# pack, so the old numbers would have delayed the bypass by ~0.18 V of real
# charge. Thrashing was first seen at 6.63 V reported on the old scale =
# 6.81 V true; 7.00 keeps the margin above it that was intended.
CLIFF_MIN_BATTERY_V = 7.00
CLIFF_BATTERY_RESTORE_V = 7.20     # hysteresis, so it cannot flap at the edge

# --------------------------------------------------------------------------
# Collision guard
# --------------------------------------------------------------------------
# Sits in motors.steer(), so it applies in every mode: manual, avoid, follow,
# camera. Forward checks the front sonar, reverse the rear.
# The threshold is the minimum gap plus the distance the robot travels
# between a sonar reading and coming to rest at this speed -- about 18 cm at
# full speed, under 3 at speed 20. A fixed 5 cm would mean hitting the wall.
COLLISION_GUARD = True
COLLISION_MIN_CM = 5.0
# Measured 2026-10-27 over three runs at full throttle on a charged pack:
# top 68.9/70.1/70.8 cm/s, brake slide 8.7/9.1/9.3 cm. Tight spread, 1.9 cm/s
# and 0.6 cm. Replaces guesses of 150 and 25, which were more than double the
# real speed and made the guard hold back ~48 cm at full throttle instead of
# ~22. Note the car is SLOWER than the old tank's 88.5 cm/s, which is why it
# feels sluggish by comparison -- that is the chassis, not the firmware.
COLLISION_TOP_SPEED_CMS = 69.9
COLLISION_BRAKE_CM = 9.0
COLLISION_SENSOR_LATENCY_S = 0.12  # one interleaved front+rear cycle
# A sonar with no trusted reading stops the robot in that direction --
# driving blind into a space it cannot see is the thing this guard exists to
# prevent. The one exception is a sensor pinned at max range for
# ULTRASONIC_PINNED_LIMIT reads: that is indistinguishable from open floor,
# so failing closed on it would strand the robot in the middle of an empty
# room. Set this True to fail closed on that case as well.
COLLISION_BLOCK_ON_FAULT = False

# --- lidar as a second pair of eyes for the collision guard ---------------
# Added 2026-10-28 after the car drove into a wall under "avoid obstacles"
# with the sonar reporting clear the whole way: ultrasound reflects away
# from an angled surface instead of coming back, and the sonar logged no
# missed echoes, so nothing looked wrong. A laser scatters off the same
# wall and sees it. The two sensors fail on different things -- lidar is
# blind to glass and mirrors, sonar is not -- so the guard takes whichever
# reports the SMALLER clearance and either one can stop the car.
#
# It also covers the turn, which the sonar cannot: the front sonar stares
# straight ahead while the car curves out of its beam, so the sector
# widens by however far the heading will swing before the car can stop.
LIDAR_GUARD = True
LIDAR_GUARD_HALF_WIDTH_DEG = 25.0  # half-sector when running straight
# Distance from the LIDAR to the bumper faces. Lidar ranges are measured
# from the lidar, which sits 10 cm ahead of the rear axle, so they are not
# bumper distances. UNMEASURED -- these are deliberately generous, which
# makes the guard stop early rather than late. Measure and correct.
LIDAR_FRONT_M = 0.14
LIDAR_REAR_M = 0.16
# --------------------------------------------------------------------------
# Camera
# --------------------------------------------------------------------------
CAMERA_ENABLED = True

# --- Night vision -------------------------------------------------------
# For NoIR-style cameras with a switchable infrared illuminator.
#
# Only enable this if your IR LEDs are wired to a GPIO through a transistor
# or a driver board. A GPIO pin sources ~16 mA; an IR LED array wants
# 100-300 mA, so wiring the array straight to a pin will not light it
# properly and risks the pin. Modules with a built-in light sensor switch
# themselves and need none of this -- leave NIGHT_VISION_ENABLED False.
NIGHT_VISION_ENABLED = False
IR_LED_PIN = 25             # LED port 2 on the HAT; port 1 (GPIO9) also free
IR_LED_ACTIVE_HIGH = True   # False if your driver board switches on a low

# Automatic switching uses the camera image itself as the light meter, so
# no extra photoresistor is needed. Mean frame luminance runs 0-255.
NIGHT_AUTO = True
NIGHT_ON_LUMA = 45          # darker than this for NIGHT_DWELL_S -> lights on
NIGHT_OFF_LUMA = 110        # brighter than this for NIGHT_DWELL_S -> lights off
NIGHT_DWELL_S = 4.0         # sustained period before switching either way
NIGHT_MIN_HOLD_S = 20.0     # minimum time in a state, stops hunting

# A bare NoIR sensor has no infrared-cut filter, so daylight looks pink.
# Fixed gains correct that while the illuminator is off.
#
# Leave this None if your camera has a *motorized IR-cut filter* (e.g. the
# Arducam OV5647 B003503): that model swings a real filter in and out
# mechanically, so the correction already happens optically and applying
# gains on top of it skews the colour the other way. None keeps libcamera's
# auto white balance, which is right for IR-cut cameras.
NIGHT_DAYLIGHT_GAINS = None         # or (red, blue) e.g. (1.6, 1.9)
CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480
CAMERA_HFLIP = False
CAMERA_VFLIP = False
CAMERA_JPEG_QUALITY = 70
CAMERA_FPS_LIMIT = 24

# Line-following-by-camera defaults (all adjustable from the web UI).
CV_LINE_THRESHOLD = 80
CV_LINE_ROW_1 = 440
CV_LINE_ROW_2 = 380
CV_LINE_COLOR = 255         # 255 = follow white line, 0 = follow black
CV_TURN_SPEED = 45
CV_FORWARD_SPEED = 45

# Colour tracking default (a yellow-ish blob), OpenCV HSV ranges.
CV_COLOR_LOWER = (24, 100, 100)
CV_COLOR_UPPER = (44, 255, 255)

# Motion detection.
CV_MOTION_MIN_AREA = 5000

# Object tracking (tap the video to pick a target; the gimbal follows it).
# Uses CamShift on a hue histogram -- core OpenCV, so no contrib package
# needed. Works best on objects with a distinct, saturated colour.
TRACK_SELECT_FRACTION = 0.22    # selection box size as a fraction of the frame
TRACK_MIN_CONFIDENCE = 24       # mean back-projection below this = lost
TRACK_LOST_FRAMES = 12          # consecutive poor frames before giving up
TRACK_DEADZONE_PX = 26          # do not chase jitter near the centre
TRACK_REACQUIRE_MIN = 90        # back-projection peak needed to re-lock

# --------------------------------------------------------------------------
# Autonomous behaviours
# --------------------------------------------------------------------------
# Obstacle avoidance. The speeds are deliberately modest: an HC-SR04 has a
# narrow beam and a finite update rate, so a fast robot can round a corner
# into something before the sensor has a chance to see it. If it still
# clips things, lower AVOID_SPEED before touching anything else.
AVOID_SPEED = 32            # cruising speed when the way is clear
AVOID_SLOW_SPEED = 22       # approach speed inside AVOID_CLEAR_CM
AVOID_TURN_SPEED = 35       # pivot speed when looking for a gap
AVOID_CLEAR_CM = 55         # further than this: cruise
AVOID_SLOW_CM = 35          # closer than this: drop to the slow speed
AVOID_STOP_CM = 22          # closer than this: stop and back off
AVOID_LOOK_TIME_S = 0.35    # kept for the old API; the car does not pivot
# The car cannot turn in place, so "look around" is done with the lidar --
# which sees left, ahead and right at once, without moving at all -- and
# getting out of a dead end is a three-point turn instead of a pivot.
AVOID_SECTOR_DEG = 45       # bearing of the rear look sector
AVOID_SECTOR_WIDTH_DEG = 30 # half-width of a look sector
# Finding a way out is a fan scan, not a left-vs-right vote. Two fixed
# sectors at +/-45 made the robot turn into a wall because its own
# structure leaked into one of them and looked like an obstacle, and
# because a gap at +20 or +70 was invisible to both.
AVOID_FAN_DEG = 75          # scan this far either side of straight ahead
AVOID_FAN_STEP_DEG = 15     # resolution of the scan
AVOID_FAN_WIDTH_DEG = 20    # half-width of each probe
# Having chosen a way out, keep going that way for a while. Re-deciding
# every cycle made it alternate left-right-left on noisy readings and sit
# in one place steering back and forth.
AVOID_COMMIT_S = 3.0
AVOID_REVERSE_S = 1.2       # minimum reverse leg of the three-point turn
AVOID_REVERSE_MAX_S = 4.0   # ... and the most it will reverse in one go
AVOID_FORWARD_S = 1.2       # forward leg
AVOID_STEER_FRACTION = 1.0  # how hard to steer in the turn, 0..1 of lock
# Stuck detection. Nothing on this car sees an obstacle below ~12 cm, and
# the lidar is blind to glass, so the beams can all report clear while the
# bumper is hard against something. The encoders catch every one of those:
# if the wheels are being driven and the car is not moving, it is blocked.
# Grace period first, because the motors take a moment to overcome the
# deadband and the car to start rolling.
AVOID_STALL_GRACE_S = 0.5
AVOID_STALL_WINDOW_S = 0.7  # judged over this much driving
AVOID_STALL_M = 0.015       # moved less than this in the window = stuck
AVOID_REAR_STOP_CM = 15     # rear clearance before reversing; behaviours used
                            # to back up blind, which is what the rear HC-SR04
                            # was fitted for

# Follow-at-a-distance. Speed is proportional to the error, so it eases in
# instead of charging the target and overshooting.
KEEP_DISTANCE_CM = 35
KEEP_DISTANCE_TOLERANCE_CM = 6
KEEP_DISTANCE_MIN_SPEED = 20
KEEP_DISTANCE_MAX_SPEED = 45

# --------------------------------------------------------------------------
# Servers
# --------------------------------------------------------------------------
HTTP_HOST = "0.0.0.0"
HTTP_PORT = 5000
WS_COMPAT_ENABLED = True    # legacy :8888 protocol for the Adeept PyQt client
WS_COMPAT_PORT = 8888
WS_COMPAT_USER = "admin"
WS_COMPAT_PASSWORD = "123456"

# --------------------------------------------------------------------------
# Wi-Fi fallback access point
# --------------------------------------------------------------------------
# When the robot cannot reach a known network it starts its own open AP so
# the web console stays reachable with no HDMI or keyboard.
#
# The AP is open by design -- it exists for the moment you have nothing else
# to hand. It only appears after repeated connection failures and shuts down
# the moment a real network is joined. If your robot lives somewhere you
# would rather it never broadcast an open network, set this False.
AP_FALLBACK_ENABLED = True
WIFI_INTERFACE = "wlan0"

# How the robot decides between joining Wi-Fi and running its own AP:
#
#   "auto"    join a known network when one is in range, otherwise run the
#             AP. Handles indoors and outdoors with no switching -- this is
#             almost certainly what you want.
#   "ap"      always run the AP, never join anything. Use when you want the
#             robot up in seconds outdoors with no scan delay.
#   "client"  never run the AP. Wi-Fi only.
#
# Changed from the web console at any time; the choice is saved to
# ~/.rasptank/wifi_mode and survives reboots.
WIFI_MODE = "auto"

AP_SSID = "rasp-tank"

# WPA2 password for the robot's own access point.
#
# WPA2-PSK requires 8-63 characters. Shorter than that and NetworkManager
# refuses to bring the AP up, which would leave you with no network at all,
# so a too-short value here is rejected at start-up and AP_PASSWORD_FALLBACK
# is used instead. Set AP_PASSWORD = None for a deliberately open AP.
AP_PASSWORD = "hq6k2q99"
AP_PASSWORD_FALLBACK = "rasptank"       # used only if AP_PASSWORD is invalid

AP_ADDRESS = "192.168.50.1"     # console at http://192.168.50.1:5000
AP_STARTUP_GRACE_S = 30         # let normal Wi-Fi connect first after boot
AP_CHECK_INTERVAL_S = 15
AP_FAIL_CHECKS = 3              # consecutive failures before the AP starts

# In "auto", scan for saved networks rather than only counting failures. If
# none of your known networks are visible -- i.e. you are outdoors -- the AP
# starts on the first check instead of after AP_FAIL_CHECKS, so the robot is
# usable in about half a minute rather than a minute and a half.
AP_SCAN_FOR_KNOWN = True

# --------------------------------------------------------------------------
# Safety
# --------------------------------------------------------------------------
# If no command arrives for this long while the robot is driving under
# manual control, stop the motors. Guards against a dropped Wi-Fi link.
COMMAND_WATCHDOG_SECONDS = 1.5

OLED_ENABLED = True

# Which controller your panel uses. Both answer at 0x3C and look alike:
#   "ssd1306"  the usual 0.96 inch module
#   "sh1106"   common on 1.3 inch modules -- needs per-page addressing and a
#              2-column offset. A screen full of random noise on a 1.3 inch
#              panel almost always means this is set to ssd1306 by mistake.
OLED_CONTROLLER = "sh1106"
IMU_ENABLED = True         # replaced after the short; answers at 0x68
IR_ENABLED = True

# --------------------------------------------------------------------------
# Runtime overrides
# --------------------------------------------------------------------------
CONFIG_DIR = Path(os.environ.get("RASPTANK_CONFIG_DIR", Path.home() / ".rasptank"))
CALIBRATION_FILE = CONFIG_DIR / "calibration.json"


def read_calibration() -> dict:
    """The saved calibration file as-is, without applying it. Savers start
    from this: loading would put the saved values back over unsaved ones."""
    try:
        with open(CALIBRATION_FILE, "r", encoding="utf-8") as handle:
            return json.load(handle)
    except (OSError, ValueError):
        return {}


def load_calibration() -> dict:
    """Servo trims and steering calibration saved from the web UI."""
    data = read_calibration()
    servos = data.get("servo_home", {})
    for key, value in servos.items():
        try:
            if int(key) == STEER_CHANNEL:
                continue            # a saved claw trim must not drive the steering
            SERVO_HOME[int(key)] = int(value)
        except (TypeError, ValueError):
            continue
    _apply_steering_calibration(data.get("steering", {}))
    _apply_lidar_mask(data.get("lidar_mask", {}))
    return data


# Steering pulses saved from the UI's calibration sliders override the
# defaults above. Keys match hal/steering.py's calibration().
def _apply_lidar_mask(saved: dict) -> None:
    """Per-bearing self radii measured by tools/lidar_mask.py."""
    global LIDAR_SELF_MASK, LIDAR_MASK_STEP_DEG
    radii = saved.get("radii_m")
    step = saved.get("step_deg")
    if not isinstance(radii, list) or not radii or not step:
        return
    if abs(len(radii) * step - 360) > 1e-6:
        return                       # does not tile the circle; ignore it
    LIDAR_MASK_STEP_DEG = step
    LIDAR_SELF_MASK = [float(r) for r in radii]


_STEERING_KEYS = {"center_us": "STEER_CENTER_US",
                  "left_lock_us": "STEER_LEFT_LOCK_US",
                  "right_lock_us": "STEER_RIGHT_LOCK_US"}

_STEERING_DEFAULTS = {name: globals()[name] for name in _STEERING_KEYS.values()}


def _apply_steering_calibration(saved: dict) -> None:
    """Defaults first, then whatever was saved, so reloading also throws
    away unsaved slider changes."""
    for key, name in _STEERING_KEYS.items():
        value = _STEERING_DEFAULTS[name]
        try:
            candidate = int(saved[key])
            if 900 <= candidate <= 2100:
                value = candidate
        except (KeyError, TypeError, ValueError):
            pass
        globals()[name] = value


def save_calibration(data: dict) -> None:
    CONFIG_DIR.mkdir(parents=True, exist_ok=True)
    tmp = CALIBRATION_FILE.with_suffix(".tmp")
    with open(tmp, "w", encoding="utf-8") as handle:
        json.dump(data, handle, indent=2)
    tmp.replace(CALIBRATION_FILE)
