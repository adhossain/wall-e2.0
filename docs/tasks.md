# RaspTank2 task tracker

> **Reconstructed 2026-10-24.** The original `docs/tasks.md` was not on the
> Pi. This copy holds only the tasks named in the handover brief and in code
> comments; the numbering between them is unknown. If the original turns up
> (laptop, another clone), merge this file's T-093 section into it and
> delete this note.

Status: `todo` · `doing` · `blocked` · `done`

## Known tasks

| ID | Task | Status | Depends on | Done when |
| --- | --- | --- | --- | --- |
| T-004 | Lidar-to-robot transform | doing | T-093 (lidar position final) | `LIDAR_FORWARD_OFFSET_DEG` measured: a wall dead ahead reads at 0° in `/lidar` |
| T-011 | ROS 2 on the laptop | todo | — | slam_toolbox replays a recorded JSONL log on the laptop |
| T-012 | Mapping run | blocked | T-093, T-004 | Whole house recorded at the final lidar height |
| T-022 | Path planner | todo | T-093 | Plans respect the measured minimum turning radius; three-point turns at doorways |
| T-023 | Path follower | todo | T-022 | Follows arcs, not turn-then-go |
| T-030 | Internet check | todo | — | Cloud commands with no network say "sorry, I can't do this without internet" |
| T-031 | Recorded voice clips | todo | — | Offline phrases play in Bangla and English |
| T-040 | Face enrolment | todo | — | Named people enrolled and recognised from the mast camera |
| T-093 | Ackermann chassis migration | doing | — | All of T-093a–m done, `CHASSIS = "ackermann"` in service |

Also referenced in code, contents unknown: T-003, T-006, T-010, T-013.

## T-093 — Ackermann chassis migration

Hiwonder 2WD Ackermann, M2 left / M1 right as before. Per Hiwonder's
tutorial (`car/2.开发教程（Arduino版本）.pdf`): Hall-encoder gear motors, 1:48,
rated 6 V (not the JGA27-310R20 the brief named); steering servo LD-1501MG,
6–8.4 V, 500–2500 µs = 0–180°, left above centre.

Motor plug order: **Hiwonder's documents disagree, so the meter decides.**
The motor diagram (tutorial p.5) draws M−, M+, VCC, H2, H1, GND; Hiwonder's
own driver board sockets read M+, VCC, A, B, GND, M− (tutorial p.2), which
is also the order of the first pinout picture. The encoder PCB on the motor
is silkscreened (H1, H2, VCC visible in `car/阿克曼车相关理论知识/编码器使用原理.pdf`):
read it there. Ohms check: if the few-ohm pair is the two end pins it is the
board order; if two adjacent pins at one end, the diagram order.

Hiwonder's kinematics note (`阿克曼底盘运动学.pdf`) matches `hal/steering.py`:
R = H / tanθ, inner wheel at R − D/2, V_L,R = V(1 ∓ D·tanθ / 2H).

- **6 V motors on a 2S pack.** 8.4 V full is 40 % over rating. Hiwonder
  drives them from 7.4 V, but cap PWM at ~70 % until checked.
- **LD-1501MG needs 6–8.4 V.** The HAT servo headers are on the 5 V rail
  that also feeds the Pi; a stalled steering servo there can brown out the
  Pi. Probably needs its own supply (e.g. from BAT via a 6 V regulator),
  ground shared with the HAT.
- **HAT V3.1 schematic (`car/Adeept RPi Robot HAT V3.1 .pdf`), read 2026-10-24:**
  M1–M4 are 2-pin motor-power headers only; the HAT has no encoder
  sockets, so encoders go to GPIO. M1 = U1 A half (CH12/13), M2 = U1 B half
  (CH15/14), matching config. M3 = CH8/9 (config port 4), M4 = CH11/10
  (config port 3) — the brief had M3/M4 swapped. Servo headers: pin 1
  signal, 2 = 5 V, 3 = GND; header CHn carries PCA channel n−1. X4 = 3.3 V,
  GPIO13, GPIO19, ID_SD (no GND; pin 4 is the HAT EEPROM line, never
  connect it). X5 = 3.3 V, ID_SC, GPIO5, GPIO6. Battery divider R15 3k /
  R17 1k = 4:1, so config's 5:1 is wrong if the battery is read on the HAT.
- **0x48 missing from the I2C bus is expected:** `adc.py` already treats the
  on-board ADS7830 as dead and uses an external ADS1115, which is unplugged.
- **Steering servo power option:** a 2S pack spans 6.0–8.4 V, exactly the
  LD-1501MG's rated range, so its V+ can come straight from BAT after
  SW1 (signal and GND from a HAT servo header) instead of the 5 V rail.
  Before SW1 would drain the pack when switched off.
- First encoder-motor hookup (2026-10-24) left one motor spinning
  uncontrolled: plug order of the old cable did not match. Both motors and
  encoders to be bench-checked before reconnecting.

### Firmware (done 2026-10-24, not run on hardware)

- `config.CHASSIS` selects `"tank"` (default, behaviour unchanged) or
  `"ackermann"`.
- `hal/steering.py`: servo output, angle↔pulse interpolated per side from
  measured locks, rear-wheel speed split, centre on shutdown,
  `python -m rasptank.hal.steering centre`.
- `motors.steer(speed, angle)` is the choke point on Ackermann; `tank()` is a
  shim into it, so every old caller still passes the guards. Spins are
  refused with a stop. A turn requested before the geometry is configured
  refuses to move rather than going straight.
- Speed capped at `ACKERMANN_MAX_SPEED`, easing to `ACKERMANN_SPEED_AT_LOCK`
  at full lock.
- `drive.py` yaw loop trims the steering angle on Ackermann
  (`DRIVE_STEER_*`); `DRIVE_CORRECTION_BIAS` is not used there.
- Cliff latch releases only on measured reverse on Ackermann.
- Collision guard uses placeholder 150 cm/s / 25 cm brake on Ackermann until
  measured.
- Telemetry `motors.steer_deg`. Reference unit file has `ExecStopPost`
  centring; **the installed unit at /etc/systemd/system does not yet**.
- Offline check: 1800 tank-mode cases identical to the previous `motors.py`;
  Ackermann split, clamps, caps, guards and yaw-loop sign checked with faked
  hardware.

### Measure (owner, in this order)

| ID | Measurement | Fills in | Status |
| --- | --- | --- | --- |
| T-093a | Wheelbase 16 cm, rear track 12 cm, wheel 7.0 cm free / 6.8 cm rolling | `ACKERMANN_*_M` | **done 2026-10-27** |
| T-093b | Encoder pinout + 3.3 V logic check before connecting. Left done 2026-10-24: BCM4/7, counts up forward, 0 skipped. Right: A=BCM19, B=BCM13 | `ENCODER_*` pins | doing |
| T-093b2 | Steering servo power: 6–8.4 V supply decision | — | todo |
| T-093c | 2766 L / 2756 R counts/m under power, 3 runs, 1% spread. Cross-checked: 590 counts per wheel turn by hand | `ENCODER_COUNTS_PER_M_*` | **done 2026-10-27** |
| T-093d | PCA 3; centre 1590 us; locks 2000 us / 23.1 deg left, 960 us / 28.7 deg right (from turning circles 87 / 70.5 cm) | `STEER_*` | **done 2026-10-27** |
| T-093e | 87 cm left, 70.5 cm right, outer rear wheel traced, pushed by hand | fed T-093d | **done 2026-10-27** |
| T-093f | Top speed -- **PRIORITY**: guessed 150 cm/s may be LOW, and low there means the collision guard brakes too late. `~/speed_cal.py` | `COLLISION_TOP_SPEED_CMS` | next |
| T-093g | Brake slide from top speed. `~/speed_cal.py` does both in one pass | `COLLISION_BRAKE_CM` | next |
| T-093h | Raw drift in °/m, open loop | `DRIVE_STEER_TRIM_DEG` | todo |
| T-093i | Yaw-loop gains -- **BLOCKED, not a tuning problem.** The steering cannot resolve the correction: one PCA9685 step is 0.20-0.32 deg here, worth 1.27-2.01 deg/m of curvature, against a 1.59 deg/m error. Closed-loop runs drifted 3/8/18 cm where open loop stayed within 1-3 cm. Needs finer steering (higher PWM frequency, shared with the servos at 50 Hz; or more servo travel per degree of wheel angle) or mechanical alignment instead | `DRIVE_STEER_KP/KI/MAX_DEG` | blocked |
| T-093p | **Mechanical straight-line alignment.** 4.5 cm off over 180 cm pushed with power OFF, 3.5 cm driven -- same direction and size, so it is the rolling geometry, not the motors. ~1.59 deg/m. Check front wheel toe and whether the rear axle is square | none (mechanical) | next |
| T-093j | Safe speed straight and at lock (tip-over) | `ACKERMANN_MAX_SPEED`, `_SPEED_AT_LOCK` | todo |
| T-093k | Cliff geometry and threshold DONE 2026-10-26 (see below). Outstanding: **rear cliff sensor on ADC A2**, and inside-of-turn coverage | `CLIFF_*` | doing |
| T-093l | Sonar heights measured 2026-10-28: front 13 cm, rear 12 cm, both horizontal, no tilt. Beam cone reaches the floor at ~1 m, which is 4-5x further than the guard ever looks (22 cm at full speed), so floor strike is a non-issue. NOT done: bumper setback, crosstalk, blind-spot behaviour -- owner judged these low value while both sensors read correctly | `COLLISION_MIN_CM` | partial |
| T-093n | **Turn-arc coverage**: the front sonar looks straight ahead, so at lock the car curves out of its beam within ~0.5 m and can drive into what it is turning toward. Candidate fix: use the lidar (fitted, 10 Hz) for the arc | — | todo |
| T-093m | Lidar DONE 2026-10-28: forward offset 0 (confirmed against a wall), height 0.16 m, X 0.10 m ahead of the rear axle, Y 0 (centred), self radius 0.15 m confirmed from the return histogram. Firmware blind-sector detector reports none over 11k points | `LIDAR_*` | **done 2026-10-28** |
| T-093o | IMU mounting DONE 2026-10-28. The board is mounted INVERTED (roll sat at -178.5). Two consequences, both fixed: (1) gyro Z was inverted -- a left turn integrated to -84.5 deg -- now corrected once at the source in hal/imu.py via `IMU_GYRO_SIGN = -1.0`, which also fixed the yaw loop, that read the gyro RAW and would have run as positive feedback; (2) `IMU_PITCH_OFFSET_DEG`/`IMU_ROLL_OFFSET_DEG` zero the standing -1.37/-178.50, so the recorder's `max(abs(pitch),abs(roll)) > 2` tilt check works instead of flagging every scan. Verified level reads 0.00/0.00 | `IMU_*` | **done 2026-10-28** |

### Car-only firmware and steering UI (2026-10-24)

- Tank support removed: `motors.steer()` is the only drive entry point,
  `tank()`, spins and `config.CHASSIS` are gone (backups `*.before-car-ui`).
- Steering works with only `STEER_CHANNEL` set; without wheelbase/track the
  rear wheels run at one speed in turns. Commands: `steer <-1..1>`,
  `left`/`right`/`TS` (full lock / straight), `forward`/`backward`/`DS`.
- UI: drag steering bar (springs to centre) beside hold-to-drive buttons;
  keyboard arrows or WASD, two axes that combine; I J K L aim the camera.
  Held controls resend every 500 ms; the 1.5 s watchdog stops and centres.
- Removed: arm/hand/claw controls and channels, IR line sensor (camera
  line follow kept). Pan (ch 2) and tilt (ch 4) kept.
- Heading hold (`DRIVE_CLOSED_LOOP`) is OFF until T-093i tunes it.
- Steering calibration sliders (Drive > Calibrate steering): centre and
  both lock pulses, live; Save writes `steering` into calibration.json,
  which overrides `STEER_*_US` at startup (T-093d can be done there).
- Lock pulses are a cautious centre ±250 us until T-093d measures them.
- Avoid mode and camera line/colour follow still ask for spins, which are
  refused with a stop: they need reverse-and-turn logic.
- Loose tank-era tools in ~ (spin_test, straight_test, track_speed,
  drive_counts, cliff_cal) still call `motors.tank()` and no longer run.

### Hardware state, 2026-10-26 (before a battery swap)

**Known faults**
- **Audio (Pi Zero, 192.168.7.2:8081): INTERMITTENT, recovers on a power
  cycle.** Seen twice on 2026-10-27, fixed both times by power-cycling the
  Zero. The Zero has its OWN supply from the battery via its own HAT, so
  the earlier "Pi 4 USB brownout" explanation was wrong.
  Signature when it fails: `usb0` up with the right IP and the gadget
  enumerated on the bus, Pi 4 `get_throttled=0x0`, no TX watchdog -- but an
  IPv6 all-hosts ping on the link returns only our own address and ARP for
  192.168.7.2 fails. So the Zero boots far enough to raise the USB gadget
  and then its network stack does not come up.
  Next time it happens, before power-cycling, get on the Zero and check
  `ip -br addr`, `vcgencmd get_throttled`, and its audio service -- that is
  the only way to tell its own brownout from a software failure.
- Nothing else outstanding: the hardware check passes 13 of 14.

**Fixed 2026-10-26 (owner)**
- Right rear motor: was a loose solder joint, not a dead winding. It had
  measured ~2.5 Mohm across the terminals and drove intermittently.
  `MOTOR_RIGHT_PORT` stays at 2; changing it to 3 was never the fix.
- Rear sonar (GPIO5 trig / GPIO6 echo): now reading reliably.
- Camera and the OLED at 0x3C both came back with the full rewiring.

**Measured and set this session**
- Encoders: left A/B = BCM4/BCM7, right A/B = BCM19/BCM13, neither inverted.
  Both verified by hand: forward counts up, zero skipped edges. Counts/m are
  still the old tank figures -- T-093c outstanding.
- Steering servo on PCA channel 3 (header "CH4"). Centre 1650 us measured.
  Locks are a provisional +/-250 us, 22 deg; T-093d still open.
- Cliff sensor remounted ~10 cm up on the front of the lower deck, tilted
  ~30-45 deg forward: beam path ~13 cm instead of the tank's 33 cm.
  cliff_cal.py over four surfaces gave 1.138 V of separation against the
  tank's 0.19 V. Threshold 0.86 V, plausible ceiling 1.70 V, confirm 4.
  An unplugged A1 floats at 0.77-0.82 V, BELOW the threshold, so a dead
  sensor now fails safe -- but by only 0.04 V. Fit the 1 Mohm pulldown from
  A1 to GND to make that unambiguous.
- `ACKERMANN_MAX_SPEED` raised to 100 for straight running; 35 at full lock.
- I2C bus now carries 0x3C(?), 0x48 ADC, 0x5F PCA9685, 0x68 IMU. Battery
  reads again (7.46 V seen), so `ADC_TYPE = "ads1115"` is right.

**Still unmeasured** (steering turns work without them, the wheel-speed
split in a turn does not): `ACKERMANN_WHEELBASE_M`, `ACKERMANN_TRACK_M`,
`ACKERMANN_WHEEL_DIAMETER_M`, `ENCODER_COUNTS_PER_M_*`, top speed, brake
slide, steering locks, heading-hold gains.

**Server fix**: werkzeug did every TLS handshake on its single accept loop
with no timeout, so one silent client froze the whole UI until a restart.
`server.py` now handshakes on each request's own worker thread, drops a
connection stalled 30 s, and redirects plain HTTP to https://.

### T-093l sonar checklist (added 2026-10-26)

The sonars were verified to RESPOND and the guard to react correctly to
their numbers. What they actually SEE on this chassis has never been
checked, and there is no mounting geometry in config at all.

1. **Height and tilt, front and rear.** The HC-SR04 beam spreads ~15 deg:
   ~13 cm wide at 50 cm, ~26 cm at 1 m. Too low and it picks up the floor
   and reports a phantom obstacle; too high and it misses a doorsill, a
   book, or the lip of a table. Same failure mode as the cliff mount.
2. **Bumper offset.** `COLLISION_MIN_CM = 5.0` is measured from the SENSOR.
   If the sonar sits behind the bumper, 5 cm at the sensor is less than
   that at the bumper. Measure the setback and add it to the minimum.
3. **Floor-strike distance.** Drive at open floor and find the range at
   which the beam starts reading the floor rather than the space ahead.
   That is the practical ceiling on useful range.
4. **What it misses.** Check against a chair leg, a table leg, a cloth bag
   and a surface angled past ~45 deg -- all classic sonar blind spots.
   Anything it cannot see is a case for the lidar, not the sonar.
5. **Blind zone.** Below ~2-3 cm the HC-SR04 returns nothing. Since
   2026-10-26 "no reading" stops the car, so this fails safe, but confirm.
6. **Crosstalk** between front and rear at `RANGER_INTERLEAVE_SECONDS`
   (0.03). Measured 0.1-0.2 cm of spread on the tank; re-check here.

`~/sonar_check.py` (live front+rear readout, like `cliff_live.py`) would
make this a two-minute job -- not written yet.

### Guard coverage (owner requirement, 2026-10-26)

Every mode -- manual, autonomous, camera follow, heading loop -- must stop
for a cliff ahead or an obstacle front/rear. Verified with faked sensors:

- Both guards live in `motors.steer()`, the single choke point. `drive()`,
  `stop()` and the behaviours all route through it, so no caller can skip
  them.
- Forward stops for a cliff, including mid-turn. Reverse never does: it is
  the only way off an edge.
- Forward checks the front sonar, reverse the rear. The threshold is
  5 cm plus the distance travelled before stopping, so it stops ~48 cm short
  at speed 100 and ~10 cm short at speed 20.
- A sonar that falls SILENT now blocks that direction (it used to drive on
  blind). One merely pinned at max range still does not -- that is what open
  floor looks like, and failing closed would strand the car in a room.

**Remaining hole: there is no rear cliff sensor.** Reversing off a step or
table edge is not prevented, and reverse is also the cliff escape route.
`ADC_LIGHT_RIGHT_CHANNEL` (A2) is reserved for one -- T-093k.

**Stopping distances are placeholders** (150 cm/s, 25 cm brake), deliberately
pessimistic so the guard stops early. T-093f/g replace them with measurements.

### Low-obstacle blind spot (noted 2026-10-28)

Sonars sit at 13 cm (front) and 12 cm (rear), lidar at 16 cm. **Nothing on
the car sees an obstacle shorter than ~12 cm** -- a doorsill, a book, a
cable. The cliff sensor looks for drops, not for things in the way.

Lowering the sonars is NOT the answer. The 15 deg beam cone reaches the
floor at height x 7.6, so 13 cm gives 99 cm of clean range, 8 cm gives 61,
and below ~6 cm the floor enters the beam inside the collision guard's
working distance (22 cm at full speed) and the car would refuse to move.
Dropping 13 to 8 cm buys only ~5 cm of obstacle height for that.

Two better options, both unexplored:
- **Use the cliff sensor.** It points down-and-forward and reads HIGHER
  voltage for closer objects, so a low obstacle rising into its beam looks
  like the high readings currently discarded as spikes above
  `CLIFF_MAX_PLAUSIBLE_V`. With a confirm-count to tell a real object from
  a spurious spike it could flag steps UP as well as drops -- software
  only, on hardware already fitted.
- **A bumper microswitch**, the only thing that catches what no beam sees.

### Open questions

- **Battery divider: SETTLED 2026-10-26.** `config.py`'s 4k/1k (5:1) is
  right; the schematic's R15 3k / R17 1k reading was not what is fitted. A
  4:1 divider would have reported 9.6 V for a 7.7 V pack. Measured at the
  battery terminals 7.70 V against 7.50 V reported -- 2.6% low.
- **That 2.6% was ADC error, now corrected** by `BATTERY_CALIBRATION`
  (7.70/7.50). Confirmed afterwards: meter and UI/OLED both read 7.6 V with
  the switch on, so the reported voltage is now true.
- **Separately, the pack sags 0.4 V under load -- this is the real problem.**
  Measured 2026-10-26 at the battery terminals: **8.0 V switch off, 7.6 V
  switch on.** That is not wiring between pack and HAT; it is internal
  resistance of the cells, the holder's spring contacts and the switch.
  At an estimated 1-1.5 A draw that implies roughly 250-400 mOhm, where a
  healthy 2S pack should be under 50 mOhm.
  Consequence: at 8.0 V open circuit the pack is only ~85% charged and is
  ALREADY sagging to 7.6 V. By the time it rests at 7.0 V it will sit near
  6.6 V under load -- below `CLIFF_MIN_BATTERY_V` and into Pi undervoltage.
  Usable runtime is limited by sag, not capacity.
  **To localise it**, measure under load across each stage in turn: the cell
  bodies themselves, then the holder output, then after the switch. The step
  that loses the most volts is the part to replace. Small slide switches and
  spring holders are both common culprits.
- `config.py` says the cliff sensor is on an "ADS1115"; the V3.1 HAT has an
  ADS7830. Check which `adc.py` actually drives.
- `behaviours.py` avoid mode and the camera follow mode use spins; on
  Ackermann those now stop instead. They need three-point-turn logic.
- Rear sonar on Ackermann: still fails open like the front. Reverse is now
  the only escape, so failing closed would strand the robot at a cliff;
  failing open means reversing blind. Owner's call.
