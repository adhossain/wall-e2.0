# Camera gimbal (pan and tilt servos). Angles are servo degrees, 0..180,
# with 90 roughly centred; the per-channel direction sign is applied by the
# gimbal node for JOG only, as the old firmware did.

uint8 JOG=0        # pan/tilt are directions -1, 0, +1; 0 stops that axis
uint8 MOVE=1       # pan/tilt are absolute angles; NaN leaves that axis alone
uint8 RELATIVE=2   # pan/tilt are deltas in degrees
uint8 HOME=3       # ramp both axes to the home pose
uint8 STOP=4       # stop every jog where it is
uint8 TRIM=5       # nudge the home pose by pan/tilt degrees (not saved)

uint8 mode
float32 pan
float32 tilt

# Degrees per second; 0 picks the default for the mode.
float32 speed
