# Sharp GP2Y0A21 cliff sensor on ADS1115 A1, published once per conversion
# (~80 Hz). Higher voltage means closer, so floor reads high and a drop
# reads low.
#
# The latch -- "a drop was seen and the car has not backed away yet" --
# lives in the base node, because releasing it needs the encoders.

std_msgs/Header header

# Latest plausible reading in volts. NaN until the first one.
float32 voltage
float32 threshold

# This single reading is below the threshold. The base node latches on the
# FIRST such reading: at an edge the readings straddle the threshold.
bool below

# confirm_samples consecutive readings below the threshold.
bool detected

# A steady sensor with a full window of floor readings. False while the
# reading thrashes, or before enough samples have arrived.
bool healthy

# Battery below cliff_min_battery_v: the 5 V rail sags and the Sharp's
# reading cannot be trusted, so the guard is OFF. The owner's choice.
bool bypassed

string fault
uint32 spikes             # readings discarded as implausibly high
float32 battery_voltage   # what the bypass decision used, NaN if unknown
float32 min_battery_v
float32 restore_battery_v
