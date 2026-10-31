2S pack · 5-pin BMS · ACS712

# Full current-sensor wiring

Every wire drawn separately — the two cells into the BMS, the P+ loop cut open around the ACS712, and the sensor's own supply and signal wires down to the ADS1115 and the Pi. Nothing here is a merged bus line standing in for several wires.

Amber is the loop the ACS712 actually measures: BMS P+, cut open and routed through IP+/IP−, out to the junction that feeds the charger and the robot's load. Neutral lines are wires that exist but carry no current the sensor sees — the two cells into BAT+/M/BAT−, and P− running straight to common ground. Dashed lines are power supplies only (VCC, 3.3V), carrying no data. Cyan lines carry the sensor's reading: OUT through the two-resistor divider, into the ADS1115, out over separate SDA and SCL wires to the Pi. Every ground symbol at the bottom is a separate physical wire landing on the same rail.

current path (what the ACS712 measures) sensing / data wires wiring that exists but isn't sensed power supply only, no data

BMS pins (5-pin board)

| Pin | Connects to | Note |
| --- | --- | --- |
| BAT+ | Cell 2 positive (top of the stack) | Raw cell voltage — never touches the sensor |
| M | Junction between cell 1 and cell 2 | Balance/monitoring tap, not a fixed voltage — reads \~2.5–4.2V with charge state |
| BAT− | Cell 1 negative (bottom of the stack) | Raw cell voltage — never touches the sensor |
| P+ | Cut open, routed through the ACS712 | The only wire the sensor sits in series with |
| P− | Straight to common ground | Same loop current as P+, but doesn't need its own sensor |

ACS712 pin reference

| Pin | Connects to | Note |
| --- | --- | --- |
| IP+ | BMS P+ (the cut end toward the BMS) | Current path — not a signal wire |
| IP− | The cut end continuing to the charger/load junction | Current path — not a signal wire |
| VCC | 5V rail | Needs real 5V — sensitivity is calibrated against it |
| GND | Common ground rail | Shared with the ADS1115, the Pi, everything else |
| OUT | R1/R2 divider → ADS1115 input | Never wire straight into the ADS1115 — it swings close to 5V |

**Before trusting it:** with IP+/IP− carrying zero current, read the ADS1115 voltage on this channel and use that as your real zero point — don't assume the datasheet's 2.5V exactly. Then plug in just the charger with the robot off and check which sign comes out, so you know your charge/discharge convention instead of guessing it.