# A drive request into the base node, which is the single choke point:
# every path that moves the car ends there, so the cliff and collision
# guards live there and nowhere else.
#
# This is the firmware's native language (throttle percent and a fraction of
# the steering lock), which the web UI, the IR remote and the behaviours all
# speak. Planners that think in m/s and rad/s publish geometry_msgs/Twist on
# /cmd_vel instead; the base node converts that into the same call.
#
# Commands must keep arriving: the base node brakes and centres the wheels
# if none arrive for cmd_timeout (0.5 s by default).

std_msgs/Header header

# Centreline throttle, -100..100 percent, positive forward.
float32 speed

# -1..1 of the usable steering lock, positive LEFT. The lock is measured per
# side and the two sides differ, so senders do not need to know the angles.
float32 steer

# Who sent it (web, ir, avoid, keepDistance, line, ...). Shows up in the
# base node's log when a command is refused.
string source

# > 0: a nudge. The base node stops once the car has moved this far (by the
# encoders), and the collision guard only needs room for that distance plus
# a margin and the brake slide, not its usual stopping distance. A short
# run-up is what gets the car out of a tight spot -- 3 cm forward, then back
# over a mat edge it could not climb from standstill. 0 = an ordinary command.
float32 max_travel_m
