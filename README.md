# WALL-E 2.0

A ROS 2 robot on a Raspberry Pi 4 with an ESP32 sensor board: lidar, camera,
three laser ToF sensors, HuskyLens, wheel encoders, cliff sensor, a Pi Zero
for audio, and a web console with Claude mode.

| Folder | What |
|---|---|
| [ros2_ws/](ros2_ws/) | the ROS 2 workspace: every node, the web console, settings, services ([README](ros2_ws/README.md)) |
| [firmware/esp32/](firmware/esp32/) | the ESP32 sensor board firmware (`walle/`) and the build/flash script `esp.sh` |
| [ros2_ws/zero/](ros2_ws/zero/) | the Pi Zero audio service |
| [oldfirmware/](oldfirmware/) | the original, pre-ROS firmware, for reference |

**Building or reinstalling it: [ros2_ws/docs/INSTALL.md](ros2_ws/docs/INSTALL.md).**
ESP32 wiring in detail: [ros2_ws/docs/esp32-pinout.md](ros2_ws/docs/esp32-pinout.md).
