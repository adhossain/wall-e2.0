#!/usr/bin/env bash
# Remove the service and helper commands. Leaves the project directory,
# the boot config and ~/.rasptank/calibration.json alone.
set -euo pipefail
echo "Stopping and removing rasptank.service"
sudo systemctl disable --now rasptank.service 2>/dev/null || true
sudo rm -f /etc/systemd/system/rasptank.service
sudo systemctl daemon-reload
sudo rm -f /usr/local/bin/rasptank /usr/local/bin/rasptank-selftest
echo "Done. The project directory, .venv and your calibration file are untouched."
echo "To also undo the boot settings, remove the dtparam/dtoverlay lines this"
echo "installer added to /boot/firmware/config.txt."
