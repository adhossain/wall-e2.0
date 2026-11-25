#!/usr/bin/env bash
# One-time setup of the robot's sound board: the Raspberry Pi Codec Zero
# (DA7212) wired to the Pi 4's I2S pins (BCLK GPIO18, LRCLK GPIO19, codec
# DOUT -> GPIO20, GPIO21 -> codec DIN, I2C GPIO2/3 at 0x1A).
#
#   1. our overlay walle-codeczero (alsa/walle-codeczero.dts: the Pi is the
#      I2S clock master -- the official rpi-codeczero fails on this robot,
#      see the .dts) in /boot/firmware/config.txt                (reboot after)
#   2. /etc/asound.conf: shared speaker/mic devices walle_out / walle_in
#   3. the user joins the "audio" group                         (reboot after)
#   4. walle-audio-check.service: at boot, rebuilds the card if it came up
#      without its DMA buffer (a start-up race seen 2026-11-26)
#   5. mixer: onboard mic + speaker preset, mic gain, saved with alsactl so
#      alsa-restore.service puts it back at every boot (needs the card, so
#      run again after the reboot if step 1 was new)
#
# Usage: audio_setup.sh          safe to run again
set -euo pipefail
HERE="$(cd "$(dirname "$0")/.." && pwd)"      # walle_bringup
ALSA="$HERE/alsa"
CONFIG=/boot/firmware/config.txt
USER_NAME="${SUDO_USER:-$USER}"

command -v amixer >/dev/null || sudo apt-get install -y alsa-utils

command -v dtc >/dev/null || sudo apt-get install -y device-tree-compiler
TMP="$(mktemp)"
dtc -@ -q -I dts -O dtb -o "$TMP" "$ALSA/walle-codeczero.dts"
if ! cmp -s "$TMP" /boot/firmware/overlays/walle-codeczero.dtbo; then
    sudo install -m 644 "$TMP" /boot/firmware/overlays/walle-codeczero.dtbo
    echo "installed /boot/firmware/overlays/walle-codeczero.dtbo -- reboot needed"
fi
rm -f "$TMP"
if grep -q '^dtoverlay=rpi-codeczero' "$CONFIG"; then      # the official one: replaced
    sudo sed -i 's/^dtoverlay=rpi-codeczero$/dtoverlay=walle-codeczero/' "$CONFIG"
    echo "replaced dtoverlay=rpi-codeczero with walle-codeczero -- reboot needed"
elif ! grep -q '^dtoverlay=walle-codeczero' "$CONFIG"; then
    sudo cp "$CONFIG" "$CONFIG.before-codeczero"
    echo 'dtoverlay=walle-codeczero' | sudo tee -a "$CONFIG" >/dev/null
    echo "added dtoverlay=walle-codeczero to $CONFIG (backup: $CONFIG.before-codeczero) -- reboot needed"
fi

sudo install -m 644 "$ALSA/asound.conf" /etc/asound.conf
echo "installed /etc/asound.conf"

# Boot check: rebuilds the card if it came up without its DMA buffer.
sed "s|@BRINGUP@|$HERE|g" "$HERE/systemd/walle-audio-check.service" \
    | sudo tee /etc/systemd/system/walle-audio-check.service >/dev/null
sudo systemctl daemon-reload
sudo systemctl enable walle-audio-check.service >/dev/null 2>&1
echo "installed walle-audio-check.service (boot check of the sound card)"

if ! id -nG "$USER_NAME" | grep -qw audio; then
    sudo usermod -aG audio "$USER_NAME"
    echo "added $USER_NAME to the audio group -- takes effect after a reboot"
fi

if ! grep -q '\[Zero' /proc/asound/cards; then
    echo "the Codec Zero sound card is not up yet: reboot, then run this again for the mixer"
    exit 0
fi
# --no-ucm: the board has no use-case profile. Exit 99 = "no init profile",
# the preset itself was applied.
sudo alsactl --no-ucm --file "$ALSA/Codec_Zero_OnboardMIC_record_and_SPK_playback.state" \
    restore Zero || [ $? -eq 99 ]
# The PH2.0 speaker connector is driven by the Headphone stage, which the SPK
# preset leaves muted. Mic: the preset's +24 dB left speech ~7 dB above the
# hiss; +36 dB (Mic 2 Volume 7) with the ADC high-pass filter works for Vosk.
sudo amixer -q -c Zero sset Headphone 100% unmute
sudo amixer -q -c Zero cset name='Mic 2 Volume' 7
sudo amixer -q -c Zero cset name='ADC HPF Switch' on
sudo alsactl store Zero
echo "mixer set and saved (restored at boot by alsa-restore.service)"
