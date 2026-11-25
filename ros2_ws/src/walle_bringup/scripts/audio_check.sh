#!/usr/bin/env bash
# Boot check for the sound board (Codec Zero, card "Zero", walle-codeczero
# overlay). Run as root by walle-audio-check.service before walle.service.
#
# Seen 2026-11-26: the card came up without its DMA buffer (no
# /proc/asound/<card>/pcm0p/sub0/prealloc) -- a start-up race between the
# simple-card and the I2S DMA -- and every open failed with "Invalid
# argument". Rebinding the card driver rebuilds it properly. A rebuilt card
# starts with default mixer values, so the saved mixer state is restored.
set -u
DRIVER=/sys/bus/platform/drivers/asoc-simple-card
DEVICE=sound-codeczero

card_dir() { grep -l '^Zero$' /proc/asound/card*/id 2>/dev/null | head -1 | xargs -r dirname; }
healthy() { local d; d="$(card_dir)"; [ -n "$d" ] && [ -e "$d/pcm0p/sub0/prealloc" ] && [ -e "$d/pcm0c/sub0/prealloc" ]; }

if [ ! -e "/sys/bus/platform/devices/$DEVICE" ]; then
    echo "no $DEVICE device (overlay not loaded?) -- nothing to check"
    exit 0
fi
for attempt in 1 2 3; do
    if healthy; then
        echo "sound card Zero ok"
        exit 0
    fi
    echo "sound card Zero missing or without its DMA buffer -- rebinding (try $attempt)"
    [ -e "$DRIVER/$DEVICE" ] && echo "$DEVICE" > "$DRIVER/unbind"
    sleep 1
    echo "$DEVICE" > "$DRIVER/bind" 2>/dev/null
    sleep 2
    /usr/sbin/alsactl restore Zero >/dev/null 2>&1
done
healthy && { echo "sound card Zero ok after rebind"; exit 0; }
echo "sound card Zero still broken after 3 rebinds"
exit 1
