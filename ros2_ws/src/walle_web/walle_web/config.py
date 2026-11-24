"""
Settings for the web side: HTTP server, audio link, Wi-Fi fallback, legacy
WebSocket bridge.

Module-level names, as in the old firmware's config.py, because wifi.py and
audio.py were carried over unchanged and read them this way. The values
below are defaults; the bridge node overwrites them from its ROS parameters
at start-up (see walle_bringup/config/walle.yaml, section `web`).
"""

from __future__ import annotations

import os
from pathlib import Path

CONFIG_DIR = Path(os.environ.get("WALLE_CONFIG_DIR", Path.home() / ".walle"))

# -- HTTP / HTTPS -------------------------------------------------------------
HTTP_HOST = "0.0.0.0"
HTTP_PORT = 5000
# Required for the browser mic: getUserMedia only exists in a secure context.
# walle_bringup/scripts/make_cert.sh writes these.
HTTPS_ENABLED = True
TLS_CERT = str(CONFIG_DIR / "certs" / "cert.pem")
TLS_KEY = str(CONFIG_DIR / "certs" / "key.pem")

# -- Audio (Raspberry Pi Codec Zero, DA7212, on the Pi 4's I2S pins) ------------
AUDIO_ENABLED = True
AUDIO_CARD = "Zero"                 # ALSA card id: mixer (volume) controls
AUDIO_SPEAKER_DEVICE = "walle_out"  # shared playback (dmix), /etc/asound.conf
AUDIO_MIC_DEVICE = "walle_in"       # shared capture (dsnoop)
AUDIO_RATE = 48000          # DA7212 does 48k stereo only
AUDIO_CHANNELS = 2
AUDIO_BROWSER_RATE = 16000  # downsampled on the Pi 4 for the browser
AUDIO_CHUNK = 4096

# -- Legacy :8888 WebSocket protocol for the Adeept PyQt client ----------------
WS_COMPAT_ENABLED = True
WS_COMPAT_PORT = 8888
WS_COMPAT_USER = "admin"
WS_COMPAT_PASSWORD = "123456"

# -- Wi-Fi fallback access point (needs NetworkManager / nmcli) ----------------
AP_FALLBACK_ENABLED = True
WIFI_INTERFACE = "wlan0"
WIFI_MODE = "auto"          # auto | ap | client; saved choice wins
AP_SSID = "WALL-E-2.0"
AP_PASSWORD = "hq6k2q99"
AP_PASSWORD_FALLBACK = "walle-2.0"
AP_ADDRESS = "192.168.50.1"
AP_STARTUP_GRACE_S = 30
AP_CHECK_INTERVAL_S = 15
AP_FAIL_CHECKS = 3
AP_SCAN_FOR_KNOWN = True

# -- Mapping runs (rosbag2) ------------------------------------------------------
MAPS_DIR = str(CONFIG_DIR / "maps")
MAP_MIN_FREE_MB = 200
MAP_TILT_LIMIT_DEG = 2.0

# -- Driving from the console ----------------------------------------------------
DEFAULT_SPEED = 55
COMMAND_WATCHDOG_SECONDS = 1.5
# A quick tap on a camera arrow moves the head this far in one command
# ("nudge left"). A tap sent as start + stop moved a random amount: on
# busy Wi-Fi the two arrive 0-500 ms apart. Holding still jogs smoothly.
GIMBAL_STEP_DEG = 8.0
IR_STEER_FRACTION = 0.6
CLIFF_CLEAR_REVERSE_M = 0.05

# -- Power: sleep when idle ----------------------------------------------------
IDLE_TIMEOUT_S = 300        # 0 = never sleep on its own
SLEEP_GOVERNOR = "powersave"   # 600 MHz on a Pi 4
AWAKE_GOVERNOR = ""         # "" = whatever the system had at start-up
PAUSE_CAMERA = True         # asleep: camera stopped (camera_ros "paused"), video not relayed
SLEEP_CAMERA_FPS = 10       # only if PAUSE_CAMERA is False; 0 = leave it alone
AWAKE_CAMERA_FPS = 30
# Said after the alert tone when the battery turns low (at most once a minute,
# with the tone); "" = tone only.
LOW_BATTERY_SPEECH = "My battery is low. Please charge me."

# -- Speech (audio.py) ---------------------------------------------------------------
TTS_ENGINE = "piper"        # piper = natural offline voices; espeak = robot voice
PIPER_DIR = "~/.local/share/piper"   # piper/piper binary and voices/*.onnx
TTS_VOICE_EN = "en_US-lessac-medium"
TTS_VOICE_BN = "bn_BD-google-medium"
TTS_BN_SPEAKER = 12         # of 16 (0-15); 12 and 15 are clearly female voices
TTS_LENGTH_SCALE = 1.0      # > 1 speaks slower

# -- "Hey WALL-E" (listener.py) -------------------------------------------------------
VOICE_WAKE = True           # listen on the robot's mic while Claude mode is on
VOSK_DIR = "~/.local/share/vosk"     # python/ (unpacked wheel) and models/
VOSK_MODEL = "vosk-model-small-en-us-0.15"
VOICE_COMMAND_S = 8.0       # after the beep, how long to wait for the sentence
VOICE_STT = "gemini"        # who writes down the sentence: gemini (English + Bangla, online,
                            # key in ~/.walle/gemini_key) or vosk (offline, English only)
GEMINI_MODEL = "gemini-3.5-flash-lite"   # fast; the full Flash models were overloaded on the free tier
GEMINI_BACKUP_MODEL = "gemini-3.5-flash"  # also asked if the first hasn't answered in GEMINI_HEDGE_S
GEMINI_HEDGE_S = 3.0
GEMINI_TIMEOUT_S = 8.0

# -- Claude mode (claude_mode.py) ----------------------------------------------------
CLAUDE_COMMAND = ""         # "" = find Claude Code on PATH, ~/.local/bin or the VS Code extension
CLAUDE_MODEL = "sonnet"     # quick enough for a robot; "opus" thinks harder but slower
CLAUDE_TIMEOUT_S = 300      # one request may take this long, then it is stopped
CLAUDE_FORGET_S = 1800      # start a fresh conversation after this much quiet
CLAUDE_MAX_DRIVE_CM = 100   # longest single drive Claude may ask for
CLAUDE_MAX_SPEED = 50       # throttle cap for Claude's drives, percent
CLAUDE_MAX_EXPLORE_S = 60

# -- ROS parameter name -> this module's attribute ----------------------------------
PARAMETERS = {
    "http_host": "HTTP_HOST", "http_port": "HTTP_PORT", "https_enabled": "HTTPS_ENABLED",
    "tls_cert": "TLS_CERT", "tls_key": "TLS_KEY",
    "audio.enabled": "AUDIO_ENABLED", "audio.card": "AUDIO_CARD",
    "audio.speaker_device": "AUDIO_SPEAKER_DEVICE", "audio.mic_device": "AUDIO_MIC_DEVICE",
    "audio.browser_rate": "AUDIO_BROWSER_RATE", "audio.chunk": "AUDIO_CHUNK",
    "ws_compat.enabled": "WS_COMPAT_ENABLED", "ws_compat.port": "WS_COMPAT_PORT",
    "ws_compat.user": "WS_COMPAT_USER", "ws_compat.password": "WS_COMPAT_PASSWORD",
    "wifi.ap_fallback": "AP_FALLBACK_ENABLED", "wifi.interface": "WIFI_INTERFACE",
    "wifi.mode": "WIFI_MODE", "wifi.ap_ssid": "AP_SSID", "wifi.ap_password": "AP_PASSWORD",
    "wifi.ap_address": "AP_ADDRESS", "wifi.startup_grace_s": "AP_STARTUP_GRACE_S",
    "wifi.check_interval_s": "AP_CHECK_INTERVAL_S", "wifi.fail_checks": "AP_FAIL_CHECKS",
    "wifi.scan_for_known": "AP_SCAN_FOR_KNOWN",
    "maps.dir": "MAPS_DIR", "maps.min_free_mb": "MAP_MIN_FREE_MB",
    "maps.tilt_limit_deg": "MAP_TILT_LIMIT_DEG",
    "default_speed": "DEFAULT_SPEED", "command_watchdog_s": "COMMAND_WATCHDOG_SECONDS",
    "ir_steer_fraction": "IR_STEER_FRACTION",
    "power.idle_timeout_s": "IDLE_TIMEOUT_S", "power.sleep_governor": "SLEEP_GOVERNOR",
    "power.awake_governor": "AWAKE_GOVERNOR",
    "power.pause_camera": "PAUSE_CAMERA", "power.sleep_camera_fps": "SLEEP_CAMERA_FPS", "power.awake_camera_fps": "AWAKE_CAMERA_FPS",
    "power.low_battery_speech": "LOW_BATTERY_SPEECH",
    "tts.engine": "TTS_ENGINE", "tts.piper_dir": "PIPER_DIR",
    "tts.voice_en": "TTS_VOICE_EN", "tts.voice_bn": "TTS_VOICE_BN",
    "tts.bn_speaker": "TTS_BN_SPEAKER", "tts.length_scale": "TTS_LENGTH_SCALE",
    "voice.wake": "VOICE_WAKE", "voice.vosk_dir": "VOSK_DIR", "voice.vosk_model": "VOSK_MODEL",
    "voice.command_s": "VOICE_COMMAND_S", "voice.stt": "VOICE_STT",
    "voice.gemini_model": "GEMINI_MODEL", "voice.gemini_timeout_s": "GEMINI_TIMEOUT_S",
    "voice.gemini_backup_model": "GEMINI_BACKUP_MODEL", "voice.gemini_hedge_s": "GEMINI_HEDGE_S",
    "claude.command": "CLAUDE_COMMAND", "claude.model": "CLAUDE_MODEL",
    "claude.timeout_s": "CLAUDE_TIMEOUT_S", "claude.forget_s": "CLAUDE_FORGET_S",
    "claude.max_drive_cm": "CLAUDE_MAX_DRIVE_CM", "claude.max_speed": "CLAUDE_MAX_SPEED",
    "claude.max_explore_s": "CLAUDE_MAX_EXPLORE_S",
}
