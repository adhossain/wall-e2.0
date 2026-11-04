"""
"Hey WALL-E": voice commands through the robot's own microphone.

The mic is the Codec Zero on the Pi Zero; audio.py already streams it here
as 16 kHz mono. While Claude mode is on, this thread runs it through Vosk
(offline speech recognition):

    waiting   a recogniser limited to the wake phrase listens for "hey wall-e"
    command   after a beep, a free recogniser takes the sentence that follows
              and, at the pause that ends it, hands the text to Claude mode

Nothing is heard while WALL-E is speaking (it would hear itself) or while
Claude is still working on the last request. The Pi Zero's sleep only slows
its CPU, so this works with the robot asleep too, and a command wakes it.

Vosk and its English model live in ~/.local/share/vosk (python/ is the
unpacked wheel, models/ the model folders); voice.* in walle.yaml.
English only: Vosk has no Bangla model -- use the console's Mic button.
"""

from __future__ import annotations

import json
import logging
import math
import sys
import threading
import time
from pathlib import Path

import numpy as np

from . import config
from .audio import AudioUnavailable
from .audio import link as audio_link

log = logging.getLogger(__name__)

RATE = 16000
# The Codec Zero hears a steady hiss (~-44 dBFS), so Vosk's own end-of-speech
# never fires and every command waited out the full timeout. The sentence is
# instead over when the level has stayed near the measured background for
# END_SILENCE_S after speech that rose SPEECH_DB above it.
SPEECH_DB = 8.0
QUIET_DB = 4.0
END_SILENCE_S = 1.2
NO_SPEECH_S = 4.0
WAKE_GRAMMAR = ["hey wall e", "hey wally", "wall e", "wally", "[unk]"]
WAKE_WORDS = ("wall e", "wally")


def _load_model():
    home = Path(config.VOSK_DIR).expanduser()
    sys.path.insert(0, str(home / "python"))
    import vosk                                     # noqa: E402 (lives outside site-packages)
    vosk.SetLogLevel(-1)
    return vosk, vosk.Model(str(home / "models" / config.VOSK_MODEL))


def _level_db(chunk: bytes) -> float:
    pcm = np.frombuffer(chunk[:len(chunk) // 2 * 2], dtype="<i2").astype(np.float32)
    rms = float(np.sqrt(np.mean(pcm * pcm))) if len(pcm) else 0.0
    return 20.0 * math.log10(max(rms, 1.0) / 32768.0)


class WakeListener(threading.Thread):
    daemon = True

    def __init__(self, bridge) -> None:
        super().__init__(name="wake-listener")
        self.bridge = bridge
        self.state = "off"
        self.error = ""
        self.heard = ""
        self._vosk = self._model = None
        self._wake = self._command = None
        self._command_until = 0.0
        self._floor_db = -45.0              # background level, learnt while waiting
        self._spoke = False
        self._quiet_since = 0.0
        self._command_started = 0.0

    def status(self) -> dict:
        return {"enabled": bool(config.VOICE_WAKE), "state": self.state,
                "error": self.error, "heard": self.heard}

    def _active(self) -> bool:
        return bool(config.VOICE_WAKE) and self.bridge.claude.enabled

    def run(self) -> None:
        while True:
            if not self._active():
                self.state = "off"
                time.sleep(1.0)
                continue
            if self._model is None:
                try:
                    self._vosk, self._model = _load_model()
                except Exception as exc:            # missing files, bad model: say so, retry later
                    self.state, self.error = "error", f"Vosk not available: {exc}"
                    log.warning(self.error)
                    time.sleep(30.0)
                    continue
            try:
                self._listen()
            except AudioUnavailable as exc:
                self.state, self.error = "error", f"robot mic: {exc}"
                time.sleep(5.0)

    def _listen(self) -> None:
        self._reset_wake()
        self.state, self.error = "waiting", ""
        for chunk in audio_link().mic_chunks():
            if not self._active():
                return                              # leaving the loop closes the stream
            self._feed(chunk)
        raise AudioUnavailable("mic stream ended")

    def _reset_wake(self) -> None:
        self._wake = self._vosk.KaldiRecognizer(self._model, RATE, json.dumps(WAKE_GRAMMAR))
        self.state = "waiting"

    def _feed(self, chunk: bytes) -> None:
        b = self.bridge
        if time.monotonic() < b.speaking_until or b.claude.busy:
            if self.state != "deaf":
                self.state = "deaf"
            return
        if self.state == "deaf":
            self._reset_wake()
        if self.state == "command":
            self._feed_command(chunk)
            return
        level = _level_db(chunk)
        if level < self._floor_db + QUIET_DB:      # quiet: track the background
            self._floor_db += 0.05 * (level - self._floor_db)
        done = self._wake.AcceptWaveform(chunk)
        text = json.loads(self._wake.Result() if done else self._wake.PartialResult())
        text = text.get("text") or text.get("partial") or ""
        if any(word in text for word in WAKE_WORDS):
            self._woken()

    def _woken(self) -> None:
        log.info("wake phrase heard")
        self.bridge.wake("voice")           # full CPU speed while the sentence comes in
        self.bridge.buzzer("beep")
        self._command = self._vosk.KaldiRecognizer(self._model, RATE)
        now = time.monotonic()
        self._command_started = self._quiet_since = now
        self._command_until = now + config.VOICE_COMMAND_S
        self._spoke = False
        self._parts: list[str] = []
        self.state = "command"

    def _feed_command(self, chunk: bytes) -> None:
        # Vosk may call a short pause the end of a phrase: keep its pieces
        # and stop only when the speaker has really finished.
        if self._command.AcceptWaveform(chunk):
            self._parts.append(json.loads(self._command.Result()).get("text", ""))
        now = time.monotonic()
        level = _level_db(chunk)
        if level > self._floor_db + SPEECH_DB:
            self._spoke = True
        if level > self._floor_db + QUIET_DB:
            self._quiet_since = now
        finished = (now >= self._command_until
                    or (self._spoke and now - self._quiet_since >= END_SILENCE_S)
                    or (not self._spoke and now - self._command_started >= NO_SPEECH_S))
        if not finished:
            return
        self._parts.append(json.loads(self._command.FinalResult()).get("text", ""))
        text = " ".join(part for part in self._parts if part).strip()
        self._reset_wake()
        if not text:
            self.heard = "(nothing)"
            return
        self.heard = text
        log.info("voice command: %s", text)
        result = self.bridge.claude.ask(text)
        if result.get("status") != "ok":
            self.error = result.get("message", "")
