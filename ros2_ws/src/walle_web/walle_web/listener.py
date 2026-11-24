"""
"Hey WALL-E": voice commands through the robot's own microphone.

The mic is the Codec Zero sound board on the Pi 4's I2S pins; audio.py
streams it here as 16 kHz mono. While Claude mode is on, this thread runs it through Vosk
(offline speech recognition):

    waiting   a recogniser limited to the wake phrase listens for "hey wall-e"
    command   after a beep, a free recogniser takes the sentence that follows
              and, at the pause that ends it, hands the text to Claude mode

Nothing is heard while WALL-E is speaking (it would hear itself) or while
Claude is still working on the last request. It keeps listening with the
robot asleep, and a command wakes it.

Vosk and its English model live in ~/.local/share/vosk (python/ is the
unpacked wheel, models/ the model folders); voice.* in walle.yaml.
Vosk alone is English only. With voice.stt = gemini (the default) and a key
in ~/.walle/gemini_key, the sentence after the beep is written down by Gemini
instead (stt.py): English, Bangla, or both mixed. Vosk's own text is the
fallback when Gemini can't be reached.
"""

from __future__ import annotations

import collections
import json
import logging
import wave
import math
import sys
import threading
import time
from pathlib import Path

import numpy as np

from . import config
from . import stt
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
# The robot's own beep (and its echo) reaches the mic at ~-20 dB, far above
# the speech threshold: counted as speech, the 1.2 s of quiet after it ended
# the command before anyone had said a word. That much is skipped.
BEEP_SKIP_S = 0.5
# Each attempt (the 3 s before the wake phrase, then the command window) is
# kept as a WAV in ~/.walle/voice/, newest KEEP_RECORDINGS, to check what the
# mic really heard against what was understood.
PRE_ROLL_S = 3.0
KEEP_RECORDINGS = 20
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
        self._recent: collections.deque = collections.deque()   # pre-roll before the wake phrase
        self._recent_bytes = 0
        self._recording: list[bytes] = []
        self._speech: list[bytes] = []          # the command after the beep, for Gemini
        self.stt_used = ""

    def status(self) -> dict:
        return {"enabled": bool(config.VOICE_WAKE), "state": self.state,
                "error": self.error, "heard": self.heard,
                "stt": "gemini" if stt.available() else "vosk", "stt_used": self.stt_used}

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
            if self.state == "command":
                log.info("command dropped: %s", "WALL-E is speaking" if time.monotonic() < b.speaking_until
                         else "Claude is still busy")
            if self.state != "deaf":
                self.state = "deaf"
            return
        if self.state == "deaf":
            self._reset_wake()
        if self.state == "command":
            self._feed_command(chunk)
            return
        self._recent.append(chunk)
        self._recent_bytes += len(chunk)
        while self._recent_bytes > PRE_ROLL_S * 2 * RATE:
            self._recent_bytes -= len(self._recent.popleft())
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
        self._chunks = self._audio_bytes = 0     # diagnostics for the log line below
        self._recording = list(self._recent)
        self._speech = []
        self._peak_db = -120.0
        self.state = "command"

    def _save_recording(self, text: str) -> None:
        folder = config.CONFIG_DIR / "voice"
        try:
            folder.mkdir(parents=True, exist_ok=True)
            words = "".join(c if c.isalnum() else "-" for c in text)[:40].strip("-") or "nothing"
            path = folder / f"{time.strftime('%Y%m%d-%H%M%S')}-{words}.wav"
            with wave.open(str(path), "wb") as out:
                out.setnchannels(1)
                out.setsampwidth(2)
                out.setframerate(RATE)
                out.writeframes(b"".join(self._recording))
            for old in sorted(folder.glob("*.wav"))[:-KEEP_RECORDINGS]:
                old.unlink()
        except OSError as exc:
            log.warning("could not keep the voice recording: %s", exc)
        self._recording = []

    def _feed_command(self, chunk: bytes) -> None:
        # Vosk may call a short pause the end of a phrase: keep its pieces
        # and stop only when the speaker has really finished.
        # All timing here is in AUDIO seconds received, not the clock: a
        # stream can arrive in bursts (the old Pi Zero link once gave 0.6 s of
        # sound in 1.9 s), and clock time ran the window out on sound that
        # hadn't arrived yet.
        self._chunks += 1
        self._audio_bytes += len(chunk)
        self._recording.append(chunk)
        heard_s = self._audio_bytes / (2 * RATE)
        if heard_s <= BEEP_SKIP_S:
            self._quiet_since = heard_s
            return                                  # the beep: not speech, not fed to Vosk
        self._speech.append(chunk)
        if self._command.AcceptWaveform(chunk):
            self._parts.append(json.loads(self._command.Result()).get("text", ""))
        level = _level_db(chunk)
        self._peak_db = max(self._peak_db, level)
        if level > self._floor_db + SPEECH_DB:
            self._spoke = True
        if level > self._floor_db + QUIET_DB:
            self._quiet_since = heard_s
        now = time.monotonic()
        finished = (heard_s >= config.VOICE_COMMAND_S
                    or now >= self._command_until + 3.0     # stream stalled altogether
                    or (self._spoke and heard_s - self._quiet_since >= END_SILENCE_S)
                    or (not self._spoke and heard_s >= NO_SPEECH_S + BEEP_SKIP_S))
        if not finished:
            return
        self._parts.append(json.loads(self._command.FinalResult()).get("text", ""))
        text = " ".join(part for part in self._parts if part).strip()
        self.stt_used = "vosk"
        if self._spoke and stt.available():         # silence is not worth a request
            try:
                text = stt.transcribe(b"".join(self._speech), RATE)
                self.stt_used = "gemini"
            except stt.SttError as exc:
                log.warning("%s -- using Vosk's %r", exc, text)
        self._speech = []
        # One line per command, so "it heard nothing" can be told apart:
        # no audio arriving, too quiet for the speech threshold, or heard
        # but not understood.
        log.info("command window: %.1f s, %d chunks = %.1f s of audio, background %.0f dB, "
                 "peak %.0f dB (speech needs %.0f), spoke=%s, %s text=%r",
                 now - self._command_started, self._chunks, self._audio_bytes / (2 * RATE),
                 self._floor_db, self._peak_db, self._floor_db + SPEECH_DB, self._spoke,
                 self.stt_used, text)
        self._save_recording(text)
        self._reset_wake()
        if not text:
            self.heard = "(nothing)"
            return
        self.heard = text
        log.info("voice command: %s", text)
        result = self.bridge.claude.ask(text)
        if result.get("status") != "ok":
            self.error = result.get("message", "")
