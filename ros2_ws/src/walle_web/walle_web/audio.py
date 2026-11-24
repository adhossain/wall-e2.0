"""
The robot's speaker and mic: the Raspberry Pi Codec Zero (DA7212) on the
Pi 4's I2S pins (dtoverlay=walle-codeczero; set up by
walle_bringup/scripts/audio_setup.sh).

The codec only does 48 kHz stereo. Browsers, Vosk and Gemini want 16 kHz
mono, so this converts in both directions:

    mic:      codec 48k stereo  ->  16k mono  ->  browser / voice listener
    speaker:  browser 16k mono  ->  48k stereo ->  codec

Conversion uses numpy rather than audioop, which was removed in Python 3.13.

The devices are ALSA's shared walle_out (dmix) and walle_in (dsnoop) from
/etc/asound.conf, so the buzzer node's beeps mix with speech and the voice
listener and a browser can both hear the mic. Each mic stream is its own
arecord; the speaker is one long-lived aplay fed through a pipe (a process
per chunk was the multi-second lag on the old Pi Zero setup), closed after
a few seconds of silence. If the card is missing, calls raise
AudioUnavailable and the routes turn that into a 503.

(Until 2026-11-24 this board sat on a Pi Zero that served it to the Pi 4
over a USB network link; the Zero is gone.)
"""

from __future__ import annotations

import io
import json
import logging
import queue
import re
import select
import subprocess
import tempfile
import threading
import time
import wave
from pathlib import Path
from typing import Iterator

import numpy as np

from . import config

log = logging.getLogger(__name__)

DECIMATION = 3          # 48000 / 16000
SPEAKER_QUEUE_SIZE = 20
SPEAKER_IDLE_S = 3.0    # close aplay after this much silence
RAW = ["-t", "raw", "-f", "S16_LE", "-r", "48000", "-c", "2"]
VOLUME_CONTROL = "Headphone"   # drives the board's PH2.0 speaker connector
VOLUME_FILE = config.CONFIG_DIR / "audio_volume"
DEFAULT_VOLUME = 100


class AudioUnavailable(RuntimeError):
    """The sound card is missing, or ALSA refused."""


def card_present() -> bool:
    try:
        cards = Path("/proc/asound/cards").read_text()
    except OSError:
        return False
    return re.search(rf"\[{re.escape(config.AUDIO_CARD)}\s*\]", cards) is not None


def _amixer(*args: str) -> str:
    done = subprocess.run(["amixer", "-c", config.AUDIO_CARD, *args],
                          capture_output=True, text=True, timeout=5)
    if done.returncode != 0:
        raise AudioUnavailable(f"amixer: {done.stderr.strip()[:200]}")
    return done.stdout


# ---------------------------------------------------------------------------
# Conversion
# ---------------------------------------------------------------------------
def to_browser(raw: bytes) -> bytes:
    """48 kHz stereo S16LE -> 16 kHz mono S16LE.

    Averaging each group of three samples rather than picking one of them
    is a crude low-pass, which matters: plain decimation folds everything
    above 8 kHz back down into the voice band as aliasing, and speech has
    plenty up there.
    """
    frames = len(raw) // 4          # 2 channels x 2 bytes
    if frames < DECIMATION:
        return b""
    samples = np.frombuffer(raw[:frames * 4], dtype="<i2").reshape(-1, 2)
    mono = samples.mean(axis=1)
    usable = (len(mono) // DECIMATION) * DECIMATION
    if usable == 0:
        return b""
    decimated = mono[:usable].reshape(-1, DECIMATION).mean(axis=1)
    return decimated.astype("<i2").tobytes()


def to_speaker(raw: bytes) -> bytes:
    """16 kHz mono S16LE -> 48 kHz stereo S16LE.

    Zero-order hold, i.e. each sample repeated three times. It puts imaging
    products above 8 kHz which a small speaker mostly cannot reproduce
    anyway, and it costs almost nothing.
    """
    if len(raw) < 2:
        return b""
    mono = np.frombuffer(raw[:len(raw) // 2 * 2], dtype="<i2")
    upsampled = np.repeat(mono, DECIMATION)
    stereo = np.column_stack((upsampled, upsampled))
    return stereo.astype("<i2").tobytes()


# ---------------------------------------------------------------------------
# Speech
# ---------------------------------------------------------------------------
class PiperVoice:
    """One long-lived Piper process per voice.

    Loading a voice costs 3-4 s on the Pi 4, more than speaking the
    sentence, so the process stays up: in --output_dir mode Piper reads one
    line of text at a time, writes a WAV for it and prints the file's path.
    """

    TIMEOUT_S = 30.0

    def __init__(self, command: list[str]) -> None:
        self.command = command
        self.outdir = tempfile.mkdtemp(prefix="walle-tts-")
        self._lock = threading.Lock()
        self._proc: subprocess.Popen | None = None

    def _ensure(self) -> subprocess.Popen:
        if self._proc is None or self._proc.poll() is not None:
            self._proc = subprocess.Popen(
                [*self.command, "--output_dir", self.outdir],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                text=True, bufsize=1)
        return self._proc

    def say(self, text: str) -> bytes:
        line = " ".join(text.split())
        with self._lock:
            proc = self._ensure()
            proc.stdin.write(line + "\n")
            proc.stdin.flush()
            ready, _, _ = select.select([proc.stdout], [], [], self.TIMEOUT_S)
            path = proc.stdout.readline().strip() if ready else ""
            if not path:
                self.close()
                raise subprocess.TimeoutExpired(self.command, self.TIMEOUT_S)
        try:
            return Path(path).read_bytes()
        finally:
            Path(path).unlink(missing_ok=True)

    def close(self) -> None:
        if self._proc is not None and self._proc.poll() is None:
            self._proc.kill()
        self._proc = None


# ---------------------------------------------------------------------------
# Link
# ---------------------------------------------------------------------------
class AudioLink:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._listeners = 0
        self._speaker_q: queue.Queue | None = None
        self._speaker_thread: threading.Thread | None = None
        self._speaker_proc: subprocess.Popen | None = None
        self._voices: dict[str, PiperVoice] = {}
        self._volume_applied = False

    def _check(self) -> None:
        if not config.AUDIO_ENABLED:
            raise AudioUnavailable("audio disabled in config")
        if not card_present():
            raise AudioUnavailable(f"sound card '{config.AUDIO_CARD}' not found "
                                   "(dtoverlay=walle-codeczero; I2S wiring)")
        if not self._volume_applied:          # the saved volume, once per start
            self._volume_applied = True
            try:
                self.set_volume(self._saved_volume(), save=False)
            except AudioUnavailable as exc:
                log.warning("could not set the speaker volume: %s", exc)

    # -- health ------------------------------------------------------------
    def health(self) -> dict:
        try:
            self._check()
            volume = self.volume()["percent"]
        except AudioUnavailable as exc:
            return {"available": False, "reason": str(exc)}
        return {"available": True, "reason": f"Codec Zero, speaker {volume}%",
                "card": config.AUDIO_CARD, "volume": volume,
                "browser_rate": config.AUDIO_BROWSER_RATE, "mic_clients": self._listeners}

    # -- volume ------------------------------------------------------------
    @staticmethod
    def _saved_volume() -> int:
        try:
            return max(0, min(100, int(VOLUME_FILE.read_text().strip())))
        except (OSError, ValueError):
            return DEFAULT_VOLUME

    def volume(self) -> dict:
        """Current speaker volume, as a percentage."""
        if not config.AUDIO_ENABLED:
            raise AudioUnavailable("audio disabled in config")
        match = re.search(r"\[(\d+)%\]", _amixer("sget", VOLUME_CONTROL))
        return {"percent": int(match.group(1)) if match else self._saved_volume()}

    def set_volume(self, percent: int, save: bool = True) -> dict:
        if not config.AUDIO_ENABLED:
            raise AudioUnavailable("audio disabled in config")
        percent = max(0, min(100, int(percent)))
        _amixer("-q", "sset", VOLUME_CONTROL, f"{percent}%", "unmute")
        if save:
            try:
                VOLUME_FILE.parent.mkdir(parents=True, exist_ok=True)
                VOLUME_FILE.write_text(f"{percent}\n")
            except OSError as exc:
                log.warning("could not save the volume: %s", exc)
        return {"percent": percent}

    # -- mic ---------------------------------------------------------------
    def mic_chunks(self) -> Iterator[bytes]:
        """Yield 16 kHz mono PCM until the caller stops consuming."""
        self._check()
        try:
            proc = subprocess.Popen(["arecord", "-q", "-D", config.AUDIO_MIC_DEVICE, *RAW, "-"],
                                    stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        except OSError as exc:
            raise AudioUnavailable(f"arecord: {exc}") from exc
        return self._mic_reader(proc)

    def _mic_reader(self, proc: subprocess.Popen) -> Iterator[bytes]:
        with self._lock:
            self._listeners += 1
        log.info("mic stream opened (%d listener(s))", self._listeners)
        # 48k stereo needs 3x the bytes of the 16k mono we emit
        read_size = config.AUDIO_CHUNK * 2 * DECIMATION
        try:
            while True:
                raw = proc.stdout.read(read_size)
                if not raw:
                    err = proc.stderr.read().decode(errors="replace").strip() if proc.poll() else ""
                    if err:
                        log.warning("mic stream ended: %s", err[:200])
                    break
                converted = to_browser(raw)
                if converted:
                    yield converted
        except (BrokenPipeError, GeneratorExit):
            pass
        except Exception as exc:
            log.warning("mic stream failed: %s", exc)
        finally:
            if proc.poll() is None:
                proc.kill()
            proc.wait()
            with self._lock:
                self._listeners -= 1
            log.info("mic stream closed (%d listener(s))", self._listeners)

    # -- speaker -----------------------------------------------------------
    def play(self, pcm_16k_mono: bytes) -> None:
        """Queue converted audio for the background player. Returns instantly."""
        self._check()
        payload = to_speaker(pcm_16k_mono)
        if not payload:
            return
        self._ensure_speaker()
        try:
            self._speaker_q.put_nowait(payload)
        except queue.Full:
            log.debug("speaker queue full, dropping chunk")

    def _ensure_speaker(self) -> None:
        with self._lock:
            if self._speaker_thread is None or not self._speaker_thread.is_alive():
                self._speaker_q = queue.Queue(maxsize=SPEAKER_QUEUE_SIZE)
                self._speaker_thread = threading.Thread(
                    target=self._speaker_loop, daemon=True, name="speaker-pipe")
                self._speaker_thread.start()

    def _speaker_loop(self) -> None:
        """One aplay for a run of chunks; it exits after SPEAKER_IDLE_S of
        silence so the card is not held open (and hissing) all day."""
        proc: subprocess.Popen | None = None
        while True:
            try:
                data = self._speaker_q.get(timeout=SPEAKER_IDLE_S)
            except queue.Empty:
                break
            for attempt in range(2):
                try:
                    if proc is None or proc.poll() is not None:
                        proc = subprocess.Popen(
                            ["aplay", "-q", "-D", config.AUDIO_SPEAKER_DEVICE, *RAW, "-"],
                            stdin=subprocess.PIPE, stderr=subprocess.DEVNULL)
                        self._speaker_proc = proc
                    proc.stdin.write(data)
                    proc.stdin.flush()
                    break
                except (OSError, ValueError) as exc:
                    if proc and proc.poll() is None:
                        proc.kill()
                    proc = None
                    if attempt:
                        log.warning("speaker: aplay failed (%s), dropping chunk", exc)
        if proc:
            try:
                proc.stdin.close()               # let it finish what it has
                proc.wait(timeout=5)
            except (OSError, subprocess.TimeoutExpired):
                proc.kill()
        self._speaker_proc = None

    # -- speech ------------------------------------------------------------
    ESPEAK_VOICES = {"en": "en-us", "bn": "bn"}
    SPEECH_CHUNK_S = 0.2

    def speak(self, text: str, language: str = "en") -> float:
        """Say text through the robot's speaker. Blocks until the last chunk
        is queued; returns the length of the speech in seconds.

        Piper (offline neural voices, natural-sounding, English and Bangla)
        when its binary and the voice for the language are installed, else
        espeak-ng's robot voice. Both give mono 16-bit audio at the voice's
        own rate; that is resampled to the 16 kHz mono the speaker path takes
        and fed in at real time so the 20-chunk queue never drops words.
        """
        try:
            voiced = self._piper(text, language)
        except (OSError, ValueError, KeyError, subprocess.SubprocessError) as exc:
            log.warning("piper failed, falling back to espeak-ng: %s", exc)
            voiced = None
        try:
            rate, samples = voiced or self._espeak(text, language)
        except FileNotFoundError as exc:
            raise AudioUnavailable(f"no speech engine: {exc}") from exc
        except (subprocess.CalledProcessError, subprocess.TimeoutExpired) as exc:
            raise AudioUnavailable(f"speech failed: {exc}") from exc
        if not len(samples):
            return 0.0
        target = config.AUDIO_BROWSER_RATE
        positions = np.arange(0, len(samples), rate / target)
        pcm = np.interp(positions, np.arange(len(samples)), samples).astype("<i2").tobytes()
        log.info("speak: %.1f s of speech", len(pcm) / 2 / target)
        step = int(target * self.SPEECH_CHUNK_S) * 2
        started = time.monotonic()
        for i, offset in enumerate(range(0, len(pcm), step)):
            # keep at most ~1 s queued ahead of the speaker
            ahead = i * self.SPEECH_CHUNK_S - (time.monotonic() - started)
            if ahead > 1.0:
                time.sleep(ahead - 1.0)
            self.play(pcm[offset:offset + step])
        return len(pcm) / 2 / target

    def warm_voices(self) -> None:
        """Load the Piper voices now, so the first sentence is not 5 s late."""
        for language in ("en", "bn"):
            try:
                self._piper(".", language)
            except (OSError, ValueError, KeyError, subprocess.SubprocessError) as exc:
                log.warning("could not preload the %s voice: %s", language, exc)

    def _piper(self, text: str, language: str):
        """(rate, samples) from Piper, or None if it or the voice is missing."""
        if config.TTS_ENGINE != "piper":
            return None
        home = Path(config.PIPER_DIR).expanduser()
        binary = home / "piper" / "piper"
        voice = {"en": config.TTS_VOICE_EN, "bn": config.TTS_VOICE_BN}.get(language)
        model = home / "voices" / f"{voice}.onnx"
        if not voice or not binary.exists() or not model.exists():
            return None
        meta = json.loads(model.with_suffix(".onnx.json").read_text(encoding="utf-8"))
        command = [str(binary), "-m", str(model), "-q",
                   "--length_scale", str(config.TTS_LENGTH_SCALE)]
        if language == "bn" and meta.get("num_speakers", 1) > 1:
            command += ["-s", str(int(config.TTS_BN_SPEAKER))]
        with self._lock:
            voice_proc = self._voices.get(language)
            if voice_proc is None or voice_proc.command != command:
                if voice_proc:
                    voice_proc.close()
                voice_proc = self._voices[language] = PiperVoice(command)
        wav_bytes = voice_proc.say(text)
        with wave.open(io.BytesIO(wav_bytes)) as wav:
            return wav.getframerate(), np.frombuffer(wav.readframes(wav.getnframes()), dtype="<i2")

    def _espeak(self, text: str, language: str):
        voice = self.ESPEAK_VOICES.get(language, language)
        out = subprocess.run(["espeak-ng", "-v", voice, "-s", "150", "--stdout", text],
                             capture_output=True, timeout=30, check=True).stdout
        with wave.open(io.BytesIO(out)) as wav:
            return wav.getframerate(), np.frombuffer(wav.readframes(wav.getnframes()), dtype="<i2")

    def stop_speaker(self) -> None:
        """Drop queued speech and cut what is playing."""
        q = self._speaker_q
        if q:
            while not q.empty():
                try:
                    q.get_nowait()
                except queue.Empty:
                    break
        proc = self._speaker_proc
        if proc and proc.poll() is None:
            proc.kill()


_link: AudioLink | None = None
_link_lock = threading.Lock()


def link() -> AudioLink:
    global _link
    with _link_lock:
        if _link is None:
            _link = AudioLink()
        return _link
