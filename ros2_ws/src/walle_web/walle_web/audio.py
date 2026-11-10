"""
Audio link to the Pi Zero.

The Zero owns the DA7212 and will only speak 48 kHz stereo -- asking it for
mono or 16 kHz fails outright at the ALSA level. Browsers want something
smaller. So the Pi 4 sits in the middle and converts in both directions,
which is the right place for it: the Zero is a single-core ARMv6 with
nothing to spare and this box has four cores mostly idle.

    mic:      Zero 48k stereo  ->  16k mono  ->  browser
    speaker:  browser 16k mono ->  48k stereo ->  Zero

Conversion uses numpy rather than audioop, which was removed in Python 3.13.

Nothing here touches audio hardware directly. If the Zero is unreachable the
calls raise AudioUnavailable and the routes turn that into a 503, rather than
the firmware hanging on a dead link.

Speaker latency: the browser POSTs chunks fire-and-forget (no await), the
Flask handler queues them and returns 204 immediately, and a background
thread streams them to the Zero over a persistent HTTP connection. The Zero
keeps a single aplay process alive and pipe-writes into it, so each chunk
is a sub-millisecond buffer copy rather than a process spawn. End-to-end
latency is under 200 ms.
"""

from __future__ import annotations

import http.client
import io
import json
import logging
import queue
import select
import subprocess
import tempfile
import threading
import time
import urllib.error
import urllib.request
import wave
from pathlib import Path
from typing import Iterator
from urllib.parse import urlparse

import numpy as np

from . import config

log = logging.getLogger(__name__)

DECIMATION = 3          # 48000 / 16000
SPEAKER_QUEUE_SIZE = 20


class AudioUnavailable(RuntimeError):
    """The Zero did not answer, or answered with something unusable."""


def _url(path: str) -> str:
    return f"{config.AUDIO_ZERO_URL.rstrip('/')}{path}"


def _host_port() -> tuple[str, int]:
    parsed = urlparse(config.AUDIO_ZERO_URL)
    return parsed.hostname or "192.168.7.2", parsed.port or 8081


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


def to_zero(raw: bytes) -> bytes:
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
        self._voices: dict[str, PiperVoice] = {}

    # -- health ------------------------------------------------------------
    def health(self) -> dict:
        if not config.AUDIO_ENABLED:
            return {"available": False, "reason": "disabled in config"}
        try:
            with urllib.request.urlopen(_url("/health"), timeout=2.0) as response:
                payload = json.loads(response.read().decode())
        except urllib.error.URLError as exc:
            return {"available": False, "reason": f"zero unreachable: {exc.reason}"}
        except Exception as exc:
            return {"available": False, "reason": str(exc)}
        payload["available"] = True
        payload["browser_rate"] = config.AUDIO_BROWSER_RATE
        payload["mic_clients"] = self._listeners
        return payload

    # -- volume ------------------------------------------------------------
    def volume(self) -> dict:
        """Current speaker volume, as a percentage."""
        return self._volume_call("GET")

    def set_volume(self, percent: int) -> dict:
        return self._volume_call("POST", {"percent": max(0, min(100, int(percent)))})

    def _volume_call(self, method: str, payload: dict | None = None) -> dict:
        if not config.AUDIO_ENABLED:
            raise AudioUnavailable("audio disabled in config")
        data = json.dumps(payload).encode() if payload is not None else None
        request = urllib.request.Request(
            _url("/volume"), data=data, method=method,
            headers={"Content-Type": "application/json"} if data else {},
        )
        try:
            with urllib.request.urlopen(request, timeout=3.0) as response:
                return json.loads(response.read().decode())
        except urllib.error.URLError as exc:
            raise AudioUnavailable(f"zero unreachable: {exc.reason}") from exc

    # -- mic ---------------------------------------------------------------
    def mic_chunks(self) -> Iterator[bytes]:
        """Yield 16 kHz mono PCM until the caller stops consuming."""
        if not config.AUDIO_ENABLED:
            raise AudioUnavailable("audio disabled in config")
        try:
            stream = urllib.request.urlopen(_url("/mic"), timeout=5.0)
        except urllib.error.URLError as exc:
            raise AudioUnavailable(f"zero unreachable: {exc.reason}") from exc

        with self._lock:
            self._listeners += 1
        log.info("mic stream opened (%d listener(s))", self._listeners)
        # 48k stereo needs 3x the bytes of the 16k mono we emit
        read_size = config.AUDIO_CHUNK * 2 * DECIMATION
        try:
            while True:
                raw = stream.read(read_size)
                if not raw:
                    break
                converted = to_browser(raw)
                if converted:
                    yield converted
        except (BrokenPipeError, ConnectionResetError, GeneratorExit):
            pass
        except Exception as exc:
            log.warning("mic stream failed: %s", exc)
        finally:
            try:
                stream.close()
            except Exception:
                pass
            with self._lock:
                self._listeners -= 1
            log.info("mic stream closed (%d listener(s))", self._listeners)

    # -- speaker -----------------------------------------------------------
    def play(self, pcm_16k_mono: bytes) -> None:
        """Queue converted audio for the background sender. Returns instantly."""
        if not config.AUDIO_ENABLED:
            raise AudioUnavailable("audio disabled in config")
        payload = to_zero(pcm_16k_mono)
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
        conn: http.client.HTTPConnection | None = None
        host, port = _host_port()
        stats = {"n": 0, "post_max": 0.0, "wait_max": 0.0, "post_sum": 0.0}
        while True:
            waited = time.monotonic()
            try:
                data = self._speaker_q.get(timeout=3.0)
            except queue.Empty:
                if stats["n"]:
                    log.info("speaker: %d chunks, posts %.2f s total (max %.2f s), longest wait for a chunk %.2f s",
                             stats["n"], stats["post_sum"], stats["post_max"], stats["wait_max"])
                break
            got = time.monotonic()
            if stats["n"]:
                stats["wait_max"] = max(stats["wait_max"], got - waited)
            stats["n"] += 1
            for attempt in range(2):
                try:
                    if conn is None:
                        conn = http.client.HTTPConnection(host, port, timeout=5.0)
                    conn.request("POST", "/speaker", body=data,
                                 headers={"Content-Type": "application/octet-stream"})
                    resp = conn.getresponse()
                    resp.read()
                    took = time.monotonic() - got
                    stats["post_sum"] += took
                    stats["post_max"] = max(stats["post_max"], took)
                    break
                except (OSError, http.client.HTTPException):
                    if conn:
                        try:
                            conn.close()
                        except OSError:
                            pass
                        conn = None
                    if attempt > 0:
                        log.warning("speaker: zero unreachable, dropping chunk")
        if conn:
            try:
                conn.close()
            except OSError:
                pass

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
        made = time.monotonic()
        self.wake_zero()
        log.info("speak: %.1f s of speech, wake_zero took %.2f s", len(pcm) / 2 / target,
                 time.monotonic() - made)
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
        q = self._speaker_q
        if q:
            while not q.empty():
                try:
                    q.get_nowait()
                except queue.Empty:
                    break

    # -- zero power management ---------------------------------------------
    def sleep_zero(self) -> None:
        self.stop_speaker()
        try:
            self._power_call("sleep")
            log.info("zero entering sleep")
        except AudioUnavailable:
            log.debug("zero unreachable for sleep, may already be off")

    def wake_zero(self) -> None:
        try:
            self._power_call("awake")
            log.info("zero waking up")
        except AudioUnavailable:
            log.debug("zero unreachable for wake")

    def _power_call(self, mode: str) -> dict:
        if not config.AUDIO_ENABLED:
            return {}
        data = json.dumps({"mode": mode}).encode()
        request = urllib.request.Request(
            _url("/power"), data=data, method="POST",
            headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(request, timeout=3.0) as response:
                return json.loads(response.read().decode())
        except urllib.error.URLError as exc:
            raise AudioUnavailable(f"zero unreachable: {exc.reason}") from exc


_link: AudioLink | None = None
_link_lock = threading.Lock()


def link() -> AudioLink:
    global _link
    with _link_lock:
        if _link is None:
            _link = AudioLink()
        return _link
