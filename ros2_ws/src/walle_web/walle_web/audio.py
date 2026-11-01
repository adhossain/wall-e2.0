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
import json
import logging
import queue
import threading
import time
import urllib.error
import urllib.request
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
# Link
# ---------------------------------------------------------------------------
class AudioLink:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._listeners = 0
        self._speaker_q: queue.Queue | None = None
        self._speaker_thread: threading.Thread | None = None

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
        while True:
            try:
                data = self._speaker_q.get(timeout=3.0)
            except queue.Empty:
                break
            for attempt in range(2):
                try:
                    if conn is None:
                        conn = http.client.HTTPConnection(host, port, timeout=5.0)
                    conn.request("POST", "/speaker", body=data,
                                 headers={"Content-Type": "application/octet-stream"})
                    resp = conn.getresponse()
                    resp.read()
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
