"""
Speech to text through Google Gemini, for the "Hey WALL-E" voice commands.

Vosk (offline, small English model) still listens for the wake phrase; the
sentence after the beep is sent here as a WAV and Gemini writes down what was
said -- English, Bangla, or both mixed in one sentence. If Gemini can't be
reached (no key, no internet, an error) listener.py falls back to Vosk's text.

The API key is read from ~/.walle/gemini_key (one line, chmod 600) or the
GEMINI_API_KEY environment variable. It is never logged and the backup skips
the file. Plain HTTPS with urllib: no extra Python packages on the robot.
"""

from __future__ import annotations

import base64
import io
import json
import logging
import os
import queue
import threading
import time
import urllib.error
import urllib.request
import wave

from . import config

log = logging.getLogger(__name__)

URL = "https://generativelanguage.googleapis.com/v1beta/models/{model}:generateContent"
PROMPT = (
    "Transcribe the speech in this recording exactly as spoken. It is a person giving a "
    "voice command to a small home robot named WALL-E. The speech may be English, Bangla "
    "(Bengali), or a mix of both. Write Bangla words in Bengali script and English words in "
    "English. Output only the transcript, with no quotes, notes or translation. If there is "
    "no clear speech, output nothing."
)


class SttError(Exception):
    pass


def api_key() -> str:
    key = os.environ.get("GEMINI_API_KEY", "").strip()
    if key:
        return key
    try:
        return (config.CONFIG_DIR / "gemini_key").read_text().strip()
    except OSError:
        return ""


def available() -> bool:
    return config.VOICE_STT == "gemini" and bool(api_key())


def _wav(pcm: bytes, rate: int) -> bytes:
    buffer = io.BytesIO()
    with wave.open(buffer, "wb") as out:
        out.setnchannels(1)
        out.setsampwidth(2)
        out.setframerate(rate)
        out.writeframes(pcm)
    return buffer.getvalue()


def _post(key: str, body: dict, model: str = "") -> dict:
    request = urllib.request.Request(
        URL.format(model=model or config.GEMINI_MODEL), data=json.dumps(body).encode(),
        headers={"Content-Type": "application/json", "x-goog-api-key": key})
    with urllib.request.urlopen(request, timeout=config.GEMINI_TIMEOUT_S) as response:
        return json.loads(response.read())


def transcribe(pcm: bytes, rate: int = 16000) -> str:
    """16-bit mono PCM -> the words said ("" for none). Raises SttError."""
    key = api_key()
    if not key:
        raise SttError("no Gemini API key (~/.walle/gemini_key)")
    body = {
        "contents": [{"parts": [
            {"text": PROMPT},
            {"inline_data": {"mime_type": "audio/wav",
                             "data": base64.b64encode(_wav(pcm, rate)).decode()}},
        ]}],
        # No thinkingConfig: the Gemini 3.x models reject thinkingBudget (HTTP 400),
        # and the Lite models answer a transcript in ~2 s without it.
        "generationConfig": {"temperature": 0.0},
    }
    # Google's answer time is uneven (2 s usually, 12 s now and then, even on a
    # paid key), so a request still unanswered after GEMINI_HEDGE_S is sent
    # again to GEMINI_BACKUP_MODEL and whichever answers first is used.
    started = time.monotonic()
    answers: queue.Queue = queue.Queue()

    def ask(model: str) -> None:
        try:
            answers.put((model, _post(key, body, model), None))
        except urllib.error.HTTPError as exc:
            answers.put((model, None, f"HTTP {exc.code}: {exc.read()[:200].decode(errors='replace')}"))
        except (urllib.error.URLError, TimeoutError, OSError, ValueError) as exc:
            answers.put((model, None, f"unreachable: {exc}"))

    models = [config.GEMINI_MODEL]
    if config.GEMINI_BACKUP_MODEL and config.GEMINI_BACKUP_MODEL != config.GEMINI_MODEL:
        models.append(config.GEMINI_BACKUP_MODEL)
    threading.Thread(target=ask, args=(models[0],), daemon=True).start()
    sent, errors, reply, model = 1, [], None, ""
    deadline = started + config.GEMINI_TIMEOUT_S
    while reply is None:
        wait = deadline - time.monotonic()
        if sent < len(models):
            wait = min(wait, started + config.GEMINI_HEDGE_S - time.monotonic())
        try:
            model, reply, error = answers.get(timeout=max(wait, 0.0))
        except queue.Empty:
            if sent < len(models) and time.monotonic() < deadline:
                threading.Thread(target=ask, args=(models[sent],), daemon=True).start()
                sent += 1
                continue
            raise SttError(f"Gemini gave no answer in {config.GEMINI_TIMEOUT_S:.0f} s") from None
        if error:
            errors.append(f"{model} {error}")
            if sent < len(models):                  # failed fast: try the backup at once
                threading.Thread(target=ask, args=(models[sent],), daemon=True).start()
                sent += 1
            elif len(errors) >= sent:
                raise SttError("Gemini " + "; ".join(errors))
    try:
        parts = reply["candidates"][0]["content"].get("parts", [])
    except (KeyError, IndexError):
        parts = []                                  # blocked or empty: nothing understood
    text = " ".join(p.get("text", "") for p in parts).strip().strip('"').strip()
    log.info("gemini stt: %s, %.1f s for %.1f s of audio", model, time.monotonic() - started,
             len(pcm) / (2 * rate))
    return text


_check_cache: tuple[float, tuple[bool, str]] | None = None
CHECK_CACHE_S = 120.0


def check() -> tuple[bool, str]:
    """For the health list, cached for CHECK_CACHE_S: the device check can refresh
    every 2 s, and each real check is a (tiny) paid Gemini request."""
    global _check_cache
    now = time.monotonic()
    if _check_cache and now - _check_cache[0] < CHECK_CACHE_S:
        return _check_cache[1]
    result = _check_now()
    _check_cache = (now, result)
    return result


def _check_now() -> tuple[bool, str]:
    """Does the model answer? A real (tiny) request: a retired
    model still shows in the model list but refuses to generate."""
    if config.VOICE_STT != "gemini":
        return True, "Vosk (offline, English only)"
    key = api_key()
    if not key:
        return False, "no key in ~/.walle/gemini_key -- using Vosk (English only)"
    try:
        _post(key, {"contents": [{"parts": [{"text": "Reply with OK."}]}],
                    "generationConfig": {"maxOutputTokens": 5}})
        return True, f"Gemini {config.GEMINI_MODEL} (English + Bangla)"
    except urllib.error.HTTPError as exc:
        why = {400: "bad request", 403: "key refused", 404: "model retired -- set voice.gemini_model",
               429: "free quota used up for now", 503: "Google overloaded"}.get(exc.code, "")
        return False, f"Gemini HTTP {exc.code} {why} -- using Vosk"
    except (urllib.error.URLError, TimeoutError, OSError) as exc:
        return False, f"Gemini unreachable ({exc}) -- using Vosk"
