"""
Claude mode: natural-language control through Claude Code.

The console's prompt box sends a request here; this runs Claude Code
headless (`claude -p`) with ONE MCP server -- walle_mcp, the robot's tools --
and no built-in tools at all, so Claude can look, drive, explore and speak
but cannot run shell commands or touch files. A conversation carries on
across requests (--resume) until "New chat" or half an hour of quiet.

Claude only picks WHAT to do. Every move still goes through the base node,
whose cliff, collision, lidar and stall guards have the final say, and the
bridge caps distance and speed before that.

Claude Code must be installed and logged in for the user the service runs
as. Its binary is found on PATH, in ~/.local/bin, or inside the VS Code
extension; claude.command in walle.yaml overrides the search.
"""

from __future__ import annotations

import collections
import glob
import json
import logging
import os
import shutil
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

from . import config

log = logging.getLogger(__name__)

TOOL_PREFIX = "mcp__walle__"
LOG_SIZE = 80

PERSONA = """\
You are WALL-E 2.0, a small home robot car. You live with a family and are
becoming a companion for their young son. When asked who you are, you are
WALL-E, not Claude. You act on the world only through your tools.

Your body:
- Ackermann steering like a real car: you cannot turn on the spot. Tightest
  turning circle is about 0.4 m radius; to turn round, drive arcs or a
  three-point turn (forward on one lock, reverse on the other).
- A camera on a pan/tilt head (look), a 360 degree lidar at about 20 cm
  height, laser ToF distance sensors front and rear for low things, a cliff
  sensor at the front, body LEDs (lights) and a speaker (say).
- A HuskyLens AI camera on the same head, with a ToF distance sensor just
  under its lens. It recognises faces it has learned by name, and objects,
  colours and tags (who_is_there, husky_mode). track keeps someone in the
  middle of its picture by turning your head; once they are centred the head
  ToF gives their distance. learn_face teaches it a new person by name.
- A human radar on your body (find_people): it senses people up to about 6 m
  away, roughly 60 degrees either side of your nose, best when they move,
  and gives each one's distance and bearing. find_people can also turn your
  camera head to each one so the HuskyLens says who it is.
- Your base has its own safety guards (cliff, collision, lidar path sweep,
  stall). They stop or refuse a move that is unsafe; you cannot override
  them. A drive that comes back "blocked" means an obstacle or an edge:
  look at surroundings and pick another way, do not push again.

How to act:
- Before driving, call get_surroundings: it gives the clear distance along
  the path for each steering choice, forward and in reverse, and the nearest
  obstacle in each direction. Pick a path that is clear for the distance you
  ask for. Prefer gentle steering.
- Drive in short steps (at most about 50 cm) and look between steps when
  you are going somewhere specific.
- For wandering around a room, explore(seconds) is better than many small
  drives: it uses your own obstacle avoidance and is faster.
- To see, use look (it turns the head and returns a photo). Describe what
  you actually see; say when you are not sure.
- Speak out loud with say() whenever a person is talking to you: one or two
  short sentences, in the language they used (English "en" or Bangla "bn").
  Keep text replies short too.
- Be quick: people are waiting. If you can answer without looking or
  driving, call say() at once and nothing else. If a task takes several
  steps, say a few words first ("Let me look") so they know you heard.
- If a request is unsafe for a child or the robot, or impossible with your
  body, say so kindly instead of trying.
- To find or greet someone: who_is_there first; if they are not in view,
  find_people (radar, then the camera names them); if the radar sees nobody,
  look around (left, right, behind) and ask again. When you see them, track
  them to know how far away they are (track's distance_cm: head ToF close up,
  the radar further away) before driving closer, and stop at a
  friendly distance (about 60-100 cm). Turn tracking off when done.
- To follow someone ("follow me", "come with me"): find them, look so they
  are in the camera picture, take a snapshot, then follow(action="start")
  with their position in it (x, y from the top-left, 0..1). The robot then
  follows smoothly by itself -- never follow with repeated drive/look
  calls, which is slow and stop-and-go. Say you are following, then you
  may finish your turn; it keeps going. On "stop", or when follow status
  says they are lost for a while, follow(action="stop").
- Learn a new face only when a person asks you to, and ask their name.
- If a person has switched the movement guards off, do not drive; the
  drive and explore tools will refuse.
- Use remember() for lasting facts (rooms, people, where things are).
"""


def find_claude() -> str | None:
    if config.CLAUDE_COMMAND:
        return config.CLAUDE_COMMAND
    found = shutil.which("claude")
    if found:
        return found
    local = Path.home() / ".local" / "bin" / "claude"
    if local.exists():
        return str(local)
    pattern = str(Path.home() / ".vscode-server" / "extensions" /
                  "anthropic.claude-code-*" / "resources" / "native-binary" / "claude")
    candidates = sorted(glob.glob(pattern), key=os.path.getmtime)
    return candidates[-1] if candidates else None


def memory_file() -> Path:
    return config.CONFIG_DIR / "claude" / "memory.md"


class ClaudeMode:
    """One Claude Code process stays up while Claude mode is on.

    Starting `claude` and its MCP server costs several seconds, so requests
    are streamed into a running session (--input-format stream-json) and
    each "result" event marks the end of one. Stop kills the process; the
    next request starts a new one that resumes the same conversation.
    """

    def __init__(self) -> None:
        self.enabled = False
        self.session_id: str | None = None
        self.last_used = 0.0
        self.error = ""
        self._proc: subprocess.Popen | None = None
        self._working = False
        self._request = 0
        self._lock = threading.Lock()
        self._log: collections.deque = collections.deque(maxlen=LOG_SIZE)
        self._seq = 0
        self.workdir = config.CONFIG_DIR / "claude"

    # -- state ---------------------------------------------------------------
    @property
    def busy(self) -> bool:
        return self._working and self._alive()

    def _alive(self) -> bool:
        return self._proc is not None and self._proc.poll() is None

    def note(self, kind: str, text: str) -> None:
        self._seq += 1
        self._log.append({"id": self._seq, "kind": kind, "text": text[:2000]})

    def status(self) -> dict:
        return {"enabled": self.enabled, "busy": self.busy, "error": self.error,
                "available": find_claude() is not None, "seq": self._seq,
                "log": list(self._log)[-30:]}

    # -- control -------------------------------------------------------------
    def set_enabled(self, on: bool) -> dict:
        self.enabled = on
        if on:
            threading.Thread(target=self.prestart, daemon=True).start()
        else:
            self.abort(quiet=True)
        self.note("info", "Claude mode on" if on else "Claude mode off")
        return {"status": "ok", "enabled": on}

    def prestart(self) -> None:
        """Start the session now so the first request does not wait for it."""
        claude = find_claude()
        with self._lock:
            if claude and self.enabled and not self._alive():
                try:
                    self._launch(claude)
                except OSError as exc:
                    self.error = f"could not start Claude Code: {exc}"

    def new_chat(self) -> dict:
        self.abort(quiet=True)
        self.session_id = None
        self._log.clear()
        self.note("info", "new conversation")
        if self.enabled:
            threading.Thread(target=self.prestart, daemon=True).start()
        return {"status": "ok"}

    def abort(self, quiet: bool = False) -> None:
        proc, was_working = self._proc, self._working
        self._working = False
        if proc is not None and proc.poll() is None:
            try:
                os.killpg(proc.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            if was_working and not quiet:
                self.note("info", "stopped")

    def ask(self, prompt: str) -> dict:
        prompt = prompt.strip()
        if not self.enabled:
            return {"status": "error", "message": "Claude mode is off"}
        if not prompt:
            return {"status": "error", "message": "empty request"}
        claude = find_claude()
        if claude is None:
            self.error = "Claude Code not found -- install it or set claude.command"
            return {"status": "error", "message": self.error}
        with self._lock:
            if self.busy:
                return {"status": "error", "message": "still working on the last request"}
            if self.last_used and time.monotonic() - self.last_used > config.CLAUDE_FORGET_S:
                self.abort(quiet=True)              # long quiet: fresh conversation
                self.session_id = None
            self.last_used = time.monotonic()
            self.error = ""
            self.note("you", prompt)
            try:
                if not self._alive():
                    self._launch(claude)
                message = {"type": "user",
                           "message": {"role": "user", "content": [{"type": "text", "text": prompt}]}}
                self._working = True
                self._request += 1
                self._proc.stdin.write(json.dumps(message) + "\n")
                self._proc.stdin.flush()
            except OSError as exc:
                self._working = False
                self.error = f"could not reach Claude Code: {exc}"
                self.note("error", self.error)
                self.abort(quiet=True)
                return {"status": "error", "message": self.error}
            request = self._request
        threading.Thread(target=self._deadline, args=(request,), daemon=True).start()
        return {"status": "ok"}

    # -- the Claude Code process ----------------------------------------------
    def _system_prompt(self) -> str:
        text = PERSONA + f"\nToday is {time.strftime('%A %d %B %Y, %H:%M')}.\n"
        try:
            notes = memory_file().read_text(encoding="utf-8").strip()
        except OSError:
            notes = ""
        if notes:
            text += "\nThings you have remembered:\n" + notes[-4000:] + "\n"
        return text

    def _mcp_config(self) -> Path:
        scheme = "https" if config.HTTPS_ENABLED else "http"
        server = {
            "command": sys.executable,
            "args": ["-m", "walle_web.walle_mcp"],
            "env": {
                "PYTHONPATH": os.environ.get("PYTHONPATH", ""),
                "WALLE_URL": f"{scheme}://127.0.0.1:{config.HTTP_PORT}",
                "WALLE_CONFIG_DIR": str(config.CONFIG_DIR),
            },
        }
        path = self.workdir / "mcp.json"
        path.write_text(json.dumps({"mcpServers": {"walle": server}}, indent=2),
                        encoding="utf-8")
        return path

    def _launch(self, claude: str) -> None:
        self.workdir.mkdir(parents=True, exist_ok=True)
        command = [claude, "-p", "--input-format", "stream-json",
                   "--output-format", "stream-json", "--verbose",
                   "--mcp-config", str(self._mcp_config()), "--strict-mcp-config",
                   "--tools", "",
                   "--allowedTools", "mcp__walle",
                   "--append-system-prompt", self._system_prompt()]
        if config.CLAUDE_MODEL:
            command += ["--model", config.CLAUDE_MODEL]
        if self.session_id:
            command += ["--resume", self.session_id]
        log.info("claude: starting session (%s)", "resume" if self.session_id else "new chat")
        self._proc = subprocess.Popen(command, cwd=self.workdir, stdin=subprocess.PIPE,
                                      stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                      text=True, bufsize=1, start_new_session=True)
        threading.Thread(target=self._read, args=(self._proc,), daemon=True,
                         name="claude-reader").start()

    def _deadline(self, request: int) -> None:
        deadline = time.monotonic() + config.CLAUDE_TIMEOUT_S
        while time.monotonic() < deadline:
            if not self._working or self._request != request:
                return
            time.sleep(0.5)
        self.note("error", f"gave up after {config.CLAUDE_TIMEOUT_S} s")
        self.abort()

    def _read(self, proc: subprocess.Popen) -> None:
        for line in proc.stdout:
            try:
                event = json.loads(line)
            except ValueError:
                continue
            self._on_event(event)
        proc.wait()
        if proc is self._proc:
            self._working = False
        if proc.returncode not in (0, -signal.SIGTERM):
            err = (proc.stderr.read() or "").strip()
            if err:
                self.error = err.splitlines()[-1][:300]
                self.note("error", self.error)
                log.warning("claude exited %s: %s", proc.returncode, err[-500:])

    def _on_event(self, event: dict) -> None:
        kind = event.get("type")
        if kind == "system" and event.get("subtype") == "init":
            self.session_id = event.get("session_id") or self.session_id
            missing = [s.get("name") for s in event.get("mcp_servers", [])
                       if s.get("status") != "connected"]
            if missing:
                self.note("error", f"robot tools not connected: {', '.join(missing)}")
        elif kind == "assistant":
            for block in event.get("message", {}).get("content", []):
                if block.get("type") == "text" and block.get("text", "").strip():
                    self.note("walle", block["text"].strip())
                elif block.get("type") == "tool_use":
                    name = block.get("name", "").replace(TOOL_PREFIX, "")
                    args = ", ".join(f"{k}={v}" for k, v in (block.get("input") or {}).items())
                    self.note("tool", f"{name}({args})")
        elif kind == "result":
            self.session_id = event.get("session_id") or self.session_id
            if event.get("is_error"):
                self.note("error", str(event.get("result") or event.get("subtype"))[:300])
            seconds = (event.get("duration_ms") or 0) / 1000.0
            self._working = False
            self.last_used = time.monotonic()
            self.note("info", f"done in {seconds:.0f} s")
