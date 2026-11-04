"""
WALL-E's tools for Claude, as an MCP server on stdin/stdout.

Claude Code starts this (see claude_mode.py) and calls the tools below. Each
tool is a thin call to the running web bridge's /api/command, where the
skills are capped and every move goes through the base node's guards; this
process holds no robot state of its own.

Plain JSON-RPC 2.0 with the standard library only: the MCP stdio transport
is one JSON message per line, and the handful of methods a tool server
needs (initialize, tools/list, tools/call, ping) do not justify a pip
dependency on the robot.
"""

from __future__ import annotations

import json
import os
import ssl
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

PROTOCOL = "2025-06-18"
URL = os.environ.get("WALLE_URL", "https://127.0.0.1:5000")
MEMORY = Path(os.environ.get("WALLE_CONFIG_DIR", Path.home() / ".walle")) / "claude" / "memory.md"

# The console's certificate is self-signed, and this only ever talks to localhost.
_TLS = ssl.create_default_context()
_TLS.check_hostname = False
_TLS.verify_mode = ssl.CERT_NONE


def _command(title: str, data: dict | None = None, timeout: float = 90.0) -> dict:
    body = json.dumps({"title": title, "data": data or {}}).encode()
    request = urllib.request.Request(f"{URL}/api/command", data=body, method="POST",
                                     headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(request, timeout=timeout, context=_TLS) as response:
            return json.loads(response.read().decode())
    except (urllib.error.URLError, OSError, ValueError) as exc:
        return {"status": "error", "message": f"robot not reachable: {exc}"}


def _telemetry() -> dict:
    try:
        with urllib.request.urlopen(f"{URL}/api/telemetry", timeout=10, context=_TLS) as response:
            return json.loads(response.read().decode())
    except (urllib.error.URLError, OSError, ValueError) as exc:
        return {"error": f"robot not reachable: {exc}"}


def _text(value) -> list[dict]:
    if not isinstance(value, str):
        value = json.dumps(value, indent=1)
    return [{"type": "text", "text": value}]


def _with_photo(result: dict) -> list[dict]:
    """Text result plus a fresh camera frame."""
    shot = _command("claudeSnapshot")
    content = _text(result)
    if shot.get("status") == "ok":
        content.append({"type": "image", "data": shot["jpeg_b64"], "mimeType": "image/jpeg"})
    else:
        content += _text(f"(no photo: {shot.get('message')})")
    return content


# -- tools ---------------------------------------------------------------------
def get_status(_args: dict) -> list[dict]:
    t = _telemetry()
    if "error" in t:
        return _text(t)
    battery, odo = t.get("battery") or {}, t.get("odometry") or {}
    ranger = t.get("ranger") or {}
    return _text({
        "battery": f"{battery.get('voltage')} V, {battery.get('percent')}%"
                   + (" LOW" if battery.get("low") else ""),
        "mode": t.get("mode"),
        "asleep": (t.get("power") or {}).get("mode") == "sleep",
        "sonar_cm": {s: (ranger.get(s) or {}).get("distance") for s in ("front", "rear")},
        "cliff_ahead": bool((t.get("cliff") or {}).get("detected")),
        "pose_since_start": {"x_m": odo.get("x"), "y_m": odo.get("y"),
                             "heading_deg": odo.get("heading_deg")},
        "last_event": t.get("last_event"),
    })


def get_surroundings(_args: dict) -> list[dict]:
    return _text(_command("claudeSurroundings"))


def look(args: dict) -> list[dict]:
    result = _command("claudeLook", {"pan_deg": args.get("pan_deg", 0),
                                     "tilt_deg": args.get("tilt_deg", 0)})
    if result.get("status") != "ok":
        return _text(result)
    return _with_photo(result)


def drive(args: dict) -> list[dict]:
    return _text(_command("claudeDrive", {"distance_cm": args.get("distance_cm", 0),
                                          "steer": args.get("steer", 0),
                                          "speed": args.get("speed", 40)}, timeout=120))


def explore(args: dict) -> list[dict]:
    return _text(_command("claudeExplore", {"seconds": args.get("seconds", 20)}, timeout=120))


def stop(_args: dict) -> list[dict]:
    return _text(_command("claudeHalt"))


def say(args: dict) -> list[dict]:
    return _text(_command("claudeSay", {"text": args.get("text", ""),
                                        "language": args.get("language", "en")}, timeout=60))


def remember(args: dict) -> list[dict]:
    note = " ".join(str(args.get("note", "")).split())
    if not note:
        return _text("nothing to remember")
    MEMORY.parent.mkdir(parents=True, exist_ok=True)
    with MEMORY.open("a", encoding="utf-8") as f:
        f.write(f"- {time.strftime('%Y-%m-%d')}: {note}\n")
    return _text("remembered")


NUMBER = {"type": "number"}
TOOLS = {
    "get_status": (get_status, "Battery, current mode, sonar distances, cliff, pose and "
                               "head angles.", {}),
    "get_surroundings": (get_surroundings,
                         "What is around the robot: nearest obstacle in 8 directions, and "
                         "how far the body can drive along each steering choice forward and "
                         "in reverse (the same check the safety guard uses). Call before "
                         "driving.", {}),
    "look": (look, "Turn the camera head and take a photo. pan_deg: + left, - right "
                   "(-90..90); tilt_deg: + up, - down (-50..50); 0, 0 is straight ahead.",
             {"pan_deg": NUMBER, "tilt_deg": NUMBER}),
    "drive": (drive, "Drive a measured distance and stop. distance_cm: + forward, - reverse "
                     "(capped at 100). steer: -1..1, + left, - right, 0 straight; it is a "
                     "fraction of full lock and stays fixed for the whole drive. speed: "
                     "20-50 % (default 40). Returns distance travelled, heading change and "
                     "why it stopped; 'blocked by the safety guard' means do not retry the "
                     "same move.",
              {"distance_cm": NUMBER, "steer": NUMBER, "speed": NUMBER}),
    "explore": (explore, "Wander for some seconds (3-60) using the robot's own obstacle "
                         "avoidance, then stop. Good for roaming a room.",
                {"seconds": NUMBER}),
    "stop": (stop, "Stop all motion and any running mode now.", {}),
    "say": (say, "Speak out loud through the robot's speaker. language: 'en' or 'bn' "
                 "(Bangla, written in Bengali script). Keep it to a sentence or two.",
            {"text": {"type": "string"}, "language": {"type": "string", "enum": ["en", "bn"]}}),
    "remember": (remember, "Save a lasting note (a room, a person, where something is). "
                           "Notes come back in your instructions next time.",
                 {"note": {"type": "string"}}),
}
REQUIRED = {"look": [], "drive": ["distance_cm"], "say": ["text"], "remember": ["note"]}


def _tool_list() -> list[dict]:
    return [{"name": name, "description": description,
             "inputSchema": {"type": "object", "properties": props,
                             "required": REQUIRED.get(name, [])}}
            for name, (_fn, description, props) in TOOLS.items()]


def _handle(message: dict) -> dict | None:
    method, msg_id = message.get("method"), message.get("id")
    if msg_id is None:
        return None                                 # a notification: no reply
    if method == "initialize":
        result = {"protocolVersion": message.get("params", {}).get("protocolVersion", PROTOCOL),
                  "capabilities": {"tools": {}},
                  "serverInfo": {"name": "walle", "version": "1.0"}}
    elif method == "tools/list":
        result = {"tools": _tool_list()}
    elif method == "tools/call":
        params = message.get("params", {})
        entry = TOOLS.get(params.get("name"))
        if entry is None:
            return {"jsonrpc": "2.0", "id": msg_id,
                    "error": {"code": -32602, "message": f"unknown tool {params.get('name')}"}}
        content = entry[0](params.get("arguments") or {})
        failed = any('"status": "error"' in c.get("text", "") for c in content)
        result = {"content": content, "isError": failed}
    elif method == "ping":
        result = {}
    else:
        return {"jsonrpc": "2.0", "id": msg_id,
                "error": {"code": -32601, "message": f"no method {method}"}}
    return {"jsonrpc": "2.0", "id": msg_id, "result": result}


def main() -> None:
    for line in sys.stdin:
        line = line.strip()
        if not line:
            continue
        try:
            reply = _handle(json.loads(line))
        except Exception as exc:                    # never die mid-conversation
            reply = {"jsonrpc": "2.0", "id": None, "error": {"code": -32603, "message": str(exc)}}
        if reply is not None:
            sys.stdout.write(json.dumps(reply) + "\n")
            sys.stdout.flush()


if __name__ == "__main__":
    main()
