"""
HTTP interface: one command endpoint, one telemetry endpoint, one video
stream, and a self-contained control page.

The original served a pre-built Vue bundle over Flask while taking
commands over a separate WebSocket on another port, with a PyQt desktop
client as a third moving part. Here the browser talks plain HTTP to the
same dispatcher everything else uses. Fewer parts, and nothing to rebuild
with npm when you want to change a button.
"""

from __future__ import annotations

import logging
import socket
import ssl
from pathlib import Path

from flask import Flask, Response, jsonify, request, send_from_directory

from . import config
from .robot import robot

from .hal.audio import AudioUnavailable, link as audio_link

log = logging.getLogger(__name__)

# Werkzeug logs a line per request, and the UI polls telemetry once a second,
# so at INFO the journal is almost entirely access logs -- which is what
# buried the ultrasonic warnings. Errors still come through.
logging.getLogger("werkzeug").setLevel(logging.WARNING)

UI_DIR = Path(__file__).resolve().parent / "ui"

app = Flask(__name__, static_folder=None)


@app.after_request
def _no_store(response):
    response.headers["Cache-Control"] = "no-store"
    return response


@app.route("/")
def index():
    return send_from_directory(UI_DIR, "index.html")


@app.route("/ui/<path:filename>")
def ui_asset(filename: str):
    return send_from_directory(UI_DIR, filename)


@app.route("/video_feed")
def video_feed():
    machine = robot()
    if not machine.camera.available:
        return Response("camera unavailable: " + machine.camera.error, status=503,
                        mimetype="text/plain")
    return Response(
        machine.camera.frames(),
        mimetype="multipart/x-mixed-replace; boundary=frame",
    )


@app.route("/snapshot.jpg")
def snapshot():
    frame = robot().camera.snapshot()
    if frame is None:
        return Response("no frame yet", status=503, mimetype="text/plain")
    return Response(frame, mimetype="image/jpeg")


@app.route("/api/command", methods=["GET", "POST"])
def api_command():
    machine = robot()
    if request.method == "GET":
        command = request.args.get("c", "")
        return jsonify(machine.execute(command))

    payload = request.get_json(silent=True)
    if payload is None:
        command = (request.get_data(as_text=True) or "").strip()
        return jsonify(machine.execute(command))
    if isinstance(payload, dict) and "command" in payload:
        return jsonify(machine.execute(payload["command"]))
    return jsonify(machine.execute(payload))


@app.route("/api/commands")
def api_commands():
    """Every command the dispatcher accepts -- handy when scripting."""
    from .robot import _EXACT, _PREFIX
    return jsonify({
        "exact": sorted(_EXACT),
        "with_argument": sorted(_PREFIX),
    })


@app.route("/api/telemetry")
def api_telemetry():
    return jsonify(robot().telemetry())


def _probe(name: str, check) -> dict:
    """One hardware line: {name, ok, detail}. A check that raises is a
    failure with the exception as its detail -- a subsystem that cannot even
    be asked is not a healthy one."""
    try:
        ok, detail = check()
        return {"name": name, "ok": bool(ok), "detail": str(detail or "")}
    except Exception as exc:
        return {"name": name, "ok": False, "detail": f"{type(exc).__name__}: {exc}"}


def _health_items(machine) -> list[dict]:
    """Every piece of hardware, in roughly power-on order. Anything that is
    switched off in config reports ok with 'disabled' rather than failing:
    absent on purpose is not the same as broken."""
    from .hal import encoders as encoders_module
    from .hal import i2c, steering

    def i2c_chip(address):
        def check():
            found = i2c.probe(address)
            return found, f"0x{address:02X}" if found else f"nothing at 0x{address:02X}"
        return check

    def flag(obj, detail=""):
        return lambda: (obj.available, detail or getattr(obj, "error", "")
                        or getattr(obj, "fault", ""))

    def sonar(which):
        def check():
            side = gpio_devices.ranger().status()[which]
            return side["healthy"], side["fault"] or f"{side['distance']} cm"
        return check

    def cliff_check():
        status = machine.cliff.status()
        if not status["enabled"]:
            return True, "disabled in config"
        return status["healthy"], status["fault"] or f"{status['voltage']} V"

    def encoder_check():
        snap = machine.encoders.snapshot()
        blocked = snap["blocked"]
        return snap["available"] and not blocked, (
            "; ".join(f"{k}: {v}" for k, v in blocked.items())
            or f"L {snap['counts']['left']}  R {snap['counts']['right']} counts")

    def lidar_check():
        status = machine.lidar.status()
        if not status["enabled"]:
            return True, "disabled in config"
        return status["available"], status["fault"] or f"{status['rate_hz']} Hz"

    def steering_check():
        ready, why = steering.ready()
        return ready, why or f"channel {config.STEER_CHANNEL}, {steering.current():.0f} deg"

    def battery_check():
        status = machine.battery.status()
        return status["available"], f"{status['voltage']} V ({status['percent']}%)"

    def audio_check():
        health = audio_link().health()
        reason = health.get("reason", "")
        # Switched off in config is deliberate, not a fault.
        if reason == "disabled in config":
            return True, reason
        return health.get("available", False), reason

    from .hal import gpio_devices

    return [
        _probe("PCA9685 servo/motor driver", i2c_chip(config.PCA9685_ADDRESS)),
        _probe("IMU (MPU6050)", flag(machine.imu)),
        _probe("Battery ADC", battery_check),
        _probe("Wheel encoders", encoder_check),
        _probe("Steering servo", steering_check),
        _probe("Cliff sensor", cliff_check),
        _probe("Front sonar", sonar("front")),
        _probe("Rear sonar", sonar("rear")),
        _probe("Lidar", lidar_check),
        _probe("Camera", flag(machine.camera)),
        _probe("WS2812 lights", flag(machine.leds)),
        _probe("IR receiver", flag(machine.ir)),
        _probe("OLED panel", lambda: (True, "not fitted")
               if not config.OLED_ENABLED else i2c_chip(config.OLED_ADDRESS)()),
        _probe("Audio", audio_check),
    ]


@app.route("/api/health")
def api_health():
    items = _health_items(robot())
    return jsonify({
        "ok": all(item["ok"] for item in items),
        "items": items,
        "passed": sum(1 for item in items if item["ok"]),
        "total": len(items),
    })


@app.route("/api/ir/state")
def api_ir_state():
    """Everything the remote-config panel needs in one poll."""
    from .hal import ir as ir_module
    machine = robot()
    receiver = machine.ir
    return jsonify({
        "available": receiver.available,
        "error": receiver.error,
        "learning": receiver.learning,
        "last_code": None if receiver.last_code is None else f"0x{receiver.last_code:03X}",
        "press_id": receiver.press_id,
        "keymap": {f"0x{code:03X}": action for code, action in sorted(receiver.keymap.items())},
        "actions": ir_module.ACTIONS,
        "labels": ir_module.ACTION_LABELS,
    })


@app.route("/api/ir/learning", methods=["POST"])
def api_ir_learning():
    """Toggle capture-only mode so mapping a key does not drive the robot."""
    payload = request.get_json(silent=True) or {}
    machine = robot()
    machine.ir.learning = bool(payload.get("enabled"))
    if machine.ir.learning:
        machine.execute("stop")
    return jsonify({"status": "ok", "learning": machine.ir.learning})


@app.route("/api/ir/keymap", methods=["POST", "DELETE"])
def api_ir_keymap():
    machine = robot()
    if request.method == "DELETE":
        machine.ir.reset_keymap()
        return jsonify({"status": "ok", "reset": True})

    payload = request.get_json(silent=True) or {}
    raw = payload.get("keymap")
    if not isinstance(raw, dict):
        return jsonify({"status": "error", "message": "keymap must be an object"}), 400

    mapping = {}
    for code, action in raw.items():
        try:
            value = int(str(code), 0)
        except (TypeError, ValueError):
            return jsonify({"status": "error", "message": f"bad code: {code}"}), 400
        mapping[value] = str(action)
    machine.ir.set_keymap(mapping)
    return jsonify({"status": "ok", "saved": len(mapping)})


@app.route("/api/wifi/status")
def api_wifi_status():
    machine = robot()
    status = machine.wifi.status()
    status["saved"] = machine.wifi.saved_networks()
    return jsonify(status)


@app.route("/api/wifi/scan")
def api_wifi_scan():
    return jsonify({"networks": robot().wifi.scan()})


@app.route("/api/wifi/connect", methods=["POST"])
def api_wifi_connect():
    """Join a network. POST only, so the password never lands in a URL."""
    payload = request.get_json(silent=True) or {}
    ssid = str(payload.get("ssid", "")).strip()
    password = payload.get("password") or None
    if not ssid:
        return jsonify({"status": "error", "message": "network name required"}), 400
    ok, message = robot().wifi.connect(ssid, password)
    return jsonify({"status": "ok" if ok else "error", "message": message})


@app.route("/api/wifi/forget", methods=["POST"])
def api_wifi_forget():
    payload = request.get_json(silent=True) or {}
    name = str(payload.get("name", "")).strip()
    if not name:
        return jsonify({"status": "error", "message": "name required"}), 400
    ok = robot().wifi.forget(name)
    return jsonify({"status": "ok" if ok else "error"})


@app.route("/api/wifi/mode", methods=["POST"])
def api_wifi_mode():
    payload = request.get_json(silent=True) or {}
    ok, message = robot().wifi.set_mode(payload.get("mode", ""))
    return jsonify({"status": "ok" if ok else "error", "mode": message})


@app.route("/api/wifi/ap", methods=["POST"])
def api_wifi_ap():
    payload = request.get_json(silent=True) or {}
    machine = robot()
    if payload.get("enabled"):
        ok = machine.wifi.start_ap()
    else:
        ok = machine.wifi.stop_ap()
    return jsonify({"status": "ok" if ok else "error", "ap": machine.wifi.ap_active})


@app.route("/simple")
def simple_page():
    """Cut-down driving page for a small phone: video, steer, throttle."""
    return send_from_directory(UI_DIR, "simple.html")


@app.route("/lidar")
def lidar_page():
    return send_from_directory(UI_DIR, "lidar.html")


@app.route("/api/lidar/scan")
def api_lidar_scan():
    return jsonify(robot().lidar.view())


@app.route("/api/maps")
def api_maps():
    from .mapping.recorder import list_runs
    return jsonify({"runs": list_runs(), "recorder": robot().mapper.status()})


@app.route("/api/maps/<name>/log.jsonl")
def api_map_download(name: str):
    """Download a recorded run. The name is checked against the list of
    runs rather than trusted, so it can't walk out of the maps folder."""
    from .mapping.recorder import MAPS_DIR, list_runs
    if name not in {run["name"] for run in list_runs()}:
        return jsonify({"error": "no such run"}), 404
    return send_from_directory(MAPS_DIR / name, "log.jsonl", as_attachment=True,
                               download_name=f"tank-map-{name}.jsonl")


@app.route("/api/audio/health")
def audio_health():
    return jsonify(audio_link().health())


@app.route("/api/audio/mic")
def audio_mic():
    try:
        chunks = audio_link().mic_chunks()
    except AudioUnavailable as exc:
        return jsonify({"error": str(exc)}), 503
    return Response(chunks, mimetype="application/octet-stream",
                    headers={"X-Sample-Rate": str(config.AUDIO_BROWSER_RATE),
                             "X-Channels": "1"})


@app.route("/api/audio/volume", methods=["GET", "POST"])
def audio_volume():
    try:
        if request.method == "POST":
            payload = request.get_json(silent=True) or {}
            if "percent" not in payload:
                return jsonify({"error": "percent required"}), 400
            return jsonify(audio_link().set_volume(payload["percent"]))
        return jsonify(audio_link().volume())
    except (AudioUnavailable, ValueError, TypeError) as exc:
        return jsonify({"error": str(exc)}), 503


@app.route("/api/audio/speaker", methods=["POST"])
def audio_speaker():
    try:
        audio_link().play(request.get_data())
    except AudioUnavailable as exc:
        return jsonify({"error": str(exc)}), 503
    return "", 204


# A client that connects and never finishes the handshake -- a browser's
# speculative spare connection, a phone dropping off Wi-Fi -- used to hang
# the accept loop, and with it the whole UI, until the service restarted.
# Seconds a single socket read or write may stall before that connection
# is dropped. Per operation, so the long-lived video stream is unaffected.
CLIENT_SOCKET_TIMEOUT_S = 30
_TLS_HANDSHAKE = 0x16            # first byte of every TLS ClientHello


def _redirect_to_https(connection, port: int) -> None:
    """Answer a plain-HTTP request on the HTTPS port with a redirect, so
    typing the address without https:// still lands on the panel."""
    try:
        head = connection.recv(4096).decode("latin-1", "replace")
        lines = head.split("\r\n")
        path = lines[0].split(" ")[1] if len(lines[0].split(" ")) > 1 else "/"
        host = next((line.split(":", 1)[1].strip() for line in lines[1:]
                     if line.lower().startswith("host:")), "")
        host = host.rsplit(":", 1)[0] if host and not host.endswith("]") else host
        location = f"https://{host or config.HTTP_HOST}:{port}{path}"
        connection.sendall((f"HTTP/1.1 301 Moved Permanently\r\nLocation: {location}\r\n"
                            "Content-Length: 0\r\nConnection: close\r\n\r\n").encode("latin-1"))
    except OSError:
        pass


def _serve_tls_per_connection(server, cert_and_key) -> None:
    """Do each connection's TLS work on that request's own worker thread.

    werkzeug would wrap the listening socket and handshake inside its single
    accept loop, with no timeout, so one silent client froze the panel. Here
    the accept loop only accepts. The worker thread peeks at the first byte:
    a TLS handshake is wrapped and served, anything else is plain HTTP and
    gets a redirect to https://.
    """
    from werkzeug.serving import load_ssl_context

    context = load_ssl_context(*cert_and_key)
    server.ssl_context = context          # so werkzeug reports https URLs
    port = server.server_address[1]
    plain_finish = server.finish_request

    def finish_request(connection, address):
        connection.settimeout(CLIENT_SOCKET_TIMEOUT_S)
        try:
            first = connection.recv(1, socket.MSG_PEEK)
            if not first:
                return
            if first[0] != _TLS_HANDSHAKE:
                _redirect_to_https(connection, port)
                return
            connection = context.wrap_socket(connection, server_side=True)
        except (OSError, ssl.SSLError) as exc:
            log.debug("dropped connection from %s: %s", address[0], exc)
            return
        try:
            plain_finish(connection, address)
        finally:
            # socketserver only shuts down the plain socket it accepted,
            # which the TLS wrapper has taken over.
            try:
                connection.close()
            except OSError:
                pass

    server.finish_request = finish_request


def serve() -> None:
    from werkzeug.serving import make_server

    ssl_context = None
    if getattr(config, "HTTPS_ENABLED", False):
        base = Path(__file__).resolve().parent.parent
        cert, key = base / config.TLS_CERT, base / config.TLS_KEY
        if cert.exists() and key.exists():
            ssl_context = (str(cert), str(key))
            log.info("HTTPS enabled")
        else:
            log.error("HTTPS_ENABLED but %s or %s missing -- run make_cert.sh", cert, key)

    scheme = "https" if ssl_context else "http"
    log.info("starting %s server on %s:%s", scheme, config.HTTP_HOST, config.HTTP_PORT)
    try:
        # TLS is added below rather than passed in: werkzeug would do every
        # client's handshake inside its single accept loop, with no timeout.
        server = make_server(config.HTTP_HOST, config.HTTP_PORT, app, threaded=True)
    except OSError as exc:
        log.error("cannot bind %s:%s -- %s", config.HTTP_HOST, config.HTTP_PORT, exc)
        log.error("is another instance running? try: sudo systemctl stop rasptank")
        raise
    if ssl_context:
        _serve_tls_per_connection(server, ssl_context)
    log.info("control panel ready on %s://%s:%s", scheme, config.HTTP_HOST, config.HTTP_PORT)
    server.serve_forever()
