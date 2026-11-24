"""
HTTP interface: the same routes the old firmware served, so the control
page, the phone page, the lidar page and any scripts written against
/api/command keep working.

    /                    control panel        /simple   phone driving page
    /lidar               lidar viewer         /video_feed  MJPEG stream
    /api/command         one command          /api/telemetry, /api/health
    /api/huskylens       HuskyLens results
    /api/ir/*  /api/wifi/*  /api/audio/*  /api/maps  /api/lidar/scan
"""

from __future__ import annotations

import logging
import socket
import ssl
from pathlib import Path

from flask import Flask, Response, jsonify, request, send_from_directory

from . import config, mapping
from .audio import AudioUnavailable, link as audio_link

log = logging.getLogger(__name__)
logging.getLogger("werkzeug").setLevel(logging.WARNING)   # no per-request access log

UI_DIR = Path(__file__).resolve().parent / "ui"
app = Flask(__name__, static_folder=None)
bridge = None          # set by main() before serving
VIDEO_UNSENT_BYTES = 48 * 1024      # about one frame waiting in the kernel per viewer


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


@app.route("/simple")
def simple_page():
    return send_from_directory(UI_DIR, "simple.html")


@app.route("/lidar")
def lidar_page():
    return send_from_directory(UI_DIR, "lidar.html")


@app.route("/video_feed")
def video_feed():
    camera = bridge.node_status("vision").get("camera", {})
    bridge.watch_video()
    if bridge.frame is None and not camera.get("available"):
        return Response("camera unavailable: " + (camera.get("error") or "vision node not running"),
                        status=503, mimetype="text/plain")
    # The stream is ~8 Mbit/s; a phone on weaker Wi-Fi takes 2-4. Left alone
    # the kernel queued ~600 KB (over a second of video) and the picture
    # trailed further and further behind. Capping the unsent bytes makes
    # each write wait for the link, and frames() then skips to the newest
    # frame: fewer frames on a slow link, but always current ones.
    sock = request.environ.get("werkzeug.socket")
    if sock is not None:
        try:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NOTSENT_LOWAT, VIDEO_UNSENT_BYTES)
        except (OSError, AttributeError) as exc:
            log.warning("video stream: could not cap the send queue: %s", exc)
    return Response(bridge.frames(), mimetype="multipart/x-mixed-replace; boundary=frame")


@app.route("/snapshot.jpg")
def snapshot():
    frame = bridge.fresh_frame()
    if frame is None:
        return Response("no frame yet", status=503, mimetype="text/plain")
    return Response(frame, mimetype="image/jpeg")


@app.route("/api/command", methods=["GET", "POST"])
def api_command():
    if request.method == "GET":
        # The UI numbers its commands (seq, per page load cid) so a start or
        # stop that overtakes another on the way is not acted on late.
        order = None
        if request.args.get("cid") and request.args.get("seq", "").isdigit():
            order = (request.args["cid"][:40], int(request.args["seq"]))
        return jsonify(bridge.execute(request.args.get("c", ""), order))
    payload = request.get_json(silent=True)
    if payload is None:
        return jsonify(bridge.execute((request.get_data(as_text=True) or "").strip()))
    if isinstance(payload, dict) and "command" in payload:
        return jsonify(bridge.execute(payload["command"]))
    return jsonify(bridge.execute(payload))


@app.route("/api/commands")
def api_commands():
    """Every command the dispatcher accepts -- handy when scripting."""
    from .bridge import EXACT, PREFIX
    return jsonify({"exact": sorted(EXACT), "with_argument": sorted(PREFIX)})


@app.route("/api/telemetry")
def api_telemetry():
    return jsonify(bridge.telemetry())


@app.route("/api/huskylens")
def api_huskylens():
    return jsonify(bridge.husky_view())


@app.route("/api/health")
def api_health():
    items = bridge.health_items()
    return jsonify({"ok": all(i["ok"] for i in items), "items": items,
                    "passed": sum(1 for i in items if i["ok"]), "total": len(items)})


# -- IR remote ------------------------------------------------------------------
@app.route("/api/ir/state")
def api_ir_state():
    ir = bridge.node_status("ir_remote")
    return jsonify({
        "available": ir.get("available", False),
        "error": ir.get("error", "ir_remote node not running"),
        "learning": ir.get("learning", False),
        "last_code": ir.get("last_code"),
        "press_id": ir.get("press_id", 0),
        "keymap": ir.get("keymap", {}),
        "actions": ir.get("actions", []),
        "labels": ir.get("labels", {}),
    })


@app.route("/api/ir/learning", methods=["POST"])
def api_ir_learning():
    """Capture-only mode, so mapping a key does not drive the robot."""
    enabled = bool((request.get_json(silent=True) or {}).get("enabled"))
    error = bridge.set_params("ir_remote", {"learning": enabled})
    if error:
        return jsonify({"status": "error", "message": error}), 503
    if enabled:
        bridge.execute("stop")
    return jsonify({"status": "ok", "learning": enabled})


@app.route("/api/ir/keymap", methods=["POST", "DELETE"])
def api_ir_keymap():
    import json
    if request.method == "DELETE":
        error = bridge.set_params("ir_remote", {"keymap_json": ""})
        return (jsonify({"status": "error", "message": error}), 503) if error else \
            jsonify({"status": "ok", "reset": True})
    raw = (request.get_json(silent=True) or {}).get("keymap")
    if not isinstance(raw, dict):
        return jsonify({"status": "error", "message": "keymap must be an object"}), 400
    mapping_ = {}
    for code, action in raw.items():
        try:
            mapping_[f"0x{int(str(code), 0):03X}"] = str(action)
        except (TypeError, ValueError):
            return jsonify({"status": "error", "message": f"bad code: {code}"}), 400
    error = bridge.set_params("ir_remote", {"keymap_json": json.dumps(mapping_)})
    if error:
        return jsonify({"status": "error", "message": error}), 503
    return jsonify({"status": "ok", "saved": len(mapping_)})


# -- Wi-Fi ------------------------------------------------------------------------
@app.route("/api/wifi/status")
def api_wifi_status():
    status = bridge.wifi.status()
    status["saved"] = bridge.wifi.saved_networks()
    return jsonify(status)


@app.route("/api/wifi/scan")
def api_wifi_scan():
    return jsonify({"networks": bridge.wifi.scan()})


@app.route("/api/wifi/connect", methods=["POST"])
def api_wifi_connect():
    """POST only, so the password never lands in a URL."""
    payload = request.get_json(silent=True) or {}
    ssid = str(payload.get("ssid", "")).strip()
    if not ssid:
        return jsonify({"status": "error", "message": "network name required"}), 400
    ok, message = bridge.wifi.connect(ssid, payload.get("password") or None)
    return jsonify({"status": "ok" if ok else "error", "message": message})


@app.route("/api/wifi/forget", methods=["POST"])
def api_wifi_forget():
    name = str((request.get_json(silent=True) or {}).get("name", "")).strip()
    if not name:
        return jsonify({"status": "error", "message": "name required"}), 400
    return jsonify({"status": "ok" if bridge.wifi.forget(name) else "error"})


@app.route("/api/wifi/mode", methods=["POST"])
def api_wifi_mode():
    ok, message = bridge.wifi.set_mode((request.get_json(silent=True) or {}).get("mode", ""))
    return jsonify({"status": "ok" if ok else "error", "mode": message})


@app.route("/api/wifi/ap", methods=["POST"])
def api_wifi_ap():
    enabled = (request.get_json(silent=True) or {}).get("enabled")
    ok = bridge.wifi.start_ap() if enabled else bridge.wifi.stop_ap()
    return jsonify({"status": "ok" if ok else "error", "ap": bridge.wifi.ap_active})


# -- Lidar and mapping ---------------------------------------------------------------
@app.route("/api/lidar/scan")
def api_lidar_scan():
    return jsonify(bridge.lidar_view())


@app.route("/api/maps")
def api_maps():
    return jsonify({"runs": mapping.list_runs(), "recorder": bridge.recorder.status()})


@app.route("/api/maps/<name>/bag.zip")
def api_map_download(name: str):
    data = mapping.zip_run(name)
    if data is None:
        return jsonify({"error": "no such run"}), 404
    return Response(data, mimetype="application/zip", headers={
        "Content-Disposition": f'attachment; filename="walle-map-{name}.zip"'})


# -- Audio (Codec Zero sound board on I2S) ------------------------------------------------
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
                    headers={"X-Sample-Rate": str(config.AUDIO_BROWSER_RATE), "X-Channels": "1"})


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


# -- Serving ------------------------------------------------------------------------------
# A client that connects and never finishes the TLS handshake -- a browser's
# speculative spare connection, a phone dropping off Wi-Fi -- used to hang
# werkzeug's single accept loop, and with it the whole UI, until a restart.
CLIENT_SOCKET_TIMEOUT_S = 30
_TLS_HANDSHAKE = 0x16            # first byte of every TLS ClientHello


def _redirect_to_https(connection, port: int) -> None:
    """Plain HTTP on the HTTPS port gets a redirect, so typing the address
    without https:// still lands on the panel."""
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
    The accept loop only accepts; the worker peeks at the first byte and
    either wraps the socket in TLS or answers with a redirect."""
    from werkzeug.serving import load_ssl_context

    context = load_ssl_context(*cert_and_key)
    server.ssl_context = context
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
            try:
                connection.close()
            except OSError:
                pass

    server.finish_request = finish_request


def make_server():
    from werkzeug.serving import make_server as werkzeug_server

    tls = None
    if config.HTTPS_ENABLED:
        cert, key = Path(config.TLS_CERT).expanduser(), Path(config.TLS_KEY).expanduser()
        if cert.exists() and key.exists():
            tls = (str(cert), str(key))
        else:
            log.error("HTTPS enabled but %s or %s is missing -- serving plain HTTP. "
                      "Run walle_bringup/scripts/make_cert.sh for the browser mic.", cert, key)
    server = werkzeug_server(config.HTTP_HOST, int(config.HTTP_PORT), app, threaded=True)
    if tls:
        _serve_tls_per_connection(server, tls)
    log.info("control panel on %s://%s:%s", "https" if tls else "http",
             config.HTTP_HOST, config.HTTP_PORT)
    return server
