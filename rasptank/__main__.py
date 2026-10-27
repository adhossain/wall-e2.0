"""Entry point: `python3 -m rasptank`."""

from __future__ import annotations

import argparse
import logging
import signal
import sys

from . import config


def main() -> int:
    parser = argparse.ArgumentParser(description="Adeept RaspTank firmware for Raspberry Pi OS Trixie")
    parser.add_argument("--port", type=int, default=config.HTTP_PORT)
    parser.add_argument("--no-camera", action="store_true", help="skip camera start-up")
    parser.add_argument("--no-ws", action="store_true", help="skip the legacy WebSocket bridge")
    parser.add_argument("--verbose", "-v", action="store_true")
    args = parser.parse_args()

    logging.basicConfig(
        level=logging.DEBUG if args.verbose else logging.INFO,
        format="%(asctime)s %(levelname)-7s %(name)s: %(message)s",
        datefmt="%H:%M:%S",
    )

    config.HTTP_PORT = args.port
    if args.no_camera:
        config.CAMERA_ENABLED = False
    if args.no_ws:
        config.WS_COMPAT_ENABLED = False

    from . import server, ws_compat
    from .hal import oled
    from .robot import robot

    machine = robot()

    status_screen = oled.StatusScreen(machine.telemetry)
    if status_screen.panel.available:
        status_screen.start()
    else:
        logging.getLogger(__name__).info("OLED not shown: %s", status_screen.panel.error)

    ws_compat.start_in_background()

    log = logging.getLogger(__name__)
    log.info("setting up signal handlers")

    def handle_signal(signum, _frame):
        log.info("signal %s received", signum)
        status_screen.shutdown()
        machine.shutdown()
        sys.exit(0)

    signal.signal(signal.SIGINT, handle_signal)
    signal.signal(signal.SIGTERM, handle_signal)

    log.info("about to call server.serve()")
    try:
        server.serve()
    finally:
        status_screen.shutdown()
        machine.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
