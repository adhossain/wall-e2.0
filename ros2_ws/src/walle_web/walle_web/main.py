"""
Entry point: `ros2 run walle_web web`.

The bridge node spins on a single-threaded executor in the background; the
HTTP server owns the main thread. Ctrl-C or a launch shutdown stops both
and leaves the car braked (the bridge publishes a final stop).
"""

from __future__ import annotations

import faulthandler
import logging
import signal
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions

from . import server, ws_compat
from .bridge import Bridge


def _spin(executor, bridge) -> None:
    """Spin, and come back after an unexpected error: one bad callback or a
    handle race used to kill this thread for good, leaving the console with
    no sensors while every node was still running."""
    while rclpy.ok():
        try:
            executor.spin()
        except Exception as exc:                # noqa: BLE001 -- keep the console alive
            if not rclpy.ok():
                break
            bridge.get_logger().error(f"ROS executor error, carrying on: {exc!r}")
            time.sleep(0.1)


def main(args=None) -> None:
    # `kill -USR1 <pid>` prints every thread's Python stack to the journal:
    # the console froze once (2026-11-22) and no debugger may attach here.
    faulthandler.register(signal.SIGUSR1, all_threads=True)
    logging.basicConfig(level=logging.INFO,
                        format="%(asctime)s %(levelname)-7s %(name)s: %(message)s",
                        datefmt="%H:%M:%S")
    # The HTTP server owns SIGINT/SIGTERM below; rclpy's handlers would race it.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    bridge = Bridge()
    # One thread is enough: no callback here blocks (service calls are made
    # from Flask threads and only wait on their futures). The 4-thread
    # executor re-built its wait set and handed every message to a worker,
    # which cost ~a whole core at the 600 MHz sleep clock.
    executor = SingleThreadedExecutor()
    executor.add_node(bridge)
    threading.Thread(target=_spin, args=(executor, bridge), name="ros", daemon=True).start()

    server.bridge = bridge
    ws_compat.start_in_background(bridge)
    try:
        httpd = server.make_server()
    except OSError as exc:
        bridge.get_logger().error(f"cannot bind port {server.config.HTTP_PORT}: {exc} -- "
                                  "is another copy (or the old rasptank service) running?")
        raise

    def stop(_signum, _frame):
        threading.Thread(target=httpd.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        httpd.serve_forever()
    finally:
        try:
            bridge.drive_state = {"direction": "stop", "steer": 0.0}
            bridge.apply_drive()
            bridge.recorder.stop()
            bridge.wake("shutdown")          # never leave the CPU or sensors asleep
        except Exception:
            pass
        executor.shutdown()
        bridge.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
