"""Shared bits for the calibration tools: spin a node in the background
and collect messages while the user follows the prompts."""

from __future__ import annotations

import json
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from walle_hardware.node_util import LATCHED, SENSOR


class Collector(Node):
    def __init__(self, name: str) -> None:
        super().__init__(name)
        self.lock = threading.Lock()
        self.latest: dict[str, object] = {}
        self.buffers: dict[str, list] = {}

    def watch(self, topic: str, kind, sensor: bool = True) -> None:
        def callback(msg, topic=topic):
            with self.lock:
                self.latest[topic] = msg
                if topic in self.buffers:
                    self.buffers[topic].append(msg)
        self.create_subscription(kind, topic, callback, SENSOR if sensor else 10)

    def watch_status(self, node: str) -> None:
        topic = f"/{node}/status"
        self.create_subscription(String, topic,
                                 lambda m, t=topic: self._json(t, m), LATCHED)

    def _json(self, topic: str, msg: String) -> None:
        try:
            with self.lock:
                self.latest[topic] = json.loads(msg.data)
                if topic in self.buffers:
                    self.buffers[topic].append(self.latest[topic])
        except ValueError:
            pass

    def record(self, topic: str, seconds: float) -> list:
        with self.lock:
            self.buffers[topic] = []
        time.sleep(seconds)
        with self.lock:
            return self.buffers.pop(topic)

    def wait_for(self, topic: str, timeout: float = 5.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self.lock:
                if topic in self.latest:
                    return self.latest[topic]
            time.sleep(0.1)
        return None


def start(name: str) -> Collector:
    rclpy.init()
    node = Collector(name)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    return node


def finish(node: Collector) -> None:
    node.destroy_node()
    rclpy.try_shutdown()


def ask(prompt: str) -> str:
    try:
        return input(prompt).strip()
    except EOFError:
        return ""
