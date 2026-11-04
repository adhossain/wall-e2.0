"""
A sampling profiler for the running bridge, for finding where its CPU goes.

`profile` (or `profile 30`) in the console samples every Python thread's
stack 100 times a second and writes ~/.walle/profile.txt: per thread, the
share of samples spent in each innermost walle_web/rclpy function, and the
heaviest whole stacks. Threads that only sit waiting are left out.
"""

from __future__ import annotations

import collections
import sys
import threading
import time
import traceback

from . import config

IDLE = ("wait", "select", "poll", "accept", "_wait", "sleep", "recv", "read", "readinto",
        "get", "spin_once", "acquire")


def _frame_key(frame) -> list[str]:
    stack = traceback.extract_stack(frame)
    return [f"{fs.filename.rsplit('/', 2)[-1]}:{fs.lineno} {fs.name}" for fs in stack]


def run(seconds: float = 20.0) -> str:
    names = {t.ident: t.name for t in threading.enumerate()}
    me = threading.get_ident()
    leaf: dict[str, collections.Counter] = collections.defaultdict(collections.Counter)
    stacks: dict[str, collections.Counter] = collections.defaultdict(collections.Counter)
    samples = 0
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        for ident, frame in sys._current_frames().items():
            if ident == me:
                continue
            stack = _frame_key(frame)
            if not stack or stack[-1].rsplit(" ", 1)[-1] in IDLE:
                continue
            name = names.get(ident) or str(ident)
            leaf[name][stack[-1]] += 1
            stacks[name][" > ".join(stack[-6:])] += 1
        samples += 1
        time.sleep(0.01)
    lines = [f"{samples} samples over {seconds:.0f} s (busy samples per thread)\n"]
    for name, counts in sorted(leaf.items(), key=lambda kv: -sum(kv[1].values())):
        total = sum(counts.values())
        lines.append(f"\n== {name}: busy in {100.0 * total / samples:.0f}% of samples")
        for where, n in counts.most_common(12):
            lines.append(f"  {100.0 * n / samples:5.1f}%  {where}")
        lines.append("  heaviest stacks:")
        for where, n in stacks[name].most_common(5):
            lines.append(f"  {100.0 * n / samples:5.1f}%  {where}")
    report = "\n".join(lines) + "\n"
    (config.CONFIG_DIR / "profile.txt").write_text(report, encoding="utf-8")
    return report
