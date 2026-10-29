#!/usr/bin/env python3
"""Watch both encoder counts live from the running rasptank service.

Read-only: polls /api/telemetry, never commands the motors. Ctrl+C to stop.
"""
import json
import ssl
import time
import urllib.request

URL = "https://localhost:5000/api/telemetry"
CTX = ssl._create_unverified_context()   # self-signed cert on the Pi

start = None
while True:
    try:
        with urllib.request.urlopen(URL, context=CTX, timeout=2) as r:
            e = json.load(r)["encoders"]
    except Exception as exc:
        print(f"telemetry unavailable: {exc}")
        time.sleep(1)
        continue
    c, s = e["counts"], e["skipped"]
    if start is None:
        start = dict(c)
        print(f"available={e['available']} blocked={e['blocked'] or 'none'}")
    print(f"\rLEFT {c['left'] - start['left']:+7d} (skip {s['left']})   "
          f"RIGHT {c['right'] - start['right']:+7d} (skip {s['right']})   ",
          end="", flush=True)
    time.sleep(0.2)
