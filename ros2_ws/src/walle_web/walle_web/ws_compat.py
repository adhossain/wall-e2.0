"""
Optional WebSocket server speaking the original Adeept protocol on port
8888, so the stock PyQt desktop client and anything else built against it
still work. Commands go through the same dispatcher as the browser.

Needs python3-websockets; without it the bridge is simply not started.
"""

from __future__ import annotations

import asyncio
import json
import logging
import threading

from . import config

log = logging.getLogger(__name__)

try:
    import websockets
except ImportError:  # pragma: no cover
    websockets = None


def start_in_background(bridge) -> bool:
    if not config.WS_COMPAT_ENABLED:
        return False
    if websockets is None:
        log.info("python3-websockets not installed; legacy :%s bridge disabled",
                 config.WS_COMPAT_PORT)
        return False

    async def handler(connection, _path=None) -> None:
        authorised = not (config.WS_COMPAT_PASSWORD or config.WS_COMPAT_USER)
        async for raw in connection:
            if not authorised:
                credentials = str(raw).split(":")
                if (len(credentials) >= 2 and credentials[0] == config.WS_COMPAT_USER
                        and credentials[1] == config.WS_COMPAT_PASSWORD):
                    authorised = True
                    await connection.send("connected")
                else:
                    await connection.send("sorry, the username or password is wrong")
                continue
            try:
                payload = json.loads(raw)
            except (TypeError, ValueError):
                payload = raw
            result = bridge.execute(payload)
            await connection.send(json.dumps({"status": result.get("status", "ok"),
                                              "title": result.get("title", ""),
                                              "data": result.get("data")}))

    async def serve_forever() -> None:
        serve = websockets.serve
        try:  # websockets >= 14 keeps the modern implementation here
            from websockets.asyncio.server import serve as modern_serve
            serve = modern_serve
        except ImportError:
            pass
        async with serve(handler, "0.0.0.0", config.WS_COMPAT_PORT):
            log.info("legacy WebSocket bridge on :%s", config.WS_COMPAT_PORT)
            await asyncio.Future()

    def runner() -> None:
        try:
            asyncio.run(serve_forever())
        except Exception as exc:
            log.warning("WebSocket bridge stopped: %s", exc)

    threading.Thread(target=runner, name="ws-compat", daemon=True).start()
    return True
