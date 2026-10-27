"""
Optional WebSocket server that speaks the original Adeept protocol on
port 8888, so the stock PyQt desktop client (Client/GUI.py) and anything
else you built against it still work.

Rewritten for the modern `websockets` API: the old code called
`websockets.serve(handler, host, port)` with a two-argument handler and
`asyncio.get_event_loop().run_forever()`, both of which were removed in
websockets 14 and Python 3.12 respectively. That is one of the reasons the
original refuses to start on Trixie.

Set WS_COMPAT_ENABLED = False in config.py if you only use the browser.
"""

from __future__ import annotations

import asyncio
import json
import logging
import threading

from . import config
from .robot import robot

log = logging.getLogger(__name__)

try:
    import websockets
except ImportError:  # pragma: no cover
    websockets = None


async def _handler(connection) -> None:
    machine = robot()
    authorised = not (config.WS_COMPAT_PASSWORD or config.WS_COMPAT_USER)

    async for raw in connection:
        if not authorised:
            credentials = str(raw).split(":")
            if (len(credentials) >= 2
                    and credentials[0] == config.WS_COMPAT_USER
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

        result = machine.execute(payload)
        response = {
            "status": result.get("status", "ok"),
            "title": result.get("title", ""),
            "data": result.get("data"),
        }
        await connection.send(json.dumps(response))


async def _main() -> None:
    serve = getattr(websockets, "serve", None)
    try:  # websockets >= 14 keeps the modern implementation here
        from websockets.asyncio.server import serve as modern_serve
        serve = modern_serve
    except ImportError:
        pass
    async with serve(_handler, "0.0.0.0", config.WS_COMPAT_PORT):
        log.info("legacy WebSocket bridge on :%s", config.WS_COMPAT_PORT)
        await asyncio.Future()


def start_in_background() -> bool:
    if not config.WS_COMPAT_ENABLED:
        return False
    if websockets is None:
        log.info("websockets not installed; legacy bridge disabled")
        return False

    def runner() -> None:
        try:
            asyncio.run(_main())
        except Exception as exc:
            log.warning("WebSocket bridge stopped: %s", exc)

    threading.Thread(target=runner, name="ws-compat", daemon=True).start()
    return True
