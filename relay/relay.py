#!/usr/bin/env python3
"""
VIO telemetry relay (runs on home-server, listens on 127.0.0.1 only).

Drones push the exact packets their VIO runner serves on UDP 9100 (JSON telemetry and
"IMG1"+jpeg frames) as WebSocket binary messages to   /ingest/<drone>
Monitors anywhere receive them from                     /view/<drone>
Both reach this port only through an SSH local forward over the Cloudflare tunnel
(the server's SSH over a Cloudflare tunnel), with keys restricted to that one port forward.

Slow viewers never hold up the drone: each viewer has a small queue and the oldest
packets are dropped (telemetry is a stream of states, not a log).

    ~/vio_relay/.venv/bin/python relay.py [--port 8765]
"""
import argparse
import asyncio
import json
import logging
import time

import websockets

log = logging.getLogger("relay")
viewers = {}   # drone -> set of queues
last = {}      # drone -> (last telemetry json, time)


async def handler(ws):
    path = ws.request.path if hasattr(ws, "request") else ws.path
    parts = [p for p in path.split("?")[0].split("/") if p]
    if len(parts) != 2 or parts[0] not in ("ingest", "view"):
        await ws.close(code=4004, reason="use /ingest/<drone> or /view/<drone>")
        return
    role, drone = parts
    peer = ws.remote_address
    if role == "ingest":
        log.info("drone %s connected from %s", drone, peer)
        n = 0
        try:
            async for msg in ws:
                n += 1
                if isinstance(msg, str):
                    msg = msg.encode()
                if not msg.startswith(b"IMG1"):
                    last[drone] = (msg, time.time())
                for q in list(viewers.get(drone, ())):
                    if q.full():
                        try:
                            q.get_nowait()
                        except asyncio.QueueEmpty:
                            pass
                    q.put_nowait(msg)
        except websockets.ConnectionClosed:
            pass
        log.info("drone %s disconnected after %d packets", drone, n)
        return
    # viewer
    q = asyncio.Queue(maxsize=20)
    viewers.setdefault(drone, set()).add(q)
    log.info("viewer for %s connected from %s (%d viewers)", drone, peer, len(viewers[drone]))
    if drone in last:
        q.put_nowait(last[drone][0])
    try:
        while True:
            msg = await q.get()
            await ws.send(msg)
    except websockets.ConnectionClosed:
        pass
    finally:
        viewers[drone].discard(q)
        log.info("viewer for %s gone (%d left)", drone, len(viewers[drone]))


async def main(port):
    async with websockets.serve(handler, "127.0.0.1", port, max_size=2 ** 20, ping_interval=20, ping_timeout=20):
        log.info("relay on 127.0.0.1:%d", port)
        await asyncio.Future()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8765)
    a = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(message)s")
    asyncio.run(main(a.port))
