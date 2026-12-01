#!/usr/bin/env python3
"""
VIO telemetry uplink: forwards what a VIO runner serves on UDP 9100 (run_realsense_live on a
drone, run_live.sh / run_sim_live on the laptop) to the relay on home-server, so that
vio_monitor.py can watch from anywhere (--relay).

  runner --UDP 9100--> uplink --ssh -L over Cloudflare--> home-server relay (127.0.0.1:8765)
                                                              |
                                  vio_monitor.py --relay <-----+   (Linux / Windows)

The SSH local forward is started and kept alive by this program.  It needs `ssh`,
`cloudflared` and a key that home-server accepts for the port forward only.
Images are throttled (--img-hz, default 2) to spare a 4G link.

    python3 uplink.py --name drone2 --key ~/.ssh/vio_relay_ed25519 --ssh user@relay-host [--img-hz 2]
"""
import argparse
import asyncio
import os
import socket
import subprocess
import time

import websockets

SSH_TARGET = os.environ.get("VIO_RELAY_SSH", "")  # user@host of the relay server, or --ssh


def start_tunnel(key, local_port, target):
    cmd = ["ssh", "-N", "-L", "%d:127.0.0.1:8765" % local_port, "-i", os.path.expanduser(key),
           "-o", "ProxyCommand=cloudflared access ssh --hostname %h", "-o", "ExitOnForwardFailure=yes",
           "-o", "ServerAliveInterval=15", "-o", "ServerAliveCountMax=3", "-o", "StrictHostKeyChecking=accept-new",
           "-o", "BatchMode=yes", target]
    return subprocess.Popen(cmd, stdin=subprocess.DEVNULL)


async def run(a):
    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp.setblocking(False)
    loop = asyncio.get_running_loop()
    tunnel = None
    last_img = 0.0
    while True:
        if a.key and (tunnel is None or tunnel.poll() is not None):
            tunnel = start_tunnel(a.key, a.local_port, a.ssh)
            await asyncio.sleep(4)
        url = "ws://127.0.0.1:%d/ingest/%s" % (a.local_port, a.name)
        try:
            async with websockets.connect(url, max_size=2 ** 20, ping_interval=20) as ws:
                print("[uplink]: connected to the relay as %s" % a.name, flush=True)
                t_hello = 0.0
                n = 0
                while True:
                    now = time.time()
                    if now - t_hello > 1.0:  # the runner serves whoever said hello in the last 5 s
                        udp.sendto(b"HELLO", (a.runner_host, a.runner_port))
                        t_hello = now
                    try:
                        data = await asyncio.wait_for(loop.sock_recv(udp, 70000), timeout=1.0)
                    except asyncio.TimeoutError:
                        continue
                    if data[:4] == b"IMG1":
                        if now - last_img < 1.0 / a.img_hz:
                            continue
                        last_img = now
                    await ws.send(data)
                    n += 1
                    if n % 600 == 0:
                        print("[uplink]: %d packets sent" % n, flush=True)
        except (OSError, websockets.WebSocketException) as e:
            print("[uplink]: relay not reachable (%s), retrying in 5 s" % e, flush=True)
            await asyncio.sleep(5)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()  # noqa
    ap.add_argument("--name", required=True, help="drone name the monitors ask for, e.g. drone2")
    ap.add_argument("--key", default="", help="SSH key for home-server ('' = tunnel already up)")
    ap.add_argument("--ssh", default=SSH_TARGET, help="user@host of the relay server (or $VIO_RELAY_SSH)")
    ap.add_argument("--local-port", type=int, default=18766)
    ap.add_argument("--runner-host", default="127.0.0.1")
    ap.add_argument("--runner-port", type=int, default=9100)
    ap.add_argument("--img-hz", type=float, default=2.0)
    args = ap.parse_args()
    if args.key and not args.ssh:
        ap.error("--ssh user@host (or $VIO_RELAY_SSH) is needed with --key")
    asyncio.run(run(args))
