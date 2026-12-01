# VIO monitor over the internet (through home-server)

    VIO runner --UDP 9100--> uplink.py --ssh -L / Cloudflare--> home-server relay.py (127.0.0.1:8765)
                                                                          |
                                     vio_monitor.py --relay drone2 <------+  (Linux or Windows)

No port is opened anywhere: the drone and the viewers both reach the relay through
`ssh -L` over the existing Cloudflare tunnel (user@host in `relay_host.txt`, not in this repository).
The packets are exactly those of UDP 9100 (JSON telemetry 10 Hz, "IMG1"+jpeg); the uplink
limits images to `--img-hz` (default 2) for 4G.

| where | what |
|---|---|
| home-server `~/vio_relay/` | `relay.py` (websockets 13.1 in `.venv`), `run.sh`; crontab `@reboot` + every minute (flock, starts it if not running); log `relay.log` |
| drone / laptop | `uplink.py --name drone2 --key ~/.ssh/vio_relay_ed25519 --ssh USER@HOST` (needs `python3-websockets`, `ssh`, `cloudflared`) |
| viewer | `vio_monitor.py --relay drone2 --relay-key KEY` (standard library WebSocket client, nothing extra to install) |
| Windows | `windows/install_windows.ps1`, `windows/VIO Monitor.bat` |

Keys of drones and viewers go into home-server `~/.ssh/authorized_keys` restricted to the relay:

    restrict,port-forwarding,permitopen="127.0.0.1:8765" ssh-ed25519 AAAA... vio-monitor@PC

Tested 2026-12-01 laptop -> home-server -> laptop: 10 telemetry/s, 2 images/s, 48 ms median.
In relay mode the monitor's drone service buttons (systemctl over SSH) are disabled.
