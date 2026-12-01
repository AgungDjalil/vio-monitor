# vio-monitor

Live monitor for the ROS-free OpenVINS VIO running on the drones (Raspberry Pi 5 +
RealSense D455): position, velocity, feature tracks, camera image and a "stable / not
stable" verdict. Works on Linux and Windows.

| file | what |
|---|---|
| `vio_monitor.py` | the monitor (PyQt5 + matplotlib) |
| `vio-record` | Linux: start/stop/pull recordings on the drones over the LAN |
| `relay/` | internet relay: `relay.py` (server), `uplink.py` (drone side) - see `relay/README.md` |
| `windows/` | `install_windows.ps1` (one-time setup), `VIO Monitor.bat` (start) |

## Same WiFi as the drones (normal use)

    python vio_monitor.py --host 192.168.0.12      # drone 2 (drone 1: 192.168.0.11)

The runner on the drone serves UDP 9100; any datagram subscribes for 5 s.

## Windows (same WiFi)

1. `git clone https://github.com/AgungDjalil/vio-monitor.git` (later: `git pull` in the clone)
2. PowerShell in the clone: `powershell -ExecutionPolicy Bypass -File windows\install_windows.ps1`
   (Python, PyQt5/matplotlib/numpy, a firewall rule "VIO Monitor (UDP in)" for python on
   Private networks; set the WiFi to "Private" in Windows).
3. Double-click `windows\VIO Monitor.bat` (drone 2), or `"VIO Monitor.bat" 1` for drone 1.

The Start/Stop/Log buttons use `ssh truf@<drone>`: they work once the PC's key
(`%USERPROFILE%\.ssh\id_ed25519.pub`, printed by the installer) is on the drones.

## Over the internet (relay, currently not deployed)

    python vio_monitor.py --relay drone2 --relay-key ~/.ssh/vio_relay_ed25519

Needs the relay in `relay/` running on a server, `ssh`, `cloudflared`, and the server address
in `relay_host.txt` (not in this repository). The relay was set up and removed again on
2026-12-01.
