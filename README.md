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

## Same network as the drone

    python vio_monitor.py --host 192.168.0.12

The runner on the drone serves UDP 9100; any datagram subscribes for 5 s.

## Over the internet (through the relay server)

    python vio_monitor.py --relay drone2 --relay-key ~/.ssh/vio_relay_ed25519

Needs `ssh`, `cloudflared` and a key the relay server accepts for the relay port only.
The server address (user@host) is read from `relay_host.txt` next to `vio_monitor.py`
(not in this repository), or `$VIO_RELAY_SSH`, or `--relay-ssh`.

## Windows

1. `git clone https://github.com/AgungDjalil/vio-monitor.git`
2. PowerShell in the clone: `powershell -ExecutionPolicy Bypass -File windows\install_windows.ps1`
   (installs Python, cloudflared, PyQt5/matplotlib/numpy, creates the SSH key, asks for the
   relay server address). Send the printed public key line to the relay administrator.
3. Double-click `windows\VIO Monitor.bat` (default drone2; `"VIO Monitor.bat" drone1` for drone 1).
