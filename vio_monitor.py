#!/usr/bin/env python3
"""
VIO Monitor - ground-station viewer for the drone's live OpenVINS (no ROS).

The drone runs the vio.service systemd unit (~/VIO/vio_daemon.sh -> run_realsense.sh),
whose run_realsense_live listens on UDP 9100. The buttons drive that unit over SSH.
This window sends it a "HELLO" every second and receives:
  - a JSON status packet at 10 Hz (pose, covariance, features, rates, biases)
  - a JPEG of the feature tracks at 4 Hz ("IMG1" + jpeg)

The banner at the top answers one question: is the VIO stable right now?
Each check below it shows green / yellow / red with the reason.

    python3 vio_monitor.py [--host 192.168.0.12] [--port 9100] [--user truf]
"""

import argparse
import base64
import json
import math
import os
import queue
import socket
import struct
import subprocess
import sys
import threading
import time
from collections import deque

import numpy as np
from PyQt5 import QtCore, QtGui, QtNetwork, QtWidgets
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg
from matplotlib.figure import Figure

OK, WARN, BAD = 0, 1, 2
COLORS = {OK: "#1b9e4b", WARN: "#d79b00", BAD: "#d1342f"}
STABLE_HOLD_S = 3.0  # every check must stay green this long before "STABIL"
HISTORY_S = 120.0


def check_list(tel, jump_until, now):
    """Return [(name, level, value_text, reason)] for one telemetry packet."""
    out = []
    period_hz = min(tel.get("cam_fps", 30), tel.get("track_hz", 30))
    fps = tel.get("fps_fed", 0.0)
    lvl = OK if fps >= 0.8 * period_hz else WARN if fps >= 0.5 * period_hz else BAD
    out.append(("Kamera ke filter", lvl, f"{fps:.1f} / {period_hz:.0f} fps", "frame kamera kurang"))

    ms = tel.get("ms_frame", 0.0)
    budget = 1000.0 / max(period_hz, 1)
    lvl = OK if ms < 0.5 * budget else WARN if ms < budget else BAD
    out.append(("Beban filter", lvl, f"{ms:.1f} ms/frame", "Pi tidak kuat real-time"))

    imu = tel.get("imu_hz", 0.0)
    lvl = OK if imu > 150 else WARN if imu > 80 else BAD
    out.append(("IMU", lvl, f"{imu:.0f} Hz", "data IMU kurang"))

    nf = tel.get("n_feat", 0)
    lvl = OK if nf >= 40 else WARN if nf >= 20 else BAD
    if tel.get("status") == "static" and lvl == BAD:
        lvl = WARN  # held by ZUPT, but will not survive moving off like this
    out.append(("Fitur di gambar", lvl, f"{nf} titik", "fitur sedikit (gelap/polos/blur/tertutup)"))

    if "fc_link" in tel:
        armed = tel.get("armed", -1) == 1
        if tel["fc_link"]:
            out.append(("Link FC (MAVLink)", OK, "terhubung" + (", ARMED" if armed else ""), ""))
        else:
            out.append(("Link FC (MAVLink)", WARN, "tidak ada", "tidak ada link FC: x/y tanpa skala tinggi"))
    m = tel.get("mount")
    if m:  # camera IMU vs the FC's own IMU: is the frame sent to the FC right?
        st, cal = m.get("status"), m.get("calibrated") == 1
        ang = m.get("angle", -999)
        val = (f"beda {ang:.1f}°" if ang > -900 else "") + (" (terkalibrasi)" if cal else "")
        if st == "ok":
            out.append(("Frame kamera vs FC", OK, val or "OK", ""))
        elif st == "warn":
            out.append(("Frame kamera vs FC", WARN, val, m.get("why", "")))
        elif st == "fail":
            out.append(("Frame kamera vs FC", BAD, val or "SALAH", m.get("why", "frame salah")))
        elif cal:
            out.append(("Frame kamera vs FC", OK, "terkalibrasi, cek live menunggu gerakan", ""))
        else:
            out.append(("Frame kamera vs FC", WARN, "belum dicek", m.get("why", "putar drone untuk cek frame")))

    if "gt_err_xy" in tel:  # simulation (run_sim_live): the real error against Gazebo's truth
        e = tel["gt_err_xy"]
        lvl = OK if e < 1.0 else WARN if e < 3.0 else BAD
        out.append(("Error x/y vs ground truth (sim)", lvl, f"{e:.2f} m", "melenceng dari posisi sebenarnya"))

    status = tel.get("status")
    if status == "init":
        return out

    # Velocity, not position, uncertainty: position sigma grows on its own while the
    # drone stands still (zero-velocity updates only bound the velocity), so it says
    # little about whether the estimate is healthy right now.
    v_std = max(tel.get("v_std", [0, 0, 0])[:2])
    lvl = OK if v_std < 0.10 else WARN if v_std < 0.30 else BAD
    out.append(("Ketidakpastian kecepatan x/y", lvl, f"σ {v_std*100:.1f} cm/s", "kecepatan x/y tidak yakin"))

    o_std = max(tel.get("ori_std_deg", [0, 0, 0])[:2])
    lvl = OK if o_std < 2.0 else WARN if o_std < 5.0 else BAD
    out.append(("Ketidakpastian roll/pitch", lvl, f"σ {o_std:.2f}°", "orientasi tidak yakin"))

    moving = np.linalg.norm(tel.get("v", [0, 0, 0])) > 0.15
    if status == "tracking" and moving:  # features actually used by the last visual update
        n = tel.get("n_msckf", 0) + tel.get("n_slam", 0)
        lvl = OK if n >= 15 else WARN if n >= 5 else BAD
        out.append(("Fitur dipakai update", lvl, f"{tel.get('n_msckf', 0)} msckf + {tel.get('n_slam', 0)} slam",
                    "update visual lemah"))

    v = np.linalg.norm(tel.get("v", [0, 0, 0]))
    lvl = OK if v < 8.0 else WARN if v < 15.0 else BAD
    out.append(("Kecepatan", lvl, f"{v:.2f} m/s", "kecepatan tidak wajar (divergen)"))

    ba = np.linalg.norm(tel.get("ba", [0, 0, 0]))
    lvl = OK if ba < 1.0 else WARN if ba < 2.0 else BAD
    out.append(("Bias accel", lvl, f"{ba:.2f} m/s²", "bias accel besar"))

    lvl = BAD if now < jump_until else OK
    out.append(("Lompatan posisi", lvl, "ada" if lvl else "tidak ada", "posisi melompat"))
    return out


def relay_ssh_target(cli_value=""):
    """user@host of the relay server's SSH (kept out of the repository): --relay-ssh, else
    $VIO_RELAY_SSH, else the first line of relay_host.txt next to this script."""
    if cli_value:
        return cli_value
    if os.environ.get("VIO_RELAY_SSH"):
        return os.environ["VIO_RELAY_SSH"]
    p = os.path.join(os.path.dirname(os.path.abspath(__file__)), "relay_host.txt")
    if os.path.exists(p):
        line = open(p).read().strip().splitlines()
        if line:
            return line[0].strip()
    raise SystemExit("relay server unknown: put user@host in %s, or set VIO_RELAY_SSH / --relay-ssh" % p)


def ws_packets(host, port, path, stop):
    """Minimal WebSocket client (standard library only, so Windows needs nothing extra):
    yields the binary/text messages of ws://host:port/path until `stop` is set."""
    s = socket.create_connection((host, port), timeout=10)
    key = base64.b64encode(os.urandom(16)).decode()
    s.sendall(("GET %s HTTP/1.1\r\nHost: %s:%d\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
               "Sec-WebSocket-Key: %s\r\nSec-WebSocket-Version: 13\r\n\r\n" % (path, host, port, key)).encode())
    hdr = b""
    while b"\r\n\r\n" not in hdr:
        chunk = s.recv(1024)
        if not chunk:
            raise ConnectionError("relay closed during the handshake")
        hdr += chunk
    head, rest = hdr.split(b"\r\n\r\n", 1)
    if b" 101 " not in head.split(b"\r\n")[0]:
        raise ConnectionError("relay refused: %s" % head.split(b"\r\n")[0].decode(errors="replace"))
    buf = bytearray(rest)
    s.settimeout(1.0)

    def need(n):
        while len(buf) < n:
            if stop.is_set():
                raise ConnectionError("stopped")
            try:
                chunk = s.recv(65536)
            except socket.timeout:
                continue
            if not chunk:
                raise ConnectionError("relay closed the connection")
            buf.extend(chunk)
        out = bytes(buf[:n])
        del buf[:n]
        return out

    msg = bytearray()
    while not stop.is_set():
        b0, b1 = need(2)
        op, ln = b0 & 0x0F, b1 & 0x7F
        if ln == 126:
            ln = struct.unpack(">H", need(2))[0]
        elif ln == 127:
            ln = struct.unpack(">Q", need(8))[0]
        mask = need(4) if b1 & 0x80 else None
        data = need(ln)
        if mask:
            data = bytes(c ^ mask[i % 4] for i, c in enumerate(data))
        if op == 8:
            return
        if op == 9:  # ping -> pong (client frames must be masked)
            m = os.urandom(4)
            s.sendall(bytes([0x8A, 0x80 | len(data)]) + m + bytes(c ^ m[i % 4] for i, c in enumerate(data)))
            continue
        if op in (0, 1, 2):
            msg.extend(data)
            if b0 & 0x80:
                yield bytes(msg)
                msg = bytearray()


class Monitor(QtWidgets.QMainWindow):
    def __init__(self, args):
        super().__init__()
        self.args = args
        self.setWindowTitle(f"VIO Monitor - {args.relay} via home-server" if args.relay else f"VIO Monitor - drone {args.host}")
        self.resize(1400, 900)

        self.last_tel = None
        self.last_rx = 0.0
        self.last_dropped = None
        self.drop_until = 0.0
        self.jump_until = 0.0
        self.all_ok_since = None
        self.hist = deque()  # (wall_local, x, y, z, p_std, n_tracks)
        self.gt_hist = deque()  # (wall_local, x, y) simulation ground truth in the VIO frame
        # Drone: what the FC gets (odometry frame L: NED, or FRD at the start heading when the FC
        # has no heading yet).
        self.nav = deque()   # (wall_local, xL, yL, zL, yawL_deg)
        self.nav_frame = None
        self.t0 = time.time()

        # ---------------------------------------------------------------- network
        self.relay_q = queue.Queue(maxsize=50)
        self.relay_stop = threading.Event()
        self.tunnel = None
        if args.relay:
            self.relay_ssh = relay_ssh_target(args.relay_ssh) if args.relay_key else ""
            # Over the internet: home-server's relay, through an SSH forward over Cloudflare.
            threading.Thread(target=self.relay_loop, daemon=True).start()
            self.relay_timer = QtCore.QTimer(self, interval=30, timeout=self.drain_relay)
            self.relay_timer.start()
        else:
            self.sock = QtNetwork.QUdpSocket(self)
            self.sock.bind(QtNetwork.QHostAddress.AnyIPv4, 0)
            self.sock.readyRead.connect(self.on_ready)
            self.hello_timer = QtCore.QTimer(self, interval=1000, timeout=self.send_hello)
            self.hello_timer.start()
            self.send_hello()

        # --------------------------------------------------------------------- UI
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        root = QtWidgets.QVBoxLayout(central)

        top = QtWidgets.QHBoxLayout()
        self.banner = QtWidgets.QLabel("MENUNGGU DATA")
        self.banner.setAlignment(QtCore.Qt.AlignCenter)
        self.banner.setMinimumHeight(70)
        f = self.banner.font()
        f.setPointSize(22)
        f.setBold(True)
        self.banner.setFont(f)
        self.banner.setWordWrap(True)
        top.addWidget(self.banner, 1)
        btns = QtWidgets.QVBoxLayout()
        self.btn_start = QtWidgets.QPushButton("▶ Start VIO")
        self.btn_stop = QtWidgets.QPushButton("■ Stop VIO")
        self.btn_reset = QtWidgets.QPushButton("⟳ Restart VIO")
        self.btn_log = QtWidgets.QPushButton("📄 Lihat log drone")
        if args.sim or args.relay:  # these drive vio.service on a drone over SSH (LAN only)
            for b in (self.btn_start, self.btn_stop, self.btn_reset, self.btn_log):
                b.setEnabled(False)
                b.setToolTip("simulasi: dikendalikan oleh run_mission.sh (Ctrl-C untuk berhenti)" if args.sim
                             else "lewat internet (relay): tombol layanan hanya dari jaringan drone")
            if args.sim:
                self.setWindowTitle("VIO Monitor - SIMULASI (Gazebo)")
        self.btn_clear = QtWidgets.QPushButton("Bersihkan plot")
        for b in (self.btn_start, self.btn_stop, self.btn_reset, self.btn_log, self.btn_clear):
            b.setMinimumWidth(150)
            btns.addWidget(b)
        self.btn_start.clicked.connect(lambda: self.remote("start"))
        self.btn_stop.clicked.connect(lambda: self.remote("stop"))
        self.btn_reset.clicked.connect(lambda: self.remote("restart"))
        self.btn_log.clicked.connect(lambda: self.remote("log"))
        self.btn_clear.clicked.connect(self.clear_history)
        top.addLayout(btns)
        root.addLayout(top)

        mid = QtWidgets.QHBoxLayout()
        self.image = QtWidgets.QLabel("gambar kamera\n(belum ada)")
        self.image.setAlignment(QtCore.Qt.AlignCenter)
        self.image.setMinimumSize(640, 480)
        self.image.setStyleSheet("background:#111; color:#aaa;")
        mid.addWidget(self.image, 3)

        right = QtWidgets.QVBoxLayout()
        self.info = QtWidgets.QLabel()
        self.info.setTextFormat(QtCore.Qt.RichText)
        self.info.setAlignment(QtCore.Qt.AlignTop | QtCore.Qt.AlignLeft)
        mono = QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.FixedFont)
        mono.setPointSize(11)
        self.info.setFont(mono)
        right.addWidget(self.info)
        self.checks = QtWidgets.QLabel()
        self.checks.setTextFormat(QtCore.Qt.RichText)
        self.checks.setAlignment(QtCore.Qt.AlignTop | QtCore.Qt.AlignLeft)
        cf = self.checks.font()
        cf.setPointSize(11)
        self.checks.setFont(cf)
        right.addWidget(self.checks, 1)
        self.log = QtWidgets.QPlainTextEdit(readOnly=True)
        self.log.setMaximumHeight(170)
        self.log.setFont(mono)
        right.addWidget(self.log)
        mid.addLayout(right, 2)
        root.addLayout(mid, 3)

        self.fig = Figure(figsize=(15, 3.2), tight_layout=True)
        self.canvas = FigureCanvasQTAgg(self.fig)
        self.ax_xy = self.fig.add_subplot(1, 4, 1)
        self.ax_z = self.fig.add_subplot(1, 4, 2)
        self.ax_h = self.fig.add_subplot(1, 4, 3)
        self.ax_q = self.fig.add_subplot(1, 4, 4)
        self.ax_q2 = self.ax_q.twinx()
        root.addWidget(self.canvas, 2)

        self.ui_timer = QtCore.QTimer(self, interval=200, timeout=self.refresh)
        self.ui_timer.start()
        self.proc = None
        self.say(f"menghubungi {args.host}:{args.port} ... (VIO jalan otomatis di drone: vio.service)")

    # ------------------------------------------------------------------ network
    def send_hello(self):
        self.sock.writeDatagram(b"HELLO", QtNetwork.QHostAddress(self.args.host), self.args.port)

    def relay_loop(self):
        """Background thread: keep the SSH forward and the WebSocket to the relay up."""
        while not self.relay_stop.is_set():
            if self.args.relay_key and (self.tunnel is None or self.tunnel.poll() is not None):
                cmd = ["ssh", "-N", "-L", "%d:127.0.0.1:8765" % self.args.relay_port, "-i", os.path.expanduser(self.args.relay_key),
                       "-o", "ProxyCommand=cloudflared access ssh --hostname %h", "-o", "ExitOnForwardFailure=yes",
                       "-o", "ServerAliveInterval=15", "-o", "StrictHostKeyChecking=accept-new", "-o", "BatchMode=yes", self.relay_ssh]
                try:
                    flags = subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0
                    self.tunnel = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, creationflags=flags)
                except OSError as e:
                    self.relay_q.put(("log", "ssh tidak bisa dijalankan: %s" % e))
                    time.sleep(5)
                    continue
                self.relay_q.put(("log", "membuka tunnel ke home-server ..."))
                time.sleep(5)
            try:
                self.relay_q.put(("log", "terhubung ke relay, menunggu data %s" % self.args.relay))
                for pkt in ws_packets("127.0.0.1", self.args.relay_port, "/view/%s" % self.args.relay, self.relay_stop):
                    try:
                        self.relay_q.put_nowait(("pkt", pkt))
                    except queue.Full:
                        pass
            except (OSError, ConnectionError) as e:
                self.relay_q.put(("log", "relay: %s - coba lagi" % e))
            time.sleep(3)

    def drain_relay(self):
        while True:
            try:
                kind, item = self.relay_q.get_nowait()
            except queue.Empty:
                return
            if kind == "log":
                self.say(item)
            else:
                self.handle_packet(item)

    def closeEvent(self, ev):
        self.relay_stop.set()
        if self.tunnel is not None and self.tunnel.poll() is None:
            self.tunnel.terminate()
        super().closeEvent(ev)

    def on_ready(self):
        while self.sock.hasPendingDatagrams():
            data, _, _ = self.sock.readDatagram(self.sock.pendingDatagramSize())
            self.handle_packet(bytes(data))

    def handle_packet(self, data):
        """One packet from the runner (UDP) or the relay: an "IMG1"+jpeg frame or JSON telemetry."""
        if data[:4] == b"IMG1":
            img = QtGui.QImage.fromData(data[4:], "JPG")
            if not img.isNull():
                pm = QtGui.QPixmap.fromImage(img).scaled(
                    self.image.size(), QtCore.Qt.KeepAspectRatio, QtCore.Qt.SmoothTransformation)
                self.image.setPixmap(pm)
            return
        try:
            tel = json.loads(data.decode())
        except ValueError:
            return
        self.on_tel(tel)

    def on_tel(self, tel):
        now = time.time()
        prev = self.last_tel
        if prev and prev.get("wall", 0) > tel.get("wall", 0) + 1:  # runner restarted
            self.clear_history()
            prev = None
        if prev and "p" in prev and "p" in tel:
            dt = max(tel["wall"] - prev["wall"], 1e-3)
            dp = np.linalg.norm(np.subtract(tel["p"], prev["p"]))
            if dp > 1.0 and dp / dt > 20.0:
                self.jump_until = now + 3.0
                self.say(f"lompatan posisi {dp:.2f} m dalam {dt*1000:.0f} ms")
        d = tel.get("dropped", 0)
        if self.last_dropped is not None and d > self.last_dropped:
            self.drop_until = now + 2.0
        self.last_dropped = d
        self.last_tel = tel
        self.last_rx = now
        if "p" in tel:
            self.hist.append((now - self.t0, *tel["p"], max(tel["p_std"]), tel.get("n_feat", 0)))
            while self.hist and self.hist[-1][0] - self.hist[0][0] > self.args.history:
                self.hist.popleft()
        if "pL" in tel:
            if tel.get("odom_frame") != self.nav_frame:  # (re-)aligned: start the plots again
                self.nav.clear()
                self.nav_frame = tel.get("odom_frame")
            self.nav.append((now - self.t0, *tel["pL"], tel.get("yawL", float("nan"))))
            while self.nav and self.nav[-1][0] - self.nav[0][0] > self.args.history:
                self.nav.popleft()
        if "gt_xy" in tel:  # simulation: ground truth drawn in the VIO's own frame
            self.gt_hist.append((now - self.t0, *tel["gt_xy"]))
            while self.gt_hist and self.gt_hist[-1][0] - self.gt_hist[0][0] > self.args.history:
                self.gt_hist.popleft()

    # --------------------------------------------------------------- remote ctl
    def remote(self, what):
        """Drive the vio.service systemd unit on the drone over SSH."""
        h = f"{self.args.user}@{self.args.host}"
        state = "echo \"service: $(systemctl is-active vio)\""
        cmd = {
            "start": f"sudo -n systemctl start vio && sleep 8; {state}",
            "stop": f"sudo -n systemctl stop vio; {state}",
            "restart": f"sudo -n systemctl restart vio && sleep 8; {state}",
            "log": "journalctl -u vio -n 25 --no-pager -o cat",
        }[what]
        if self.proc and self.proc.state() != QtCore.QProcess.NotRunning:
            self.say("perintah sebelumnya masih berjalan ...")
            return
        self.say(f"{what} vio.service di {h} ...")
        self.proc = QtCore.QProcess(self)
        self.proc.setProcessChannelMode(QtCore.QProcess.MergedChannels)
        self.proc.readyRead.connect(lambda: self.say(
            bytes(self.proc.readAll()).decode(errors="replace").strip(), filt=True))
        self.proc.start("ssh", ["-o", "BatchMode=yes", "-o", "ConnectTimeout=5", h, cmd])
        if what in ("start", "restart"):
            self.clear_history()

    def say(self, text, filt=False):
        for line in text.splitlines():
            if filt and ("setlocale" in line or not line.strip()):
                continue
            self.log.appendPlainText(time.strftime("%H:%M:%S ") + line)

    def clear_history(self):
        self.hist.clear()
        self.gt_hist.clear()
        self.nav.clear()
        self.nav_frame = None
        self.all_ok_since = None
        self.jump_until = 0.0

    # ----------------------------------------------------------------------- UI
    def set_banner(self, level, text):
        self.banner.setText(text)
        self.banner.setStyleSheet(f"background:{COLORS[level]}; color:white; border-radius:8px; padding:6px;")

    def refresh(self):
        now = time.time()
        tel = self.last_tel
        if tel is None or now - self.last_rx > 1.5:
            self.set_banner(BAD, "TIDAK ADA DATA DARI DRONE\ncek kamera/jaringan, lihat log, atau tekan ▶ Start VIO")
            self.all_ok_since = None
            self.info.setText(f"drone: {self.args.host}:{self.args.port}<br>data terakhir: "
                              + ("-" if tel is None else f"{now - self.last_rx:.0f} s lalu"))
            self.checks.setText("")
            return

        checks = check_list(tel, self.jump_until, now)
        if now < self.drop_until:
            checks.append(("Frame terbuang", WARN, f"{tel.get('dropped', 0)} total", "filter tertinggal"))
        worst = max([c[1] for c in checks], default=OK)
        status = tel.get("status")

        mount = tel.get("mount") or {}
        if mount.get("status") == "fail":  # wins over everything: the FC must not get this frame
            self.all_ok_since = None
            self.set_banner(BAD, "FRAME KAMERA vs FC SALAH - odometri ditolak (quality -1)\n" + mount.get("why", ""))
        elif status == "init":
            self.all_ok_since = None
            self.set_banner(WARN, "INISIALISASI - diamkan drone ±3 detik")
        elif worst == BAD:
            self.all_ok_since = None
            self.set_banner(BAD, "TIDAK STABIL: " + ", ".join(c[3] for c in checks if c[1] == BAD))
        elif worst == WARN:
            self.all_ok_since = None
            self.set_banner(WARN, "KURANG STABIL: " + ", ".join(c[3] for c in checks if c[1] == WARN))
        else:
            if self.all_ok_since is None:
                self.all_ok_since = now
            held = now - self.all_ok_since
            if held >= STABLE_HOLD_S:
                mode = "diam (ZUPT)" if status == "static" else "tracking"
                self.set_banner(OK, f"STABIL  ·  {mode}  ·  {held:.0f} s")
            else:
                self.set_banner(WARN, f"menstabilkan ... {held:.1f} / {STABLE_HOLD_S:.0f} s")

        st_txt = {"init": "inisialisasi", "static": "diam (ZUPT)", "tracking": "tracking"}.get(status, status)
        lines = [f"<b>status</b>   {st_txt}  ({tel.get('mode')})"]
        if "p" in tel:
            p, v = tel["p"], tel["v"]
            ps = tel["p_std"]
            lines += [
                f"<b>sejak init</b> {tel.get('since_init', 0):.0f} s",
                f"<b>posisi</b>   x {p[0]:+8.3f}  y {p[1]:+8.3f}  z {p[2]:+8.3f} m",
                f"<b>σ posisi</b> x {ps[0]*100:6.1f}  y {ps[1]*100:6.1f}  z {ps[2]*100:6.1f} cm",
                f"<b>kecepatan</b> {np.linalg.norm(v):.2f} m/s",
                f"<b>bias gyro</b> {np.linalg.norm(tel['bg']):.4f} rad/s   <b>accel</b> {np.linalg.norm(tel['ba']):.3f} m/s²",
                f"<b>dt cam-imu</b> {tel.get('dt_cam_imu_ms', 0):+.2f} ms",
            ]
        if "pL" in tel:
            pl = tel["pL"]
            fr = {"ned": "NED (utara/timur, heading FC)", "heading": "FRD hidung saat start (FC belum punya heading)"}.get(
                tel.get("odom_frame"), tel.get("odom_frame"))
            lines += [f"<b>ke FC</b>    {fr}",
                      f"<b>posisi FC</b> x {pl[0]:+8.2f}  y {pl[1]:+8.2f} m   heading {tel.get('yawL', float('nan')):+6.1f}°"]
        if "fc_link" in tel:
            h = tel.get("height")
            hsrc = "rangefinder" if tel.get("height_rng") else "FC (baro)"
            htxt = f"{h:.2f} m ({hsrc})" if h is not None else "-"
            lines.append(f"<b>FC</b>       {'terhubung' if tel['fc_link'] else 'TIDAK ADA'}, "
                         f"{'ARMED' if tel.get('armed') == 1 else 'disarmed'}, tinggi {htxt}")
            lines.append(f"<b>aid x/y</b>  flow {tel.get('flow_used', 0)} dipakai / {tel.get('flow_rej', 0)} ditolak"
                         f" ({tel.get('flow_why', '')}), ZUPT {'boleh' if tel.get('zupt_ok') else 'mati (terbang)'}"
                         f", odometry {tel.get('odom_sent', 0)}")
        if tel.get("sim"):
            gte = tel.get("gt_err_xy")
            lines.append(f"<b>SIMULASI</b> tinggi sebenarnya {tel.get('gt_h', float('nan')):.1f} m, error x/y vs ground truth "
                         + (f"<b>{gte:.2f} m</b>" if gte is not None else
                            ("menunggu penyelarasan (15 m terbang pertama)" if not tel.get("gt_aligned") else "-")))
        lines.append(f"<b>kamera</b>   rx {tel.get('fps_rx', 0):.1f} fps, filter {tel.get('ms_frame', 0):.1f} ms/frame, "
                     f"drop {tel.get('dropped', 0)}")
        self.info.setText("<br>".join(lines))
        rows = []
        for name, lvl, val, _ in checks:
            rows.append(f"<tr><td><span style='color:{COLORS[lvl]}; font-size:16px'>●</span></td>"
                        f"<td>{name}</td><td style='padding-left:12px'>{val}</td></tr>")
        self.checks.setText("<table cellspacing=3>" + "".join(rows) + "</table>")

        # Plots are the expensive part (matplotlib on the GUI thread): 1 Hz is plenty, and
        # it keeps the camera image and banner (5 Hz) from stalling.
        self._plot_tick = getattr(self, "_plot_tick", 0) + 1
        if self._plot_tick % 5 == 0:  # 1 Hz
            self.draw_plots()

    @staticmethod
    def _decimate(a, n=1500):
        return np.vstack([a[:: int(np.ceil(len(a) / n))], a[-1:]]) if len(a) > n else a

    def draw_plots(self):
        if len(self.nav) > 1:
            self.draw_plots_drone()
            return
        if not self.hist:
            return
        h = np.array(self.hist)
        if len(h) > 1500:  # decimate long histories for drawing
            h = np.vstack([h[:: int(np.ceil(len(h) / 1500))], h[-1:]])
        t, x, y, z, ps, nt = h.T
        for ax in (self.ax_xy, self.ax_z, self.ax_h, self.ax_q, self.ax_q2):
            ax.clear()
        self.ax_h.set_title("Heading [°]")
        self.ax_h.text(0.5, 0.5, "hanya di drone\n(frame odometri)", ha="center", va="center", transform=self.ax_h.transAxes)
        if self.gt_hist:
            g = np.array(self.gt_hist)
            if len(g) > 1500:
                g = np.vstack([g[:: int(np.ceil(len(g) / 1500))], g[-1:]])
            self.ax_xy.plot(g[:, 1], g[:, 2], "-", color="black", lw=1.2, label="ground truth (sim)")
        self.ax_xy.plot(x, y, "-", color="#2a6fdb", lw=1.5, label="VIO")
        self.ax_xy.plot(x[-1], y[-1], "o", color="#d1342f")
        if self.gt_hist:
            self.ax_xy.legend(loc="upper left", fontsize=8)
        self.ax_xy.plot(0, 0, "k+", ms=10)
        self.ax_xy.set_title("Trajektori atas (x-y) [m]")
        self.ax_xy.set_aspect("equal", adjustable="datalim")
        span = max(np.ptp(x), np.ptp(y), 0.5)
        cx, cy = (x.max() + x.min()) / 2, (y.max() + y.min()) / 2
        self.ax_xy.set_xlim(cx - span * 0.6, cx + span * 0.6)
        self.ax_xy.set_ylim(cy - span * 0.6, cy + span * 0.6)
        self.ax_xy.grid(alpha=0.3)

        tt = t - t[-1]
        self.ax_z.plot(tt, z, color="#1b9e4b")
        zc, zs = (z.max() + z.min()) / 2, max(np.ptp(z), 0.2)  # no zooming into mm noise
        self.ax_z.set_ylim(zc - zs * 0.6, zc + zs * 0.6)
        self.ax_z.set_title("Ketinggian z [m]")
        self.ax_z.set_xlabel("detik")
        self.ax_z.grid(alpha=0.3)

        self.ax_q.plot(tt, ps * 100, color="#d1342f", label="σ posisi")
        self.ax_q.set_ylabel("σ posisi [cm]", color="#d1342f")
        self.ax_q.set_ylim(0, max(ps.max() * 100 * 1.3, 1.0))
        self.ax_q2.plot(tt, nt, color="#7a4fd1", alpha=0.7, label="fitur")
        self.ax_q2.set_ylabel("fitur di gambar", color="#7a4fd1")
        self.ax_q2.set_ylim(0, max(nt.max() * 1.2, 10))
        self.ax_q.set_title("Kualitas")
        self.ax_q.set_xlabel("detik")
        self.ax_q.grid(alpha=0.3)
        self.canvas.draw_idle()

    def draw_plots_drone(self):
        """Drone: position and heading in the frame the FC gets (odometry frame L)."""
        nv = self._decimate(np.array(self.nav))
        t, xL, yL, zL, yawL = nv.T
        for ax in (self.ax_xy, self.ax_z, self.ax_h, self.ax_q, self.ax_q2):
            ax.clear()
        t_end = t[-1]
        ned = self.nav_frame == "ned"
        # --- top view: horizontal = y (east / right), vertical = x (north / nose at start)
        self.ax_xy.plot(yL, xL, "-", color="#2a6fdb", lw=1.5)
        self.ax_xy.plot(yL[-1], xL[-1], "o", color="#d1342f")
        self.ax_xy.plot(0, 0, "k+", ms=10)
        self.ax_xy.set_title("Trajektori atas (dikirim ke FC) [m]", fontsize=10)
        self.ax_xy.set_xlabel("timur [m]" if ned else "kanan [m]")
        self.ax_xy.set_ylabel("utara [m]" if ned else "maju (hidung saat start) [m]")
        self.ax_xy.set_aspect("equal", adjustable="datalim")
        span = max(np.ptp(xL), np.ptp(yL), 0.5)
        cx, cy = (yL.max() + yL.min()) / 2, (xL.max() + xL.min()) / 2
        self.ax_xy.set_xlim(cx - span * 0.6, cx + span * 0.6)
        self.ax_xy.set_ylim(cy - span * 0.6, cy + span * 0.6)
        self.ax_xy.grid(alpha=0.3)
        # --- height (up)
        up = -zL
        self.ax_z.plot(t - t_end, up, color="#1b9e4b")
        zc, zs = (up.max() + up.min()) / 2, max(np.ptp(up), 0.2)
        self.ax_z.set_ylim(zc - zs * 0.6, zc + zs * 0.6)
        self.ax_z.set_title("Ketinggian [m]")
        self.ax_z.set_xlabel("detik")
        self.ax_z.grid(alpha=0.3)
        # --- heading of the nose, wrapped to +-180 (line broken at the wrap)
        tt = t - t_end
        jump = np.where(np.r_[False, np.abs(np.diff(yawL)) > 180.0])[0]
        self.ax_h.plot(np.insert(tt, jump, np.nan), np.insert(yawL, jump, np.nan), "-", color="#2a6fdb", lw=1.2)
        self.ax_h.set_ylim(-185, 185)
        self.ax_h.set_yticks([-180, -90, 0, 90, 180])
        self.ax_h.set_title("Heading [°] (0 = " + ("utara)" if ned else "hidung saat start)"))
        self.ax_h.set_xlabel("detik")
        self.ax_h.grid(alpha=0.3)
        # --- quality, as before
        if self.hist:
            h = self._decimate(np.array(self.hist))
            th, ps, nt = h[:, 0] - h[-1, 0], h[:, 4], h[:, 5]
            self.ax_q.plot(th, ps * 100, color="#d1342f")
            self.ax_q.set_ylabel("σ posisi [cm]", color="#d1342f")
            self.ax_q.set_ylim(0, max(ps.max() * 100 * 1.3, 1.0))
            self.ax_q2.plot(th, nt, color="#7a4fd1", alpha=0.7)
            self.ax_q2.set_ylabel("fitur di gambar", color="#7a4fd1")
            self.ax_q2.set_ylim(0, max(nt.max() * 1.2, 10))
        self.ax_q.set_title("Kualitas")
        self.ax_q.set_xlabel("detik")
        self.ax_q.grid(alpha=0.3)
        self.canvas.draw_idle()

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="192.168.0.12")
    ap.add_argument("--port", type=int, default=9100)
    ap.add_argument("--user", default="truf")
    ap.add_argument("--history", type=float, default=HISTORY_S, help="seconds of trajectory kept in the plots")
    ap.add_argument("--sim", action="store_true", help="simulation: the drone service buttons are disabled")
    ap.add_argument("--relay", metavar="DRONE", help="watch DRONE (e.g. drone2) through home-server, from anywhere")
    ap.add_argument("--relay-key", default="", help="SSH key for home-server (opens the tunnel itself)")
    ap.add_argument("--relay-port", type=int, default=18765, help="local port of the SSH forward")
    ap.add_argument("--relay-ssh", default="", help="user@host of the relay server (default: relay_host.txt / $VIO_RELAY_SSH)")
    args = ap.parse_args()
    app = QtWidgets.QApplication(sys.argv)
    w = Monitor(args)
    w.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
