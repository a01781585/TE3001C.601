#!/usr/bin/env python3
"""
main.py - launches the rover modules from one place, all in one terminal.

    python3 main.py             # LiDAR obstacle display + star tracker/QR panel underneath
    python3 main.py --radar     # only radar_v2.py
    python3 main.py --stars     # only star_tracker.py (with QR checkpoints)
    python3 main.py --no-qr     # star tracker without the QR checkpoints
    python3 main.py --no-detect # without the YOLO object detection (deteccion.py)
    python3 main.py --no-imu    # without the BNO055 IMU (leer_imu.py)
    python3 main.py --imu       # only leer_imu.py
    python3 main.py --no-link   # without the WiFi link to the ESP32
    python3 main.py --host IP   # ESP32 address to try first (default: rover-esp32.local, 192.168.4.1)
    python3 main.py --no-obstacle-stop   # tell the ESP32 NOT to stop the rover on LiDAR obstacles
    python3 main.py --debug     # pass --debug to the star tracker

The star tracker process owns the webcam. It runs in the background and its latest
status, the last QR checkpoints and the last YOLO detections are drawn under the
LiDAR display. When the FRONT sector is blocked, main.py asks it for a YOLO
detection (frame + distance), at most once every DETECT_COOLDOWN_S seconds.
Needs deteccion.py, color_forma.py and yolo26s.onnx in this folder.
The IMU needs leer_imu.py, bno055_calib.json and adafruit-circuitpython-bno055.

WiFi link (rover_link.py): the LiDAR sectors, the star tracker / ArUco navigation and the
detections are sent to the ESP32-S3, which uses them for the obstacle stop and for the LoRa
dashboard; the rover's drive command comes back and becomes the speed used for dead reckoning.
The link only exists in this "everything together" mode (not with --radar / --stars). Everything it prints is
also saved to main_stars.out. Results are in estrellas.log, checkpoints.log,
checkpoints.json and path.jsonl.

Do not run it together with rover_trigger.py: that script uses the same LiDAR
serial port and the same webcam.
"""
import collections
import json
import os
import shutil
import signal
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
STARS_OUT = os.path.join(HERE, "main_stars.out")
DETECT_COOLDOWN_S = 5.0     # minimum time between LiDAR-triggered detections
LIDAR_STALE_S = 1.0         # no new LiDAR revolution for this long -> report front and rear blocked
LIDAR_LOST_MASK = 0xBB      # sector bits the ESP32 checks: front 0x83 + rear 0x38
NAV_RESEND_S = 1.0          # repeat the last navigation reading (the ESP32 drops it after 2 s)
NAV_MAX_AGE_S = 15.0        # ...but only while the star tracker keeps producing new ones
IMU_SEND_S = 0.2            # IMU to the ESP32 on every screen refresh (autonomous mode needs it fresh)
CAMERA_HALF_ARC_DEG = 45.0  # LiDAR points sent to the star tracker (covers the camera FOV)


def star_cmd(args):
    cmd = [sys.executable, "-u", os.path.join(HERE, "star_tracker.py")]
    if "--no-link" not in args:
        cmd.append("--link")
    if "--no-qr" not in args:
        cmd.append("--qr")
    if "--no-detect" not in args:
        cmd.append("--detect")
    if "--debug" in args:
        cmd.append("--debug")
    return cmd


class StarFeed:
    """Runs star_tracker.py in the background and keeps its latest output for the screen."""

    def __init__(self, cmd, link=None, imu=None):
        self.link = link
        self.imu = imu
        self._speed, self._speed_at = 0.0, 0.0
        self.status = "starting (first reading takes a few seconds)..."
        self.events = collections.deque(maxlen=4)   # last checkpoint detections
        self.objects = collections.deque(maxlen=4)  # last YOLO detections
        self.detect_state = "waiting for the star tracker..."
        self.last_trigger = 0.0
        self.nav = None                             # (last NAV message, when it arrived)
        self.nav_sent_at = 0.0
        self.tail = collections.deque(maxlen=6)     # last raw lines (for errors)
        self.stdin_lock = threading.Lock()          # the screen and the link thread both write
        self.proc = subprocess.Popen(cmd, cwd=HERE, stdin=subprocess.PIPE,
                                     stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                     text=True, bufsize=1)
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        with open(STARS_OUT, "a") as out:
            for line in self.proc.stdout:
                line = line.rstrip()
                out.write(line + "\n")
                out.flush()
                if not line:
                    continue
                if line.startswith(("NAV ", "EVT ")):    # machine lines for the ESP32 link
                    self._forward(line[4:])
                    continue
                self.tail.append(line)
                if ">>> CHECKPOINT" in line:
                    self.events.append(line.replace(">>> ", ""))
                elif ">>> DETECTION" in line:
                    self.objects.append(line.replace(">>> ", ""))
                elif line.startswith("Object detection"):
                    self.detect_state = line
                elif " | stars " in line:
                    self.status = line

    def alive(self):
        return self.proc.poll() is None

    def _forward(self, text):
        if self.link is None:
            return
        try:
            msg = json.loads(text)
        except ValueError:
            return
        if msg.get("t") == "pkg":                   # star_tracker left a compressed detection
            try:
                with open(os.path.join(HERE, "ultimo_paquete.rz"), "rb") as f:
                    self.link.send_package(msg.get("k", 1), f.read())
            except OSError:
                pass
            return
        if msg.get("t") == "nav":
            self.nav = (msg, time.time())
            self.nav_sent_at = time.time()
        self.link.send(msg)

    def resend_nav(self):
        """The camera cycle takes ~4 s (more during YOLO): keep the last reading alive."""
        nav, now = self.nav, time.time()
        if self.link is None or nav is None or not self.alive():
            return
        if now - nav[1] <= NAV_MAX_AGE_S and now - self.nav_sent_at >= NAV_RESEND_S:
            self.nav_sent_at = now
            self.link.send(nav[0])

    def push_scan(self, points):
        """Give the star tracker the LiDAR points in front: [[angle deg, + = right, mm], ...]."""
        if not self.alive():
            return
        front = []
        for ang, d in points:
            signed = (ang + 180) % 360 - 180
            if abs(signed) <= CAMERA_HALF_ARC_DEG:
                front.append([round(signed, 1), int(d * 1000)])
        self._write("SCAN " + json.dumps(front, separators=(",", ":")) + "\n")

    def push_speed(self, v):
        """Give the star tracker the rover speed (m/s) so it can dead-reckon between checkpoints."""
        now = time.time()
        if not self.alive() or (now - self._speed_at < 1.0 and abs(v - self._speed) < 0.004):
            return
        self._speed, self._speed_at = v, now
        self._write(f"SPEED {v:.3f}\n")

    def handle_request(self, kind):
        """The dashboard asked for a package: 1 = detect now, 2 = mission report."""
        if kind == 1:
            self.request_detection(0.0, force=True)
        elif kind == 2:
            threading.Thread(target=self._send_report, daemon=True).start()

    def _send_report(self):
        try:
            import compresion
            self.link.send_package(2, compresion.report_package(HERE))
        except Exception as e:
            self.events.append(f"report failed: {e}")

    def request_detection(self, distance_m, force=False):
        """Ask the star tracker process (which owns the webcam) for a YOLO detection."""
        now = time.time()
        if not self.alive() or (not force and now - self.last_trigger < DETECT_COOLDOWN_S):
            return
        self.last_trigger = now
        self._write(f"DETECT {distance_m:.2f}\n")

    def _write(self, text):
        try:
            with self.stdin_lock:
                self.proc.stdin.write(text)
                self.proc.stdin.flush()
        except (BrokenPipeError, OSError, ValueError):
            pass

    def panel(self):
        cols = shutil.get_terminal_size((80, 24)).columns - 1
        lines = ["------- STAR TRACKER / QR / OBJECTS -------"]
        lines.append("esp32: " + (self.link.summary() if self.link else "WiFi link off"))
        lines.append("imu:   " + (self.imu.summary() if self.imu else "off"))
        if self.alive():
            lines.append("stars: " + self.status)
        else:
            lines.append(f"star tracker stopped (code {self.proc.returncode}):")
            lines += list(self.tail)[-3:]
        lines.append("checkpoints:")
        if self.events:
            lines += ["  " + e for e in self.events]
        else:
            lines.append("  none yet (show an ArUco marker to the camera)")
        lines.append("objects: " + self.detect_state.replace("Object detection ", ""))
        lines += ["  " + o for o in self.objects]
        lines.append("=============================================")
        # \033[K clears the rest of each line, \033[J clears anything left below
        return "".join(l[:cols] + "\033[K\n" for l in lines) + "\033[J"

    def stop(self):
        if not self.alive():
            return
        self.proc.send_signal(signal.SIGINT)      # lets star_tracker release the webcam
        try:
            self.proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.proc.kill()


def make_render(original_render, feed, link, detect):
    """Wrap radar_v2.render(): it runs ~4x/s even when the LiDAR is silent."""
    scans, scan_at, imu_sent_at = None, 0.0, 0.0

    def render_with_panel(det):
        nonlocal scans, scan_at, imu_sent_at
        now = time.time()
        if det.stats.scans != scans:
            scans, scan_at = det.stats.scans, now
        lidar_ok = now - scan_at <= LIDAR_STALE_S

        if lidar_ok and detect:
            feed.push_scan(det.points)               # before DETECT, so the distances are there
        front = det.trackers[0]                      # FRONT sector, +-22.5 deg
        if lidar_ok and front.blocked and front.dist is not None:
            feed.request_detection(front.dist)
        if link:                                     # LiDAR sectors (mm, 0 = no echo) + blocked bits
            if lidar_ok:
                dists = [int(t.dist * 1000) if t.dist is not None else 0 for t in det.trackers]
                blocked = sum(1 << i for i, t in enumerate(det.trackers) if t.blocked)
            else:                                    # old sectors must never look current
                dists, blocked = [0] * len(det.trackers), LIDAR_LOST_MASK
            link.send({"t": "lidar", "d": dists, "b": blocked})
            feed.resend_nav()
            feed.push_speed(link.speed_mps())
            if feed.imu and now - imu_sent_at >= IMU_SEND_S:
                msg = feed.imu.message()             # None when stale: nothing old is sent
                if msg:
                    imu_sent_at = now
                    link.send(msg)
        warning = "" if lidar_ok else \
            "!! LIDAR SILENT - sectors above are old, front and rear reported blocked !!\033[K\n"
        return original_render(det) + warning + feed.panel()

    return render_with_panel


def main():
    args = sys.argv[1:]
    os.chdir(HERE)                       # logs and maps always land next to main.py

    if "--radar" in args:
        os.execv(sys.executable, [sys.executable, os.path.join(HERE, "radar_v2.py")])
    if "--imu" in args:
        os.execv(sys.executable, [sys.executable, os.path.join(HERE, "leer_imu.py")])
    if "--stars" in args:
        cmd = star_cmd(args)
        os.execv(cmd[0], cmd)

    link = None
    if "--no-link" not in args:
        import rover_link
        hosts = list(rover_link.HOSTS)
        if "--host" in args and args.index("--host") + 1 < len(args):
            hosts.insert(0, args[args.index("--host") + 1])
        stop_on = 0 if "--no-obstacle-stop" in args else 1
        link = rover_link.RoverLink(hosts)
        link.on_connect = lambda: link.send({"t": "cfg", "stop": stop_on})
        link.start()

    imu = None
    if "--no-imu" not in args:
        import leer_imu
        imu = leer_imu.ImuReader().start()

    feed = StarFeed(star_cmd(args), link, imu)
    if link:
        link.on_request = feed.handle_request
    print("Starting star tracker...")
    time.sleep(3)
    if not feed.alive():
        print("Star tracker exited early. Last output:\n" + "\n".join(feed.tail))
        print("Continuing with the LiDAR only.\n")

    import radar_v2
    original_render = radar_v2.render

    radar_v2.render = make_render(original_render, feed, link, "--no-detect" not in args)

    try:
        radar_v2.main()                  # handles Ctrl+C itself and returns
    finally:
        feed.stop()
        if imu:
            imu.stop()
        if link:
            link.stop()
        print(f"Star tracker output saved in {STARS_OUT}")


if __name__ == "__main__":
    main()
