"""
rover_link.py - WiFi link Raspberry Pi <-> ESP32-S3 (rover). TCP, one JSON object per line.

The ESP32 runs the server (port 5000). It always offers its own network "Rover-ESP32"
(ESP32 at 192.168.4.1) and can also join your WiFi. This client tries every host in HOSTS.

Pi -> ESP32                                          ESP32 -> Pi
  {"t":"lidar","d":[8 sector mm],"b":blocked mask}     {"t":"rover","l":left %,"r":right %,"st":stop on/off}
  {"t":"nav","h":cdeg,"x":cm,"y":cm,"n":stars,...}     sent every 500 ms
  {"t":"imu","h":cdeg,"p":cdeg,"r":cdeg}
  {"t":"pkg","k":1|2,"n":id,"len":bytes,"crc":c} + {"t":"chk","n":id,"o":offset,"b":base64}
  ESP32 -> Pi also: {"t":"req","k":1 detection | 2 report}
  {"t":"det",...}  {"t":"cp",...}  {"t":"hb"}  {"t":"cfg","stop":0|1}

It reconnects by itself and never blocks the caller: send() only queues the message.
"""
import base64
import json
import queue
import socket
import threading
import time
import zlib

HOSTS = ["rover-esp32.local", "192.168.4.1"]   # tried in order; put the ESP32's IP first if you know it
PORT = 5000
MAX_SPEED_MPS = 0.50    # rover speed at 100 % drive: MEASURE IT (drive 100 % for 5 s, divide the distance)
STALE_S = 2.0           # rover status older than this counts as "unknown" (speed 0)


class RoverLink:
    def __init__(self, hosts=None, port=PORT, on_connect=None):
        self.hosts = list(hosts or HOSTS)
        self.port = port
        self.on_connect = on_connect          # called (in the link thread) after each connection
        self.on_request = None                # called (in the link thread) when the dashboard asks for a package
        self._package_id = 0
        self.connected = False
        self.host = None
        self.status = {}                      # last {"t":"rover",...} from the ESP32
        self.status_at = 0.0
        self._q = queue.Queue(maxsize=100)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    # ---------------- public API ----------------

    def start(self):
        self._thread.start()
        return self

    def stop(self):
        self._stop.set()

    def send(self, msg):
        """Queue a message. Dropped when the ESP32 is not connected (old data is useless)."""
        if not self.connected:
            return
        try:
            self._q.put_nowait((json.dumps(msg, separators=(",", ":")) + "\n").encode())
        except queue.Full:
            pass

    def send_package(self, kind, data):
        """Queue a compressed package (compresion.py) as one block of lines."""
        if not self.connected or not data:
            return
        self._package_id = self._package_id % 30000 + 1
        lines = [{"t": "pkg", "k": kind, "n": self._package_id, "len": len(data),
                  "crc": zlib.crc32(data)}]
        lines += [{"t": "chk", "n": self._package_id, "o": o,
                   "b": base64.b64encode(data[o:o + 180]).decode()} for o in range(0, len(data), 180)]
        try:
            self._q.put_nowait("".join(json.dumps(m, separators=(",", ":")) + "\n" for m in lines).encode())
        except queue.Full:
            pass

    def fresh(self):
        return self.connected and time.time() - self.status_at < STALE_S

    def drive(self):
        """(left %, right %) the rover is executing, or None when unknown."""
        if not self.fresh():
            return None
        return self.status.get("l", 0), self.status.get("r", 0)

    def speed_mps(self):
        """Signed forward speed estimated from the drive command (0 when unknown)."""
        d = self.drive()
        return 0.0 if d is None else MAX_SPEED_MPS * (d[0] + d[1]) / 200.0

    def summary(self):
        if not self.connected:
            return "searching for the ESP32 (" + ", ".join(self.hosts) + ")..."
        d = self.drive()
        drive = "drive ?" if d is None else f"drive L {d[0]:+d} R {d[1]:+d}"
        stop = {1: "ON", 0: "OFF"}.get(self.status.get("st"), "?")
        odo = ""
        if "dl" in self.status:                  # encoder distance M3 / M5
            odo = f" | enc L/R {self.status['dl'] / 1000:+.2f}/{self.status.get('dr', 0) / 1000:+.2f} m"
        return f"connected to {self.host}{odo} | {drive} | stop {stop}"

    # ---------------- thread ----------------

    def _connect(self):
        for host in self.hosts:
            try:
                sock = socket.create_connection((host, self.port), timeout=3)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self.host = host
                return sock
            except OSError:
                continue
        return None

    def _run(self):
        while not self._stop.is_set():
            sock = self._connect()
            if sock is None:
                self._stop.wait(2.0)
                continue
            self.connected = True
            while not self._q.empty():          # forget anything queued before this connection
                self._q.get_nowait()
            try:
                if self.on_connect:
                    self.on_connect()
                self._serve(sock)
            except OSError:
                pass
            finally:
                self.connected = False
                self.status = {}
                sock.close()
            self._stop.wait(1.0)

    def _serve(self, sock):
        sock.settimeout(0.1)
        buf = b""
        last_tx = last_rx = time.time()
        while not self._stop.is_set():
            while True:
                try:
                    data = self._q.get_nowait()
                except queue.Empty:
                    break
                sock.settimeout(3.0)             # a package is several KB: give the ESP32 time
                sock.sendall(data)
                sock.settimeout(0.1)
                last_tx = time.time()
            if time.time() - last_tx > 1.0:      # keepalive so the ESP32 knows we are alive
                sock.sendall(b'{"t":"hb"}\n')
                last_tx = time.time()
            try:
                data = sock.recv(1024)
                if not data:
                    return                       # closed by the ESP32
                last_rx = time.time()
                buf += data
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    self._handle(line)
            except socket.timeout:
                pass
            if time.time() - last_rx > 5.0:      # ESP32 reports every 500 ms: it went silent
                return

    def _handle(self, line):
        try:
            msg = json.loads(line)
        except ValueError:
            return
        if isinstance(msg, dict) and msg.get("t") == "rover":
            self.status, self.status_at = msg, time.time()
        elif isinstance(msg, dict) and msg.get("t") == "req" and self.on_request:
            try:
                self.on_request(msg.get("k"))
            except Exception as e:               # a failed request must not drop the link
                print(f"package request failed: {e}")
