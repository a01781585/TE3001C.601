#!/usr/bin/env python3
"""LiDAR obstacle detector (AA55 packet protocol) - improved version.

Improvements over the original:
  * robust nearest-distance (k-th smallest) so one noisy point can't trigger
  * temporal filtering over several revolutions (voting + median)
  * hysteresis so status doesn't flicker around the threshold
  * optional intensity / min-distance filtering
  * mounting calibration (angle offset, rotation direction)
  * checksum accepts both CT variants, header resync keeps partial bytes
  * live diagnostics (bytes, good/bad packets, scans/s) + no-data watchdog
  * in-place terminal refresh instead of flooding the screen
"""

import math
import statistics
import sys
import time
from collections import deque

import serial

# ---------------- CONFIGURATION ----------------

PORT = "/dev/serial0"
BAUDRATE = 230400

OBSTACLE_DISTANCE_M = 0.50   # becomes OBSTACLE at or below this
CLEAR_DISTANCE_M = 0.60      # returns to CLEAR only above this (hysteresis)
DIST_UNIT_MM = 0.25          # raw distance word is in 1/4 mm (raw / 4 = mm)
MIN_DISTANCE_M = 0.03        # ignore readings closer than this (invalid)
MAX_DISTANCE_M = 12.0        # ignore readings farther than this
MIN_INTENSITY = 0            # raise (e.g. 5-20) to drop weak/noisy returns

MIN_HITS = 3                 # points needed inside one sector per revolution
HISTORY = 5                  # revolutions kept per sector
VOTES = 3                    # revolutions (out of HISTORY) that must agree

ANGLE_CORRECTION = False     # optional per-distance angle fix (see decode)
ANGLE_OFFSET_DEG = 0.0       # rotate so 0 deg = your real "front"
INVERT_DIRECTION = False     # True if left/right come out mirrored

REFRESH_S = 0.25             # screen refresh period
NO_DATA_TIMEOUT_S = 2.0      # warn if nothing arrives for this long
MAX_SAMPLES = 40

SECTORS = [
    "FRONT", "FRONT RIGHT", "RIGHT", "REAR RIGHT",
    "BACK", "REAR LEFT", "LEFT", "FRONT LEFT",
]

# ------------------------------------------------


class Stats:
    def __init__(self):
        self.bytes = 0
        self.good = 0
        self.bad = 0
        self.scans = 0
        self.t0 = time.time()


def sector_index(angle):
    return int(((angle + 22.5) % 360) // 45)


def decode_packets(buffer, stats):
    """Extract valid AA55 packets. Returns list of (raw_start_deg, points)."""
    packets = []

    while True:
        i = buffer.find(b"\xaa\x55")
        if i < 0:
            del buffer[:-1]          # keep last byte: may be half a header
            break
        if i > 0:
            del buffer[:i]
        if len(buffer) < 10:
            break

        ct = buffer[2]
        count = buffer[3]

        if count < 1 or count > MAX_SAMPLES:
            del buffer[:2]
            continue

        length = 10 + 3 * count
        if len(buffer) < length:
            break

        pkt = bytes(buffer[:length])
        start_raw = int.from_bytes(pkt[4:6], "little")
        end_raw = int.from_bytes(pkt[6:8], "little")
        rx_cs = int.from_bytes(pkt[8:10], "little")

        base = 0x55AA ^ start_raw ^ end_raw
        samples = []
        for k in range(count):
            p = 10 + k * 3
            intensity = pkt[p]
            dist_word = int.from_bytes(pkt[p + 1:p + 3], "little")
            base ^= intensity
            base ^= dist_word
            samples.append((intensity, dist_word))

        # accept checksum computed with full CT byte or only its bit 0
        ok = rx_cs in (
            base ^ ((count << 8) | ct),
            base ^ ((count << 8) | (ct & 1)),
        )
        if not ok:
            stats.bad += 1
            del buffer[:2]
            continue

        stats.good += 1
        a0 = (start_raw >> 1) / 64.0
        a1 = (end_raw >> 1) / 64.0
        span = (a1 - a0) % 360

        points = []
        for k, (intensity, dist_word) in enumerate(samples):
            if intensity < MIN_INTENSITY:
                continue
            dist_mm = dist_word * DIST_UNIT_MM
            d = dist_mm / 1000.0
            if not (MIN_DISTANCE_M <= d <= MAX_DISTANCE_M):
                continue
            ang = a0 if count == 1 else a0 + span * k / (count - 1)
            if ANGLE_CORRECTION:     # YDLIDAR-style correction, off by default
                ang += math.degrees(math.atan(
                    21.8 * (155.3 - dist_mm) / (155.3 * dist_mm)))
            if INVERT_DIRECTION:
                ang = -ang
            points.append(((ang + ANGLE_OFFSET_DEG) % 360, d))

        packets.append((a0, points))
        del buffer[:length]

    return packets


class SectorTracker:
    """Per-sector filtering across several revolutions."""

    def __init__(self):
        self.hist = deque(maxlen=HISTORY)
        self.blocked = False
        self.dist = None

    def update(self, dists):
        nearest = None
        if len(dists) >= MIN_HITS:
            nearest = sorted(dists)[MIN_HITS - 1]   # ignores lone spikes
        self.hist.append(nearest)

        valid = [v for v in self.hist if v is not None]
        self.dist = statistics.median(valid) if valid else None
        votes = sum(1 for v in valid if v <= OBSTACLE_DISTANCE_M)

        if not self.blocked and votes >= VOTES:
            self.blocked = True
        elif self.blocked and (self.dist is None or self.dist > CLEAR_DISTANCE_M):
            self.blocked = False


class Detector:
    def __init__(self):
        self.buffer = bytearray()
        self.stats = Stats()
        self.trackers = [SectorTracker() for _ in SECTORS]
        self.scan = [[] for _ in SECTORS]
        self.points = []             # (angle deg, distance m) of the last full revolution
        self._points = []
        self.prev_start = None

    def feed(self, data):
        """Feed raw bytes. Returns True when a full revolution completed."""
        self.stats.bytes += len(data)
        self.buffer.extend(data)
        done = False

        for start_deg, pts in decode_packets(self.buffer, self.stats):
            if self.prev_start is not None and start_deg < self.prev_start - 180:
                self._finish_scan()
                done = True
            self.prev_start = start_deg
            for ang, d in pts:
                self.scan[sector_index(ang)].append(d)
                self._points.append((ang, d))
        return done

    def _finish_scan(self):
        for tracker, dists in zip(self.trackers, self.scan):
            tracker.update(dists)
        self.scan = [[] for _ in SECTORS]
        self.points, self._points = self._points, []
        self.stats.scans += 1


def bar(dist, max_m=3.0, width=20):
    if dist is None:
        return "." * width
    n = int(width * (1 - min(dist, max_m) / max_m))
    return "#" * n + "-" * (width - n)


def render(det):
    st = det.stats
    elapsed = max(time.time() - st.t0, 1e-6)
    lines = [
        "========== LIDAR OBSTACLE DETECTOR ==========",
        f"threshold {OBSTACLE_DISTANCE_M:.2f} m | scans {st.scans} "
        f"({st.scans / elapsed:.1f}/s) | pkts ok {st.good} bad {st.bad}",
        "",
    ]
    for name, tr in zip(SECTORS, det.trackers):
        if tr.dist is None:
            txt, flag = "  no echo", ""
        else:
            txt = f"{tr.dist:6.2f} m"
            flag = "  << OBSTACLE" if tr.blocked else ""
        lines.append(f"{name:<12} {bar(tr.dist)} {txt}{flag}")
    lines.append("=============================================")
    return "\033[H" + "".join(l + "\033[K\n" for l in lines)


def main():
    print(f"Opening {PORT} @ {BAUDRATE}...")
    lidar = serial.Serial(PORT, BAUDRATE, timeout=0.1)
    lidar.reset_input_buffer()
    print("Connected. Ctrl+C to stop.")
    time.sleep(0.5)
    sys.stdout.write("\033[2J")

    det = Detector()
    last_rx = time.time()
    last_draw = 0.0
    last_warn = 0.0

    try:
        while True:
            data = lidar.read(lidar.in_waiting or 1)
            now = time.time()

            if data:
                last_rx = now
                det.feed(data)
            elif now - last_rx > NO_DATA_TIMEOUT_S and now - last_warn > NO_DATA_TIMEOUT_S:
                last_warn = now
                print("\nNo bytes from LiDAR: check power, wiring (TX->RX), "
                      "serial enabled, port name.")

            if now - last_draw >= REFRESH_S and det.stats.scans:
                last_draw = now
                sys.stdout.write(render(det))
                sys.stdout.flush()
            elif (now - det.stats.t0 > 3 and det.stats.bytes > 200
                  and det.stats.good == 0 and now - last_warn > NO_DATA_TIMEOUT_S):
                last_warn = now
                print(f"\nBytes arriving ({det.stats.bytes}) but no valid AA55 "
                      f"packets: wrong baud/protocol or checksum mismatch.")
    except KeyboardInterrupt:
        print("\nStopping obstacle detector...")
    finally:
        lidar.close()
        print("LiDAR disconnected.")


if __name__ == "__main__":
    main()
