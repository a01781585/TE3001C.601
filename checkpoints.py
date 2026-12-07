"""
checkpoints.py - ArUco / QR checkpoints + path memory for the rover.

ArUco marker with ID n -> checkpoint "CPn". QR codes work too: their text is the name.
Set MARKER_MODE, ARUCO_DICT and the printed MARKER_SIZE_M below.

Each time the camera reads a marker:
  * new checkpoint   -> registered at its estimated position (checkpoints.json). For ArUco
                        it also stores the direction the marker faces ("facing_deg"), taken
                        from the rover's current heading.
  * known checkpoint -> the rover's position is snapped to the saved one and, when the marker
                        is big enough in the image for a reliable angle (MIN_POSE_SIDE_PX),
                        the HEADING is corrected too, which cancels the star tracker's drift.

Convention: meters, x = right/east, y = forward/north, heading 0 deg = +y, clockwise positive.
Every run assumes the rover starts at (0, 0) with heading 0, the same as the first run.
Between checkpoints the position only moves if you give a speed_fn (m/s, from your motor code).

Tools (stop main.py first, the webcam must be free):
    python3 checkpoints.py --probe [image.jpg]   # which ArUco dictionary do my markers use?
    python3 checkpoints.py --make 1 2 3          # writes marker_1.png ... ready to print
"""
import json
import math
import os
import sys
import time
from datetime import datetime

import cv2
import numpy as np

MARKER_MODE = "aruco"           # "aruco", "qr" or "both"
ARUCO_DICT = "DICT_6X6_250"     # run --probe if your markers are not detected
MARKER_SIZE_M = 0.15            # side of the BLACK square of the ArUco marker (measure it!)
QR_SIZE_M = 0.15                # side of the QR code, if you use QR
MIN_POSE_SIDE_PX = 40           # smaller than this in the image: position only, no heading fix
HEADING_FIX = True              # let a known ArUco checkpoint correct the heading
EMIT_EVENTS = False             # print "EVT {json}" lines for main.py to forward to the ESP32
HFOV_DEG = 70                   # same approx value as rover_trigger.py
REDETECT_S = 5.0                # ignore the same checkpoint for this long after a reading
PATH_EVERY_S = 1.0

MAP_FILE = "checkpoints.json"
PATH_FILE = "path.jsonl"
CHECKPOINT_LOG = "checkpoints.log"


def make_aruco_detector(dict_name):
    """Return f(gray) -> (corners, ids), for OpenCV 4.7+ and older versions."""
    aruco = cv2.aruco
    dict_id = getattr(aruco, dict_name)
    if hasattr(aruco, "ArucoDetector"):
        det = aruco.ArucoDetector(aruco.getPredefinedDictionary(dict_id),
                                  aruco.DetectorParameters())
        return lambda gray: det.detectMarkers(gray)[:2]
    dictionary = aruco.Dictionary_get(dict_id)
    params = aruco.DetectorParameters_create()
    return lambda gray: aruco.detectMarkers(gray, dictionary, parameters=params)[:2]


class CheckpointTracker:
    def __init__(self, speed_fn=None):
        self.speed_fn = speed_fn
        self.aruco_detect = None
        if MARKER_MODE in ("aruco", "both"):
            try:
                self.aruco_detect = make_aruco_detector(ARUCO_DICT)
            except (AttributeError, cv2.error) as e:
                print(f"ArUco not available ({e}). Needs OpenCV with the aruco module "
                      f"(apt python3-opencv or pip opencv-contrib-python). Using QR only.")
        self.qr_detector = cv2.QRCodeDetector() \
            if MARKER_MODE in ("qr", "both") or self.aruco_detect is None else None

        self.map = {}
        if os.path.exists(MAP_FILE):
            with open(MAP_FILE) as f:
                self.map = json.load(f)
        self.x = self.y = 0.0
        self.last_t = self.fix_t = time.time()
        self.last_path_t = 0.0
        self.last_seen = {}
        print(f"Checkpoints: {len(self.map)} known ({', '.join(self.map) or 'none'}) | "
              f"markers: {MARKER_MODE} {ARUCO_DICT if self.aruco_detect else ''}", flush=True)

    # ---------------- reading markers ----------------

    def _read_aruco(self, frame):
        """[(name, distance_m, bearing_rad, facing_rad or None)] for every ArUco in the frame."""
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
        corners, ids = self.aruco_detect(gray)
        if ids is None:
            return []
        h_img, w_img = gray.shape[:2]
        focal = (w_img / 2) / math.tan(math.radians(HFOV_DEG / 2))
        K = np.array([[focal, 0, w_img / 2], [0, focal, h_img / 2], [0, 0, 1]], np.float64)
        half = MARKER_SIZE_M / 2
        # marker corners (TL, TR, BR, BL) in camera-style axes: x right, y DOWN, z away
        obj = np.array([[-half, -half, 0], [half, -half, 0],
                        [half, half, 0], [-half, half, 0]], np.float32)
        found = []
        for quad, marker_id in zip(corners, ids.flatten()):
            pts = quad.reshape(4, 2).astype(np.float32)
            side = np.mean([np.linalg.norm(pts[i] - pts[(i + 1) % 4]) for i in range(4)])
            ok, rvec, tvec = cv2.solvePnP(obj, pts, K, None, flags=cv2.SOLVEPNP_IPPE)
            if not ok:
                continue
            tx, _, tz = tvec.flatten()
            if tz <= 0:
                continue
            facing = None
            if side >= MIN_POSE_SIDE_PX:
                n = -(cv2.Rodrigues(rvec)[0] @ np.array([0.0, 0.0, 1.0]))  # normal toward the camera
                facing = math.atan2(n[0], n[2])  # direction the marker faces, relative to camera
            found.append((f"CP{int(marker_id)}", math.hypot(tx, tz), math.atan2(tx, tz), facing))
        return found

    def _read_qrs(self, frame):
        h_img, w_img = frame.shape[:2]
        focal = (w_img / 2) / math.tan(math.radians(HFOV_DEG / 2))
        try:
            ok, texts, quads, _ = self.qr_detector.detectAndDecodeMulti(frame)
        except cv2.error:
            return []
        if not ok or quads is None:
            return []
        found = []
        for text, q in zip(texts, quads):
            if not text:
                continue
            side = np.mean([np.linalg.norm(q[i] - q[(i + 1) % 4]) for i in range(4)])
            dist = QR_SIZE_M * focal / max(side, 1e-6)
            bearing = math.atan2(q[:, 0].mean() - w_img / 2, focal)   # + = right of center
            found.append((text.strip(), dist, bearing, None))
        return found

    def _read_markers(self, frame):
        found = self._read_aruco(frame) if self.aruco_detect else []
        if self.qr_detector is not None:
            found += self._read_qrs(frame)
        return found

    # ---------------- logging ----------------

    def _save_map(self):
        with open(MAP_FILE, "w") as f:
            json.dump(self.map, f, indent=2)

    def _log_path(self, stamp, heading_deg, now, event=None):
        rec = {"time": stamp, "x": round(self.x, 3), "y": round(self.y, 3),
               "heading_deg": round(heading_deg, 2),
               "since_fix_s": round(now - self.fix_t, 1)}
        if event:
            rec["event"] = event
        with open(PATH_FILE, "a") as f:
            f.write(json.dumps(rec) + "\n")
        self.last_path_t = now

    # ---------------- main update ----------------

    def update(self, frame, heading_deg):
        """Call once per cycle with a normally exposed BGR frame and the current heading.
        Returns the pose; "heading_fix_deg" is set when a checkpoint corrected the heading."""
        now = time.time()
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        dt, self.last_t = now - self.last_t, now

        # dead reckoning between checkpoints
        v = self.speed_fn() if self.speed_fn else 0.0
        h = math.radians(heading_deg)
        self.x += v * dt * math.sin(h)
        self.y += v * dt * math.cos(h)

        hit, fix_heading = None, None
        for name, dist, bearing, facing in self._read_markers(frame):
            if now - self.last_seen.get(name, 0.0) < REDETECT_S:
                continue
            self.last_seen[name] = now
            rover_xy = (round(self.x, 3), round(self.y, 3))
            facing_now = None if facing is None else (heading_deg + math.degrees(facing)) % 360
            note, correction, h_used = "", 0.0, h
            cp = self.map.get(name)

            if cp is None:
                ang = h + bearing
                cp = {"x": round(self.x + dist * math.sin(ang), 3),
                      "y": round(self.y + dist * math.cos(ang), 3), "first_seen": stamp}
                if facing_now is not None:
                    cp["facing_deg"] = round(facing_now, 1)
                self.map[name] = cp
                self._save_map()
                event = "registered"
            else:
                if facing is not None and "facing_deg" in cp and HEADING_FIX:
                    new_h = (cp["facing_deg"] - math.degrees(facing)) % 360
                    fix_heading = ((new_h + 180) % 360) - 180
                    h_used = math.radians(new_h)
                    note = f" | heading {round(heading_deg) % 360} -> {round(new_h) % 360} deg"
                elif facing_now is not None and "facing_deg" not in cp:
                    cp["facing_deg"] = round(facing_now, 1)   # learn it on a later sighting
                    self._save_map()
                ang = h_used + bearing
                nx = cp["x"] - dist * math.sin(ang)
                ny = cp["y"] - dist * math.cos(ang)
                correction = math.hypot(nx - self.x, ny - self.y)
                self.x, self.y, self.fix_t = nx, ny, now
                event = "relocalized"

            print(f">>> CHECKPOINT {name} {event} | rover was at {rover_xy} m | "
                  f"checkpoint at ({cp['x']}, {cp['y']}) m | {dist:.2f} m away{note} | {stamp}",
                  flush=True)
            if EMIT_EVENTS:
                print("EVT " + json.dumps({"t": "cp", "n": name, "e": event,
                                           "x": int(round(cp["x"] * 100)),
                                           "y": int(round(cp["y"] * 100))},
                                          separators=(",", ":")), flush=True)
            with open(CHECKPOINT_LOG, "a") as f:
                f.write(json.dumps({"time": stamp, "checkpoint": name, "event": event,
                                    "rover_xy": rover_xy, "checkpoint_xy": (cp["x"], cp["y"]),
                                    "distance_m": round(dist, 2),
                                    "correction_m": round(correction, 2),
                                    "heading_fix_deg": None if fix_heading is None
                                    else round(fix_heading, 1)}) + "\n")
            self._log_path(stamp, heading_deg, now, event=f"{name} {event}")
            hit = name

        if now - self.last_path_t >= PATH_EVERY_S:
            self._log_path(stamp, heading_deg, now)
        return {"x": round(self.x, 2), "y": round(self.y, 2),
                "since_fix_s": round(now - self.fix_t, 1), "checkpoint": hit,
                "heading_fix_deg": None if fix_heading is None else round(fix_heading, 1)}


# ---------------- tools ----------------

def probe(source=None):
    """Try every ArUco dictionary on an image (or one webcam frame) and print the matches."""
    if source:
        frame = cv2.imread(source)
    else:
        cap = cv2.VideoCapture(0, cv2.CAP_V4L2)
        frame = None
        for _ in range(15):
            ok, f = cap.read()
            frame = f if ok else frame
        cap.release()
    if frame is None:
        print("Could not get an image (is the webcam busy? stop main.py first).")
        return
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    found = False
    for name in sorted(n for n in dir(cv2.aruco) if n.startswith("DICT_")):
        _, ids = make_aruco_detector(name)(gray)
        if ids is not None:
            found = True
            print(f"{name}: IDs {sorted(ids.flatten().tolist())}")
    if not found:
        print("No ArUco markers found with any dictionary. Check light, focus and that the "
              "whole marker (with its white margin) is visible.")


def make_marker(marker_id, px=400):
    aruco = cv2.aruco
    dict_id = getattr(aruco, ARUCO_DICT)
    if hasattr(aruco, "generateImageMarker"):
        img = aruco.generateImageMarker(aruco.getPredefinedDictionary(dict_id), marker_id, px)
    else:
        img = aruco.drawMarker(aruco.Dictionary_get(dict_id), marker_id, px)
    pad = px // 4                                       # white margin the detector needs
    img = cv2.copyMakeBorder(img, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=255)
    cv2.imwrite(f"marker_{marker_id}.png", img)
    print(f"marker_{marker_id}.png ({ARUCO_DICT}, ID {marker_id} = CP{marker_id})")


if __name__ == "__main__":
    if "--probe" in sys.argv:
        rest = [a for a in sys.argv[1:] if a != "--probe"]
        probe(rest[0] if rest else None)
    elif "--make" in sys.argv:
        for a in sys.argv[sys.argv.index("--make") + 1:]:
            make_marker(int(a))
    else:
        print(__doc__)
