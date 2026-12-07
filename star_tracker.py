"""
star_tracker.py - detects stars with the rover webcam and tracks how the sky
moves between frames (heading change, tilt, roll).

Run it on the same Raspberry Pi 4 as rover_trigger.py, but NOT at the same
time: both need the webcam.

    python3 star_tracker.py --make-dark   # once, with the lens covered
    python3 star_tracker.py               # track
    python3 star_tracker.py --debug       # print stats + save annotated frames
    python3 star_tracker.py --solve       # also try tetra3 plate solving (optional)
    python3 star_tracker.py --qr          # also read ArUco/QR checkpoints and keep the path (checkpoints.py)
    python3 star_tracker.py --link        # print NAV/EVT lines for main.py to forward to the ESP32 (WiFi)
    python3 star_tracker.py --detect      # also run YOLO (deteccion.py) on request: main.py sends the
                                          # LiDAR trigger, or press Enter when running alone

Needs: opencv-python, numpy, and `sudo apt install v4l-utils` (manual exposure).
"""
import json
import math
import os
import queue
import subprocess
import sys
import threading
import time
from datetime import datetime

import cv2
import numpy as np

# ---- camera (match whatever deteccion.py uses) ----
CAM_INDEX = 0
WIDTH, HEIGHT = 1280, 720
HFOV_DEG = 70            # same approx value as rover_trigger.py
EXPOSURE_100US = 2000    # exposure in units of 100 us (2000 = 0.2 s); raise for dimmer stars
GAIN = 100               # webcam gain, if the driver exposes it
STACK_N = 5              # frames averaged per measurement (less noise, more stars)

# ---- marker / YOLO frames (--qr, --detect): short exposure, low gain, adapts to the light ----
QR_EXPOSURE_100US = 100  # start value, in 100 us units (100 = 10 ms)
QR_EXP_MIN, QR_EXP_MAX = 3, 1000
QR_GAIN = 0

# ---- QR/ArUco checkpoints (--qr) ----
QR_CAM_INDEX = None      # None = share the star camera (exposure is switched each cycle);
                         # or the index of a second webcam, e.g. 1

# ---- object detection (--detect, uses deteccion.py) ----
DETECT_DIR = "capturas"
DETECT_LOG = "detecciones.log"
PACKAGE_FILE = "ultimo_paquete.rz"     # compressed detection for the dashboard (compresion.py)

# ---- WiFi link to the ESP32 (--link): main.py owns the connection ----
ROVER_SPEED = [0.0]      # m/s, updated by main.py with "SPEED <m/s>" lines on stdin
EMIT_EVENTS = False      # print "EVT {json}" lines (detections) for main.py to forward

# ---- LiDAR points per object (main.py sends "SCAN [[angle, mm], ...]" lines on stdin) ----
LATEST_SCAN = [None]     # (time received, [[angle deg, + = right, mm], ...])
SCAN_MAX_AGE_S = 1.0     # older than this when the photo is taken: no distances
BOX_MARGIN = 0.2         # ignore this fraction of the box on each side (background at the edges)
MIN_LIDAR_HITS = 3       # points needed inside a box; the 3rd nearest is used

# ---- detection ----
BLUR_BG = 61             # px, box size used to estimate the sky background
SIGMA_K = 5.0            # a pixel is "star" if it is this many noise-sigmas above background
MIN_PEAK = 6.0           # ...and at least this many gray levels above background
MIN_AREA, MAX_AREA = 2, 120
MAX_ELONGATION = 3.0     # rejects streaks (planes, satellites, rolling-shutter smears)
MAX_STARS = 60

# ---- tracking ----
MATCH_RADIUS_PX = 40     # max star displacement between two measurements
MIN_MATCHES = 4
INTERVAL_S = 1.0
SAVE_EVERY = 10          # annotated frame every N measurements (with --debug: every one)

OUT_DIR = "estrellas"
LOG_FILE = "estrellas.log"
DARK_FILE = "dark.npy"


class Camera:
    def __init__(self, index=CAM_INDEX, manual=True):
        self.index = index
        self.marker_exp = QR_EXPOSURE_100US
        self.last_stats = None
        self.cap = cv2.VideoCapture(index, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self.cap.isOpened():
            raise RuntimeError("webcam not available (is rover_trigger.py still running?)")
        if manual:
            self._manual_exposure()

    def _ctl(self, controls):
        for ctrl in controls:
            # one control per call: if the webcam lacks one, the others still apply
            subprocess.run(["v4l2-ctl", "-d", f"/dev/video{self.index}", "-c", ctrl],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def _manual_exposure(self):
        self._ctl(("auto_exposure=1", f"exposure_time_absolute={EXPOSURE_100US}",
                   f"gain={GAIN}", "white_balance_automatic=0"))

    def grab_marker_frame(self, settle=5):
        """Frame for markers / YOLO: short exposure and low gain, tuned for the light.
        Too many saturated pixels -> shorter exposure; too dark -> longer (kept for next time)."""
        for _ in range(3):
            self._ctl(("auto_exposure=1", f"exposure_time_absolute={self.marker_exp}",
                       f"gain={QR_GAIN}", "white_balance_automatic=1"))
            frame = self.grab_color(settle)
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            mean, sat = float(gray.mean()), float((gray >= 250).mean())
            self.last_stats = (round(mean), round(sat * 100), self.marker_exp)
            if sat > 0.10 and self.marker_exp > QR_EXP_MIN:
                self.marker_exp = max(QR_EXP_MIN, int(self.marker_exp * 0.4))    # too bright
            elif mean < 70 and self.marker_exp < QR_EXP_MAX:
                self.marker_exp = min(QR_EXP_MAX, int(self.marker_exp * 2.5))    # too dark
            else:
                break
        return frame

    def grab_color(self, settle=6):
        for _ in range(settle):     # let auto exposure settle / drop stale frames
            self.cap.read()
        ok, frame = self.cap.read()
        if not ok:
            raise RuntimeError("could not read from webcam")
        return frame

    def grab_gray(self, n, stop=None):
        """Average of n frames. Returns None as soon as stop() is true (checked between frames)."""
        for _ in range(2):          # drop stale frames queued in the driver
            if stop and stop():
                return None
            self.cap.read()
        acc = None
        for _ in range(n):
            if stop and stop():
                return None
            ok, frame = self.cap.read()
            if not ok:
                raise RuntimeError("could not read from webcam")
            g = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY).astype(np.float32)
            acc = g if acc is None else acc + g
        return acc / n

    def close(self):
        self.cap.release()


def detect_stars(gray):
    """Return ([(x, y, flux), ...] brightest first, threshold used)."""
    g = cv2.GaussianBlur(gray, (3, 3), 0)
    diff = g - cv2.blur(g, (BLUR_BG, BLUR_BG))
    med = np.median(diff)
    sigma = 1.4826 * np.median(np.abs(diff - med))   # robust noise estimate
    thr = max(SIGMA_K * sigma, MIN_PEAK)

    mask = (diff > thr).astype(np.uint8)
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    stars = []
    for i in range(1, n):
        x, y, w, h, area = stats[i]
        if not MIN_AREA <= area <= MAX_AREA:
            continue
        if max(w, h) / max(1, min(w, h)) > MAX_ELONGATION:
            continue
        patch = diff[y:y + h, x:x + w] * (labels[y:y + h, x:x + w] == i)
        flux = float(patch.sum())
        if flux <= 0:
            continue
        ys, xs = np.mgrid[y:y + h, x:x + w]
        stars.append((float((xs * patch).sum() / flux),     # intensity-weighted centroid
                      float((ys * patch).sum() / flux),
                      flux))
    stars.sort(key=lambda s: -s[2])
    return stars[:MAX_STARS], thr


def motion(prev, cur, shape):
    """Rigid transform between two star lists -> how the sky moved in the image."""
    if len(prev) < MIN_MATCHES or len(cur) < MIN_MATCHES:
        return None
    P = np.array([[s[0], s[1]] for s in prev])
    src, dst, used = [], [], set()
    for s in cur:
        d = np.hypot(P[:, 0] - s[0], P[:, 1] - s[1])
        j = int(np.argmin(d))
        if d[j] < MATCH_RADIUS_PX and j not in used:
            used.add(j)
            src.append(P[j])
            dst.append((s[0], s[1]))
    if len(src) < MIN_MATCHES:
        return None

    M, inliers = cv2.estimateAffinePartial2D(
        np.float32(src), np.float32(dst), method=cv2.RANSAC, ransacReprojThreshold=2.0)
    if M is None or inliers is None or int(inliers.sum()) < MIN_MATCHES:
        return None

    h, w = shape
    cx, cy = w / 2, h / 2
    nx = M[0, 0] * cx + M[0, 1] * cy + M[0, 2]       # where the image center ended up
    ny = M[1, 0] * cx + M[1, 1] * cy + M[1, 2]
    deg_per_px = HFOV_DEG / w
    return {
        "matches": int(inliers.sum()),
        # camera turns right -> stars slide left in the image (dx < 0) -> heading +
        "heading_deg": round(-(nx - cx) * deg_per_px, 3),
        "tilt_deg": round(-(ny - cy) * deg_per_px, 3),          # + = camera pointing up
        "roll_deg": round(math.degrees(math.atan2(M[1, 0], M[0, 0])), 3),
    }


def try_solve(stars, shape):
    """Optional absolute attitude (RA/Dec/Roll) with tetra3, if installed."""
    global _t3
    try:
        if "_t3" not in globals():
            import tetra3
            _t3 = tetra3.Tetra3("default_database")
        h, w = shape
        cents = np.array([[s[1], s[0]] for s in stars[:30]])   # tetra3 wants (y, x)
        sol = _t3.solve_from_centroids(cents, (h, w), fov_estimate=HFOV_DEG, fov_max_error=5)
        if sol and sol.get("RA") is not None:
            return {k: round(float(sol[k]), 3) for k in ("RA", "Dec", "Roll", "FOV")}
    except Exception as e:   # no tetra3 / no database / no solution
        return {"solve_error": str(e)[:80]}
    return None


def annotate(gray, stars, path):
    lo, hi = np.percentile(gray, (1, 99.9))
    img = np.clip((gray - lo) / max(hi - lo, 1) * 255, 0, 255).astype(np.uint8)
    img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    for x, y, _ in stars:
        cv2.circle(img, (int(x), int(y)), 10, (0, 255, 0), 1)
    cv2.putText(img, f"{len(stars)} stars", (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2)
    cv2.imwrite(path, img)


def make_dark(cam):
    print("Cover the lens completely. Capturing master dark...")
    time.sleep(3)
    np.save(DARK_FILE, cam.grab_gray(20))
    print(f"Saved {DARK_FILE}")


def size_cm(box, img_w, distance_m):
    """Approx real size of a detected box from its distance (same math as rover_trigger.py)."""
    focal_px = (img_w / 2) / math.tan(math.radians(HFOV_DEG / 2))
    x1, y1, x2, y2 = box
    k = distance_m / focal_px * 100
    return round((x2 - x1) * k, 1), round((y2 - y1) * k, 1)


def current_scan():
    """LiDAR points matching a photo taken right now, or None if unknown."""
    latest = LATEST_SCAN[0]
    if latest is None or time.time() - latest[0] > SCAN_MAX_AGE_S:
        return None
    return latest[1]


def object_distance(box, img_w, scan):
    """Distance (m) from the LiDAR points inside the horizontal angle of this box, or None."""
    if not scan:
        return None
    focal_px = (img_w / 2) / math.tan(math.radians(HFOV_DEG / 2))
    x1, _, x2, _ = box
    margin = (x2 - x1) * BOX_MARGIN
    left = math.degrees(math.atan2(x1 + margin - img_w / 2, focal_px))
    right = math.degrees(math.atan2(x2 - margin - img_w / 2, focal_px))
    hits = sorted(mm for ang, mm in scan if left <= ang <= right)
    if len(hits) < MIN_LIDAR_HITS:
        return None
    return hits[MIN_LIDAR_HITS - 1] / 1000.0


def listen_for_requests(requests):
    """main.py writes 'DETECT <distance_m>' to our stdin when the LiDAR sees something in front,
    plus 'SPEED <m/s>' and 'SCAN <points>' updates.
    Running alone, pressing Enter requests a detection with unknown distance."""
    for line in sys.stdin:
        parts = line.split()
        if parts and parts[0] == "SPEED":      # speed from the ESP32's drive command
            try:
                ROVER_SPEED[0] = float(parts[1])
            except (IndexError, ValueError):
                pass
            continue
        if parts and parts[0] == "SCAN":       # LiDAR points in front
            try:
                LATEST_SCAN[0] = (time.time(), json.loads(line[5:]))
            except ValueError:
                pass
            continue
        try:
            dist = float(parts[1]) if len(parts) > 1 else None
        except ValueError:
            dist = None
        requests.put(dist)


def run_detection(frame, distance_m, analyze, scan=None):
    """distance_m: FRONT sector distance that triggered this (None when run by hand).
    scan: LiDAR points taken with the photo; each object gets its own distance from them."""
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    os.makedirs(DETECT_DIR, exist_ok=True)
    cv2.imwrite(os.path.join(DETECT_DIR, f"{stamp}_raw.jpg"), frame)
    dist_txt = f"{distance_m:.2f} m" if distance_m else "? m"
    clean = frame.copy() if EMIT_EVENTS else None      # analyze() draws on the frame
    try:
        results = analyze(frame, distance_m, os.path.join(DETECT_DIR, f"{stamp}.jpg"))
    except Exception as e:
        print(f">>> DETECTION error: {e}", flush=True)
        send_package(clean, [])
        return
    if not results:
        print(f">>> DETECTION none at {dist_txt} (no known object) | {stamp}", flush=True)
        send_package(clean, [])
        return
    with open(DETECT_LOG, "a") as log:
        for r in results:
            dist = object_distance(r["box"], frame.shape[1], scan)
            r["distance_m"] = dist                  # this object's own distance, None = unknown
            if dist:
                x1, _, x2, _ = r["box"]
                w = frame.shape[1]
                focal_px = (w / 2) / math.tan(math.radians(HFOV_DEG / 2))
                depth = dist * math.cos(math.atan2((x1 + x2) / 2 - w / 2, focal_px))
                r["size_cm"] = size_cm(r["box"], w, depth)
            r["time"] = stamp
            log.write(json.dumps(r) + "\n")
            size = f" | ~{r['size_cm'][0]}x{r['size_cm'][1]} cm" if "size_cm" in r else ""
            obj_txt = f"{dist:.2f} m" if dist else "? m"
            print(f">>> DETECTION {r['class']} {r['conf']} | {r['color']} | {r['shape']}"
                  f"{size} | {obj_txt}", flush=True)
            if EMIT_EVENTS:
                print("EVT " + json.dumps({"t": "det", "c": str(r["class"])[:24],
                                           "p": int(r["conf"] * 100),
                                           "d": int(dist * 1000) if dist else 0},
                                          separators=(",", ":")), flush=True)
    send_package(clean, results)


def send_package(frame, results):
    """With --link: compressed list + photo for the dashboard; main.py sends the file to the ESP32."""
    if frame is None:
        return
    try:
        import compresion
        blob = compresion.detection_package(frame, results)
        with open(PACKAGE_FILE + ".tmp", "wb") as f:
            f.write(blob)
        os.replace(PACKAGE_FILE + ".tmp", PACKAGE_FILE)
        print("EVT " + json.dumps({"t": "pkg", "k": 1}), flush=True)
    except Exception as e:
        print(f">>> DETECTION package error: {e}", flush=True)


def rover_speed():
    """Current rover speed in m/s (signed). With --link, main.py feeds it from the ESP32."""
    return ROVER_SPEED[0]


def main(debug=False, solve=False, qr=False, detect=False, link=False):
    global EMIT_EVENTS
    EMIT_EVENTS = link
    os.makedirs(OUT_DIR, exist_ok=True)
    requests = queue.Queue()
    if detect or link:       # read stdin from the start: main.py writes to it ~4x/s
        threading.Thread(target=listen_for_requests, args=(requests,), daemon=True).start()
    cam = Camera()
    if "--make-dark" in sys.argv:
        make_dark(cam)
        cam.close()
        return

    tracker, qr_cam = None, None
    if qr:
        import checkpoints
        from checkpoints import CheckpointTracker
        checkpoints.EMIT_EVENTS = link
        tracker = CheckpointTracker(speed_fn=rover_speed)
        if QR_CAM_INDEX is not None:
            qr_cam = Camera(QR_CAM_INDEX, manual=False)

    analyze = None
    if detect:
        try:
            from deteccion import analyze      # loads the YOLO model (needs color_forma.py + .onnx)
            print("Object detection ready (YOLO loaded)", flush=True)
        except Exception as e:
            print(f"Object detection disabled: {e}", flush=True)

    dark = np.load(DARK_FILE) if os.path.exists(DARK_FILE) else None
    print(f"Star tracker running (exp {EXPOSURE_100US / 10:.0f} ms x {STACK_N} frames). CTRL+C to stop.")

    prev, heading, count = None, 0.0, 0
    # A detection request cuts the star exposure short, but never twice in a row:
    # one full cycle (stars, checkpoints, NAV) always runs in between.
    may_interrupt = False

    def detection_waiting():
        return may_interrupt and analyze is not None and not requests.empty()

    def latest_request():
        want, dist = False, None
        while not requests.empty():             # keep only the latest request
            want, dist = True, requests.get()
        return want, dist

    try:
        with open(LOG_FILE, "a") as log:
            while True:
                t0 = time.time()
                gray = cam.grab_gray(STACK_N, stop=detection_waiting)
                if gray is None:                # photo for the detection first, stars afterwards
                    may_interrupt = False
                    _, dist_req = latest_request()
                    if qr_cam is None:
                        frame = cam.grab_marker_frame()
                        scan = current_scan()
                        cam._manual_exposure()
                    else:
                        frame = qr_cam.grab_marker_frame(settle=2)
                        scan = current_scan()
                    cv2.imwrite("ultimo_marker.jpg", frame)
                    run_detection(frame, dist_req, analyze, scan)
                    continue
                if dark is not None and dark.shape == gray.shape:
                    gray = np.clip(gray - dark, 0, None)

                stars, thr = detect_stars(gray)
                stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
                rec = {"time": stamp, "n_stars": len(stars)}

                if prev is not None:
                    m = motion(prev, stars, gray.shape)
                    if m:
                        heading += m["heading_deg"]
                        rec.update(m)
                rec["heading_total_deg"] = round(heading, 2)
                rec["star_lock"] = "matches" in rec

                want_detect, dist_req = latest_request()
                if tracker or want_detect:
                    if qr_cam is None:      # shared camera: short exposure, then back to long
                        frame = cam.grab_marker_frame()
                        scan = current_scan()           # LiDAR points at the moment of the photo
                        cam._manual_exposure()
                        stats = cam.last_stats
                    else:
                        frame = qr_cam.grab_marker_frame(settle=2)
                        scan = current_scan()
                        stats = qr_cam.last_stats
                    cv2.imwrite("ultimo_marker.jpg", frame)     # always the latest, to check by eye
                    if debug:
                        print(f"    marker frame: mean {stats[0]}, saturated {stats[1]}%, "
                              f"exposure {stats[2]}", flush=True)
                        cv2.imwrite(os.path.join(OUT_DIR, f"{stamp}_marker.jpg"), frame)
                    if tracker:
                        rec["pose"] = tracker.update(frame, heading)
                        fix = rec["pose"].get("heading_fix_deg")
                        if fix is not None:     # a known ArUco checkpoint corrected the heading
                            heading = fix
                            rec["heading_total_deg"] = round(heading, 2)
                    if want_detect and analyze:     # after the QR read: analyze draws on the frame
                        run_detection(frame, dist_req, analyze, scan)
                rec["stars"] = [(round(x, 1), round(y, 1), round(f)) for x, y, f in stars[:10]]
                if solve and len(stars) >= 4:
                    rec["solution"] = try_solve(stars, gray.shape)

                pose = rec.get("pose")
                line = (f"{stamp[9:]} | stars {len(stars):2d} | "
                        f"match {rec.get('matches', '-')} | "
                        f"hdg {rec['heading_total_deg']}"
                        + (f" | pos ({pose['x']}, {pose['y']}) m" if pose else ""))
                print(line)
                if link:                        # main.py forwards this to the ESP32 over WiFi
                    p = pose or {}
                    print("NAV " + json.dumps({"t": "nav", "h": int(round(heading * 100)) % 36000,
                                               "x": int(round(p.get("x", 0) * 100)),
                                               "y": int(round(p.get("y", 0) * 100)),
                                               "n": len(stars), "l": int("matches" in rec),
                                               "c": p.get("checkpoint") or ""},
                                              separators=(",", ":")), flush=True)
                if debug:
                    print(f"    thr {thr:.1f} | mean sky {gray.mean():.1f}")
                log.write(json.dumps(rec) + "\n")
                log.flush()

                if debug or count % SAVE_EVERY == 0:
                    annotate(gray, stars, os.path.join(OUT_DIR, f"{stamp}.jpg"))

                prev = stars
                count += 1
                may_interrupt = True
                while time.time() - t0 < INTERVAL_S and not detection_waiting():
                    time.sleep(0.05)
    except KeyboardInterrupt:
        print("\nStopping star tracker...")
    finally:
        cam.close()
        if qr_cam:
            qr_cam.close()


if __name__ == "__main__":
    main(debug="--debug" in sys.argv, solve="--solve" in sys.argv, qr="--qr" in sys.argv,
         detect="--detect" in sys.argv, link="--link" in sys.argv)
