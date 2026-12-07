#!/usr/bin/env python3
"""
compresion.py - packs detections (list + photo) and the mission report into a few KB for LoRa.
The dashboard on the PC unpacks them (same format, keep both in step).

    header  >2sBBIHI : "RZ", version, kind (1 detection, 2 report), unix time, data length, data CRC32
    data    detection: u8 count + 14 bytes per object | report: zlib-compressed compact JSON
    rest    detection only: 160x90 WebP photo (JPEG if this OpenCV cannot write WebP)

    python3 compresion.py      # sizes of the report built from the logs in this folder
"""
import json
import os
import struct
import time
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
HEADER = ">2sBBIHI"
RECORD = ">BBBBHHH4B"
DETECTION, REPORT = 1, 2
MAX_BYTES = 8192                # the ESP32 reserves this much per package
MAX_OBJECTS = 20
PHOTO_SIZE = (160, 90)
PHOTO_QUALITY = 30

CLASSES = ["person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck",
           "boat", "traffic light", "fire hydrant", "stop sign", "parking meter", "bench",
           "bird", "cat", "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra",
           "giraffe", "backpack", "umbrella", "handbag", "tie", "suitcase", "frisbee",
           "skis", "snowboard", "sports ball", "kite", "baseball bat", "baseball glove",
           "skateboard", "surfboard", "tennis racket", "bottle", "wine glass", "cup",
           "fork", "knife", "spoon", "bowl", "banana", "apple", "sandwich", "orange",
           "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair", "couch",
           "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse",
           "remote", "keyboard", "cell phone", "microwave", "oven", "toaster", "sink",
           "refrigerator", "book", "clock", "vase", "scissors", "teddy bear",
           "hair drier", "toothbrush"]
COLORS = ["?", "Rojo", "Naranja", "Amarillo", "Verde", "Azul", "Morado", "Negro", "Blanco", "Gris", "Otro"]
SHAPES = ["?", "Triangulo", "Cuadrado", "Rectangulo", "Pentagono", "Circulo", "Irregular"]


def pack(kind, data, photo=b"", when=None):
    head = struct.pack(HEADER, b"RZ", 1, kind, int(when or time.time()), len(data), zlib.crc32(data))
    return head + data + photo


def _index(table, value, missing=0):
    return table.index(value) if value in table else missing


def _u16(value):
    return max(0, min(65535, int(round(value or 0))))


def pack_objects(results, width, height):
    chosen = sorted(results, key=lambda r: -r.get("conf", 0))[:MAX_OBJECTS]
    data = bytes([len(chosen)])
    for r in chosen:
        x1, y1, x2, y2 = r["box"]
        box = [max(0, min(255, int(round(v * 255 / size))))
               for v, size in ((x1, width), (y1, height), (x2, width), (y2, height))]
        cm = r.get("size_cm") or (0, 0)
        data += struct.pack(RECORD, _index(CLASSES, r.get("class"), 255),
                            max(0, min(100, int(round(r.get("conf", 0) * 100)))),
                            _index(COLORS, r.get("color")), _index(SHAPES, r.get("shape")),
                            _u16((r.get("distance_m") or 0) * 1000), _u16(cm[0] * 10), _u16(cm[1] * 10), *box)
    return data


def encode_photo(frame, size=PHOTO_SIZE, quality=PHOTO_QUALITY):
    import cv2
    small = cv2.resize(frame, size, interpolation=cv2.INTER_AREA)
    for ext, flag in ((".webp", cv2.IMWRITE_WEBP_QUALITY), (".jpg", cv2.IMWRITE_JPEG_QUALITY)):
        try:
            ok, buf = cv2.imencode(ext, small, [flag, quality])
        except cv2.error:
            continue
        if ok:
            return buf.tobytes()
    raise RuntimeError("cannot compress the photo")


def detection_package(frame, results, when=None):
    """frame: the photo WITHOUT boxes drawn on it; results: dicts from deteccion.analyze()."""
    height, width = frame.shape[:2]
    data = pack_objects(results, width, height)
    for size, quality in ((PHOTO_SIZE, PHOTO_QUALITY), (PHOTO_SIZE, 15), ((128, 72), 10)):
        blob = pack(DETECTION, data, encode_photo(frame, size, quality), when)
        if len(blob) <= MAX_BYTES:
            return blob
    return pack(DETECTION, data, b"", when)


def report_package(folder=HERE):
    """Compact version of reporte.py for the last session (data only, no photos)."""
    import reporte
    reporte.HERE = folder
    path, events = reporte.read_jsonl("path.jsonl"), reporte.read_jsonl("checkpoints.log")
    dets, photos = reporte.read_jsonl("detecciones.log"), reporte.photo_times()
    sessions = reporte.find_sessions(path, events, dets, photos)
    if not sessions:
        data = zlib.compress(b'{"empty":1}', 9)
        return pack(REPORT, data)
    span = sessions[-1]
    path, events = reporte.within(path, span), reporte.within(events, span)
    dets, photos = reporte.within(dets, span), reporte.within(photos, span)
    try:
        with open(os.path.join(folder, "checkpoints.json")) as f:
            known = json.load(f)
    except (OSError, ValueError):
        known = {}

    def offset(rec):
        return int((rec["_t"] - span[0]).total_seconds())

    def cm(value):
        return int(round((value or 0) * 100))

    seen = sorted({e.get("checkpoint") for e in events if e.get("checkpoint") in known})
    for points, objects, marks in ((200, 60, 40), (120, 40, 30), (60, 25, 20), (30, 12, 10), (10, 5, 5)):
        step = max(1, -(-len(path) // points))
        route = path[::step] + ([path[-1]] if path and (len(path) - 1) % step else [])
        report = {
            "s": int(span[0].timestamp()), "d": int((span[1] - span[0]).total_seconds()),
            "m": cm(reporte.path_length(path)), "n": [len(dets), len(events), len(photos)],
            "p": [[cm(p.get("x")), cm(p.get("y"))] for p in route],
            "c": {n[:12]: [cm(known[n]["x"]), cm(known[n]["y"])] for n in seen[:marks]},
            "o": [[offset(d), str(d.get("class", "?"))[:20], int(round(d.get("conf", 0) * 100)),
                   str(d.get("color", "?"))[:10], str(d.get("shape", "?"))[:12],
                   int(round((d.get("distance_m") or 0) * 1000))] for d in dets[-objects:]],
            "e": [[offset(e), str(e.get("checkpoint", "?"))[:12], int(e.get("event") == "registered"),
                   cm(e.get("distance_m")), cm(e.get("correction_m"))] for e in events[-marks:]],
        }
        raw = json.dumps(report, separators=(",", ":")).encode()
        blob = pack(REPORT, zlib.compress(raw, 9))
        if len(blob) <= MAX_BYTES:
            return blob
    raise RuntimeError("report too big")


if __name__ == "__main__":
    blob = report_package()
    raw = zlib.decompress(blob[struct.calcsize(HEADER):])
    print(f"report: {len(raw)} bytes of data -> {len(blob)} bytes to send")
