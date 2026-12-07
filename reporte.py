#!/usr/bin/env python3
"""
reporte.py - builds an HTML mission report from the rover logs.

    python3 reporte.py              # report of the last session
    python3 reporte.py --lista      # list the sessions found in the logs
    python3 reporte.py --sesion 2   # report of one session of that list
    python3 reporte.py --todo       # everything in one report

A session is a stretch of log entries with no pause longer than GAP_S.
Reads path.jsonl, checkpoints.log, checkpoints.json, detecciones.log and capturas/.
Only reads them; the report is written to reportes/ as a single HTML file (photos included).
"""
import argparse
import base64
import html
import json
import math
import os
from datetime import datetime

HERE = os.path.dirname(os.path.abspath(__file__))
OUT_DIR = os.path.join(HERE, "reportes")
GAP_S = 180            # a pause longer than this starts a new session
HFOV_DEG = 70          # same value as star_tracker.py
MAX_PHOTOS = 40        # newest photos embedded in the report
PHOTO_WIDTH = 640      # photos are shrunk to this width when OpenCV is available


def parse_time(stamp):
    return datetime.strptime(stamp, "%Y%m%d_%H%M%S")


def read_jsonl(name):
    """Valid records with a readable "time"; broken lines (power cut) are skipped."""
    path = os.path.join(HERE, name)
    records = []
    if not os.path.exists(path):
        return records
    with open(path, errors="replace") as f:
        for line in f:
            try:
                rec = json.loads(line)
                rec["_t"] = parse_time(rec["time"])
            except (ValueError, KeyError, TypeError):
                continue
            records.append(rec)
    return records


def photo_times():
    folder = os.path.join(HERE, "capturas")
    found = []
    if not os.path.isdir(folder):
        return found
    for name in sorted(os.listdir(folder)):
        if not name.endswith(".jpg") or name.endswith("_raw.jpg"):
            continue
        try:
            t = parse_time(name[:-4])
        except ValueError:
            continue
        found.append({"_t": t, "file": os.path.join(folder, name), "time": name[:-4]})
    return found


def find_sessions(*groups):
    times = sorted(r["_t"] for g in groups for r in g)
    sessions = []
    for t in times:
        if sessions and (t - sessions[-1][1]).total_seconds() <= GAP_S:
            sessions[-1][1] = t
        else:
            sessions.append([t, t])
    return [tuple(s) for s in sessions]


def within(records, span):
    return [r for r in records if span[0] <= r["_t"] <= span[1]]


def path_length(path):
    """Metres travelled by dead reckoning; jumps made by a checkpoint fix are not counted."""
    total = 0.0
    for a, b in zip(path, path[1:]):
        gap = (b["_t"] - a["_t"]).total_seconds()
        if gap <= GAP_S and "relocalized" not in b.get("event", ""):
            total += math.hypot(b["x"] - a["x"], b["y"] - a["y"])
    return total


def locate(det, path):
    """Approximate map position of a detected object, or None."""
    dist, box = det.get("distance_m"), det.get("box")
    if not dist or not box or not path:
        return None
    pose = min(path, key=lambda p: abs((p["_t"] - det["_t"]).total_seconds()))
    if abs((pose["_t"] - det["_t"]).total_seconds()) > 15:
        return None
    width = 1280                                  # star_tracker.WIDTH
    focal = (width / 2) / math.tan(math.radians(HFOV_DEG / 2))
    bearing = math.atan2((box[0] + box[2]) / 2 - width / 2, focal)
    angle = math.radians(pose.get("heading_deg", 0.0)) + bearing
    return pose["x"] + dist * math.sin(angle), pose["y"] + dist * math.cos(angle)


def draw_map(path, checkpoints, objects):
    """SVG with x to the right and y up, same scale on both axes."""
    points = [(p["x"], p["y"]) for p in path]
    points += [(c["x"], c["y"]) for c in checkpoints.values()]
    points += [(o[0], o[1]) for o in objects]
    if not points:
        return "<p>Sin datos de posición en esta sesión.</p>"
    points.append((0.0, 0.0))
    xs, ys = [p[0] for p in points], [p[1] for p in points]
    span = max(max(xs) - min(xs), max(ys) - min(ys), 2.0) * 1.15
    cx, cy = (max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2
    size = 700

    def at(x, y):
        return (size / 2 + (x - cx) / span * size, size / 2 - (y - cy) / span * size)

    out = [f'<svg viewBox="0 0 {size} {size}" class="map" role="img" aria-label="Mapa de la sesión">']
    step = max(1, round(span / 8))
    for k in range(math.floor(cx - span / 2), math.ceil(cx + span / 2) + 1):
        if k % step == 0:
            px = at(k, cy)[0]
            out.append(f'<line x1="{px:.1f}" y1="0" x2="{px:.1f}" y2="{size}" class="grid"/>'
                       f'<text x="{px + 3:.1f}" y="{size - 5}" class="axis">{k} m</text>')
    for k in range(math.floor(cy - span / 2), math.ceil(cy + span / 2) + 1):
        if k % step == 0:
            py = at(cx, k)[1]
            out.append(f'<line x1="0" y1="{py:.1f}" x2="{size}" y2="{py:.1f}" class="grid"/>'
                       f'<text x="4" y="{py - 3:.1f}" class="axis">{k} m</text>')
    if path:
        line = " ".join("%.1f,%.1f" % at(p["x"], p["y"]) for p in path)
        out.append(f'<polyline points="{line}" class="route"/>')
    for name, c in checkpoints.items():
        px, py = at(c["x"], c["y"])
        out.append(f'<rect x="{px - 5:.1f}" y="{py - 5:.1f}" width="10" height="10" class="cp">'
                   f'<title>{html.escape(name)} ({c["x"]}, {c["y"]})</title></rect>')
        if len(checkpoints) <= 8:
            out.append(f'<text x="{px + 8:.1f}" y="{py + 4:.1f}" class="label">{html.escape(name)}</text>')
    for x, y, label in objects:
        px, py = at(x, y)
        out.append(f'<circle cx="{px:.1f}" cy="{py:.1f}" r="5" class="obj">'
                   f'<title>{html.escape(label)}</title></circle>')
    for xy, cls, text in ((path[0] if path else None, "start", "inicio"),
                          (path[-1] if path else None, "end", "fin")):
        if xy:
            px, py = at(xy["x"], xy["y"])
            dy = -10 if cls == "start" else 20
            out.append(f'<circle cx="{px:.1f}" cy="{py:.1f}" r="7" class="{cls}"/>'
                       f'<text x="{px + 8:.1f}" y="{py + dy:.1f}" class="label">{text}</text>')
    out.append("</svg>")
    return "".join(out)


def photo_data(path):
    try:
        import cv2
        img = cv2.imread(path)
        if img is not None and img.shape[1] > PHOTO_WIDTH:
            h = int(img.shape[0] * PHOTO_WIDTH / img.shape[1])
            ok, buf = cv2.imencode(".jpg", cv2.resize(img, (PHOTO_WIDTH, h)),
                                   [cv2.IMWRITE_JPEG_QUALITY, 80])
            if ok:
                return base64.b64encode(buf.tobytes()).decode()
    except ImportError:
        pass
    with open(path, "rb") as f:
        return base64.b64encode(f.read()).decode()


def table(headers, rows, empty):
    if not rows:
        return f"<p>{empty}</p>"
    head = "".join(f"<th>{h}</th>" for h in headers)
    body = "".join("<tr>" + "".join(f"<td>{html.escape(str(v))}</td>" for v in row) + "</tr>"
                   for row in rows)
    return f'<div class="scroll"><table><tr>{head}</tr>{body}</table></div>'


STYLE = """
body{font-family:system-ui,sans-serif;max-width:960px;margin:auto;padding:16px;color:#17202b;background:#fff}
h2{margin-top:32px;border-bottom:1px solid #ccd;padding-bottom:4px}
.cards{display:flex;flex-wrap:wrap;gap:10px}.card{border:1px solid #ccd;border-radius:8px;padding:10px 16px}
.card b{display:block;font-size:1.5em}.scroll{overflow-x:auto}
table{border-collapse:collapse;width:100%}th,td{border-bottom:1px solid #dde;padding:5px 8px;text-align:left}
.map{width:100%;max-width:700px;background:#132941;border-radius:8px}
.grid{stroke:#2c4564;stroke-width:1}.axis{fill:#8fa8c6;font-size:11px}.label{fill:#fff;font-size:13px}
.route{fill:none;stroke:#42d6b0;stroke-width:3}.cp{fill:#ffc857}.obj{fill:#ff6b6b}
.start{fill:none;stroke:#fff;stroke-width:2}.end{fill:#42d6b0}
.photos{display:grid;grid-template-columns:repeat(auto-fill,minmax(280px,1fr));gap:12px}
figure{margin:0}img{width:100%;border-radius:6px}figcaption{font-size:.85em}
"""


def build(span, seconds, path, events, dets, photos, known):
    seen = {e.get("checkpoint") for e in events}
    checkpoints = {n: c for n, c in known.items() if n in seen}
    objects, rows = [], []
    for d in dets:
        pos = locate(d, path)
        if pos:
            objects.append((pos[0], pos[1], f'{d.get("class", "?")} {d["time"][9:]}'))
        size = d.get("size_cm")
        rows.append((d["_t"].strftime("%H:%M:%S"), d.get("class", "?"), d.get("conf", "?"),
                     d.get("color", "?"), d.get("shape", "?"),
                     f'{d["distance_m"]:.2f} m' if d.get("distance_m") else "?",
                     f"{size[0]} x {size[1]} cm" if size else "?"))

    summary = {}
    for d in dets:
        item = summary.setdefault(d.get("class", "?"), [0, 0.0])
        item[0] += 1
        item[1] = max(item[1], d.get("conf", 0.0))
    summary_rows = [(name, n, f"{best:.2f}") for name, (n, best) in
                    sorted(summary.items(), key=lambda kv: -kv[1][0])]
    event_rows = [(e["_t"].strftime("%H:%M:%S"), e.get("checkpoint", "?"),
                   "registrado" if e.get("event") == "registered" else "relocalizado",
                   f'{e.get("distance_m", "?")} m', f'{e.get("correction_m", "?")} m')
                  for e in events]

    cards = [("Duración", f"{seconds // 60} min {seconds % 60} s"),
             ("Recorrido estimado", f"{path_length(path):.2f} m"),
             ("Checkpoints vistos", len(seen)),
             ("Detecciones", len(dets)),
             ("Fotos", len(photos))]

    figures = "".join(
        f'<figure><img loading="lazy" src="data:image/jpeg;base64,{photo_data(p["file"])}" '
        f'alt="captura {p["time"]}"><figcaption>{p["_t"].strftime("%H:%M:%S")}</figcaption></figure>'
        for p in photos[-MAX_PHOTOS:])
    if len(photos) > MAX_PHOTOS:
        figures = f"<p>Se muestran las {MAX_PHOTOS} más recientes.</p>" + figures

    title = f"Reporte de misión {span[0]:%d/%m/%Y %H:%M}"
    return (
        f'<!doctype html><html lang="es"><meta charset="utf-8">'
        f'<meta name="viewport" content="width=device-width,initial-scale=1">'
        f"<title>{title}</title><style>{STYLE}</style><body><h1>{title}</h1>"
        '<div class="cards">'
        + "".join(f'<div class="card">{k}<b>{v}</b></div>' for k, v in cards)
        + "</div><h2>Mapa</h2>" + draw_map(path, checkpoints, objects)
        + "<p>Verde: recorrido. Amarillo: checkpoints. Rojo: objetos. "
          "Las posiciones son estimadas.</p>"
        + "<h2>Resumen de objetos</h2>"
        + table(("Clase", "Veces detectada", "Mejor confianza"), summary_rows, "Ningún objeto.")
        + "<p>Una misma cosa fotografiada varias veces cuenta cada vez.</p>"
        + "<h2>Detecciones</h2>"
        + table(("Hora", "Clase", "Confianza", "Color", "Forma", "Distancia", "Tamaño"), rows,
                "Ningún objeto.")
        + "<h2>Checkpoints</h2>"
        + table(("Hora", "Nombre", "Evento", "Distancia", "Corrección"), event_rows,
                "Ningún checkpoint.")
        + '<h2>Fotos</h2><div class="photos">' + (figures or "<p>Sin fotos.</p>")
        + "</div></body></html>")


def main():
    parser = argparse.ArgumentParser(description="Reporte de misión del rover")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--lista", action="store_true", help="listar las sesiones")
    group.add_argument("--sesion", type=int, help="número de sesión (ver --lista)")
    group.add_argument("--todo", action="store_true", help="todos los registros juntos")
    args = parser.parse_args()

    path = read_jsonl("path.jsonl")
    events = read_jsonl("checkpoints.log")
    dets = read_jsonl("detecciones.log")
    photos = photo_times()
    sessions = find_sessions(path, events, dets, photos)
    if not sessions:
        raise SystemExit("No hay registros todavía.")

    if args.lista:
        for i, s in enumerate(sessions, 1):
            print(f"{i:3d}  {s[0]:%d/%m/%Y %H:%M:%S} - {s[1]:%H:%M:%S} | "
                  f"{len(within(dets, s))} detecciones, {len(within(events, s))} checkpoints, "
                  f"{len(within(photos, s))} fotos")
        return

    if args.todo:
        span = (sessions[0][0], sessions[-1][1])
    else:
        number = len(sessions) if args.sesion is None else args.sesion
        if not 1 <= number <= len(sessions):
            raise SystemExit(f"Sesión fuera de rango (1 a {len(sessions)}).")
        span = sessions[number - 1]

    try:
        with open(os.path.join(HERE, "checkpoints.json")) as f:
            known = json.load(f)
    except (OSError, ValueError):
        known = {}

    chosen = sessions if args.todo else [span]       # pauses between sessions don't count
    seconds = int(sum((end - start).total_seconds() for start, end in chosen))
    page = build(span, seconds, within(path, span), within(events, span), within(dets, span),
                 within(photos, span), known)
    os.makedirs(OUT_DIR, exist_ok=True)
    suffix = "_todo" if args.todo else ""
    out = os.path.join(OUT_DIR, f"reporte_{span[0]:%Y%m%d_%H%M%S}{suffix}.html")
    with open(out, "w", encoding="utf-8") as f:
        f.write(page)
    print(f"Reporte guardado en {out}")


if __name__ == "__main__":
    main()
