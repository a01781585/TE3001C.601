import sys
import time

import cv2
import numpy as np

from color_forma import color_and_shape

MODEL = "yolo26s.onnx"
IMGSZ = 640
CONF = 0.25
IOU = 0.45
CAMERA_INDEX = 0

COCO = ["person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck",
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

net = cv2.dnn.readNetFromONNX(MODEL)


def capture(path="captura.jpg", cam=CAMERA_INDEX):
    cap = cv2.VideoCapture(cam)
    if not cap.isOpened():
        raise RuntimeError(f"Could not open camera {cam}")
    for _ in range(15):  # let exposure settle
        ok, frame = cap.read()
    cap.release()
    if not ok:
        raise RuntimeError("Could not read frame")
    cv2.imwrite(path, frame)
    return frame


def letterbox(img):
    h, w = img.shape[:2]
    scale = IMGSZ / max(h, w)
    nh, nw = int(round(h * scale)), int(round(w * scale))
    canvas = np.full((IMGSZ, IMGSZ, 3), 114, dtype=np.uint8)
    dy, dx = (IMGSZ - nh) // 2, (IMGSZ - nw) // 2
    canvas[dy:dy + nh, dx:dx + nw] = cv2.resize(img, (nw, nh))
    return canvas, scale, dx, dy


def detect(img):
    canvas, scale, dx, dy = letterbox(img)
    blob = cv2.dnn.blobFromImage(canvas, 1 / 255.0, (IMGSZ, IMGSZ), swapRB=True)
    net.setInput(blob)
    out = net.forward()
    print("output shape:", out.shape)

    boxes, scores, classes = [], [], []
    if out.shape[-1] == 6:  # end-to-end: [1, N, 6] = x1, y1, x2, y2, conf, cls
        for x1, y1, x2, y2, conf, cls in out[0]:
            if conf >= CONF:
                boxes.append([x1, y1, x2 - x1, y2 - y1])
                scores.append(float(conf))
                classes.append(int(cls))
        keep = range(len(boxes))
    else:  # classic: [1, 4 + nc, N] = cx, cy, w, h, class scores
        preds = out[0].T
        cls_scores = preds[:, 4:]
        cls_ids = cls_scores.argmax(axis=1)
        confs = cls_scores.max(axis=1)
        mask = confs >= CONF
        for (cx, cy, w, h), conf, cls in zip(preds[mask, :4], confs[mask], cls_ids[mask]):
            boxes.append([cx - w / 2, cy - h / 2, w, h])
            scores.append(float(conf))
            classes.append(int(cls))
        keep = cv2.dnn.NMSBoxes(boxes, scores, CONF, IOU)
        keep = np.array(keep).flatten() if len(keep) else []

    results = []
    for i in keep:
        x, y, w, h = boxes[i]
        x1, y1 = int((x - dx) / scale), int((y - dy) / scale)
        x2, y2 = int((x + w - dx) / scale), int((y + h - dy) / scale)
        results.append((x1, y1, x2, y2, scores[i], classes[i]))
    return results

def analyze(img=None, distance_m=None, out_path="resultado.jpg"):
    """Run the full webcam pipeline. Returns a list of dicts, one per object."""
    if img is None:
        img = capture()
    t0 = time.time()
    dets = detect(img)
    dt = time.time() - t0

    results = []
    for x1, y1, x2, y2, conf, cls in dets:
        x1, y1 = max(x1, 0), max(y1, 0)
        name = COCO[cls] if cls < len(COCO) else str(cls)
        color, shape, contour = color_and_shape(img[y1:y2, x1:x2])
        results.append({"class": name, "conf": round(conf, 2), "color": color,
                        "shape": shape, "box": (x1, y1, x2, y2), "distance_m": distance_m})

        label = f"{name} {conf:.2f} | {color} | {shape}"
        if contour is not None:
            cv2.drawContours(img, [contour + (x1, y1)], -1, (255, 255, 255), 2)
        cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 0), 2)
        cv2.putText(img, label, (x1, max(y1 - 6, 15)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

    cv2.imwrite(out_path, img)
    print(f"{len(dets)} detections in {dt:.1f}s -> {out_path}")
    return results


if __name__ == "__main__":
    image = cv2.imread(sys.argv[1]) if len(sys.argv) > 1 else None
    for r in analyze(image):
        print(r)