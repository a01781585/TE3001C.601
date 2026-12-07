import cv2
import numpy as np

COLORS = {
    "Rojo": [((0, 100, 100), (10, 255, 255)), ((170, 100, 100), (179, 255, 255))],
    "Naranja": [((11, 100, 100), (19, 255, 255))],
    "Amarillo": [((20, 100, 100), (35, 255, 255))],
    "Verde": [((40, 70, 70), (85, 255, 255))],
    "Azul": [((90, 70, 70), (130, 255, 255))],
    "Morado": [((131, 70, 70), (169, 255, 255))],
}
KERNEL = np.ones((5, 5), np.uint8)
MIN_FRACTION = 0.15  # color must cover at least 15% of the box


def color_mask(hsv, ranges):
    mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
    for lo, hi in ranges:
        mask |= cv2.inRange(hsv, np.array(lo), np.array(hi))
    return cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL)


def detect_shape(contour):
    perimeter = cv2.arcLength(contour, True)
    approx = cv2.approxPolyDP(contour, 0.04 * perimeter, True)
    v = len(approx)
    if v == 3:
        return "Triangulo"
    if v == 4:
        _, _, w, h = cv2.boundingRect(approx)
        return "Cuadrado" if 0.95 <= w / float(h) <= 1.05 else "Rectangulo"
    if v == 5:
        return "Pentagono"
    if v >= 8:
        return "Circulo"
    return "Irregular"


def achromatic(hsv):
    s, v = np.median(hsv[:, :, 1]), np.median(hsv[:, :, 2])
    if v < 50:
        return "Negro"
    if s < 40:
        return "Blanco" if v > 180 else "Gris"
    return "Otro"


def color_and_shape(crop_bgr):
    """Return (color, shape, contour) for an object crop."""
    if crop_bgr.size == 0:
        return "?", "?", None
    hsv = cv2.cvtColor(crop_bgr, cv2.COLOR_BGR2HSV)
    total = hsv.shape[0] * hsv.shape[1]

    best, best_mask, best_frac = None, None, 0.0
    for name, ranges in COLORS.items():
        mask = color_mask(hsv, ranges)
        frac = cv2.countNonZero(mask) / total
        if frac > best_frac:
            best, best_mask, best_frac = name, mask, frac

    if best_frac < MIN_FRACTION:
        gray = cv2.cvtColor(crop_bgr, cv2.COLOR_BGR2GRAY)
        _, best_mask = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        best = achromatic(hsv)

    contours, _ = cv2.findContours(best_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    contours = [c for c in contours if cv2.contourArea(c) > 0.05 * total]
    if not contours:
        return best, "?", None
    biggest = max(contours, key=cv2.contourArea)
    return best, detect_shape(biggest), biggest