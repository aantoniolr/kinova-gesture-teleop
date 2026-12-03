"""Panel que se dibuja al lado de la imagen de la cámara.

    ┌────────────────────────┐
    │ CONTROLANDO / PARADO   │  cabecera con el estado (color de fondo)
    │ Pinza CERRADA  Muneca  │  estado de la pinza (y de la muñeca si está activada)
    │  ┌──────┐  ┌┐          │  CONTROLANDO: vista X/Y (círculo = zona muerta) y barra Z
    │  │  ·   │  ││          │  PARADO: instrucciones y barra de enganche
    │  └──────┘  └┘          │
    │ [████░░] Paz -> HOME   │  paz: barra de progreso; OK: indicador del giro de la muñeca
    │ Puno: parar | V: home  │  recordatorio de gestos
    └────────────────────────┘
Punto verde = el robot no se mueve en ese eje; rojo = se mueve.

Los datos vienen de teleop_node por el topic /md/teleop_display (JSON). Todo en metros.
OpenCV no dibuja tildes: los textos van sin acentos.
"""
import cv2
import numpy as np

WIDTH = 340          # ancho del panel [px]
MIN_HEIGHT = 540
RANGE_M = 0.15       # la vista muestra ±15 cm alrededor del centro
HALF = 95            # medio lado de la vista X/Y [px]

# Colores BGR
GREEN, RED, AMBER = (60, 200, 60), (60, 60, 230), (0, 170, 255)
GRAY, LIGHT, WHITE = (110, 110, 110), (190, 190, 190), (255, 255, 255)
BG, HEADER_ON, HEADER_OFF = (30, 30, 30), (40, 120, 40), (40, 40, 150)


def draw_panel(height, info):
    """Devuelve una imagen (height x WIDTH) con el panel. `info` es el dict de TeleopLogic.display()."""
    h = max(height, MIN_HEIGHT)
    panel = np.full((h, WIDTH, 3), BG, np.uint8)

    if info is None:
        _header(panel, "SIN CONEXION", (70, 70, 70))
        _text(panel, "No llegan datos de teleop_node", 15, 100, LIGHT, 0.55)
        return panel

    controlling = info["state"] == "CONTROLANDO"
    _header(panel, "CONTROLANDO" if controlling else "PARADO", HEADER_ON if controlling else HEADER_OFF)
    _status_row(panel, info, 98)

    if controlling and info.get("offset") is not None:
        _xy_view(panel, info, cx=20 + HALF, cy=135 + HALF)
        _z_bar(panel, info, bx=255, cy=135 + HALF)
    else:
        _text(panel, "Mano abierta y quieta", 15, 160, WHITE, 0.65)
        _text(panel, "para empezar", 15, 190, WHITE, 0.65)
        _bar(panel, 15, 215, info.get("engage", 0.0), GREEN)

    # Barras de gestos mantenidos (solo mientras se hacen)
    y = h - 115
    if info.get("peace_done"):
        _text(panel, "Volviendo a HOME...", 15, y + 20, AMBER, 0.65)
    elif info.get("peace_progress", 0.0) > 0:
        _text(panel, "Paz: volver a HOME", 15, y, LIGHT, 0.55)
        _bar(panel, 15, y + 10, info["peace_progress"], AMBER)
    elif info.get("ok_active"):
        _text(panel, "Pulgar: girando muneca", 15, y, LIGHT, 0.55)
        _wrist_gauge(panel, 15, y + 10, info["wrist_angle"], info.get("wrist_max", 90.0))

    # Recordatorio de gestos
    cv2.line(panel, (0, h - 50), (WIDTH, h - 50), (60, 60, 60), 1)
    _text(panel, "Puno: parar   Pellizco: pinza", 15, h - 28, GRAY, 0.5)
    _text(panel, "Pulgar arriba: muneca   V 1 s: home" if info.get("wrist_enabled") else "V (paz) 1 s: home",
          15, h - 8, GRAY, 0.5)
    return panel


# --------------------------------------------------------------------------- piezas
def _header(panel, title, color):
    cv2.rectangle(panel, (0, 0), (WIDTH, 60), color, -1)
    _text(panel, title, 15, 42, WHITE, 1.0, 2)


def _status_row(panel, info, y):
    closed = info.get("gripper_closed", False)
    _chip(panel, 15, y, "Pinza", "CERRADA" if closed else "ABIERTA", AMBER if closed else LIGHT)
    if info.get("wrist_enabled"):
        angle = info.get("wrist_angle", 0.0)
        rotated = abs(angle) >= 1.0
        _chip(panel, 180, y, "Muneca", "%+.0f" % angle if rotated else "NORMAL", AMBER if rotated else LIGHT)


def _chip(panel, x, y, label, value, color):
    _text(panel, label, x, y, GRAY, 0.5)
    _text(panel, value, x + 8 + _width(label, 0.5), y, color, 0.6, 2)


def _xy_view(panel, info, cx, cy):
    dx, dy, _ = info["offset"]
    scale = HALF / RANGE_M  # px por metro
    cv2.rectangle(panel, (cx - HALF, cy - HALF), (cx + HALF, cy + HALF), GRAY, 1)
    cv2.circle(panel, (cx, cy), int(info["deadzone_xy"] * scale), LIGHT, 1, cv2.LINE_AA)
    cv2.drawMarker(panel, (cx, cy), GRAY, cv2.MARKER_CROSS, 12)
    inside = (dx * dx + dy * dy) ** 0.5 <= info["deadzone_xy"]
    px = cx - int(np.clip(dx * scale, -HALF, HALF))  # x de la mano va en sentido contrario al de la pantalla
    py = cy - int(np.clip(dy * scale, -HALF, HALF))  # arriba en la pantalla = mano arriba
    cv2.circle(panel, (px, py), 9, GREEN if inside else RED, -1, cv2.LINE_AA)
    _text(panel, "lados / arriba-abajo", cx - HALF, cy + HALF + 22, GRAY, 0.45)


def _z_bar(panel, info, bx, cy):
    scale = HALF / RANGE_M
    cv2.rectangle(panel, (bx, cy - HALF), (bx + 40, cy + HALF), GRAY, 1)
    _text(panel, "adelante", bx - 12, cy - HALF - 8, GRAY, 0.45)
    _text(panel, "atras", bx + 2, cy + HALF + 22, GRAY, 0.45)
    if not info["has_depth"]:
        _text(panel, "sin Z", bx - 2, cy + 5, GRAY, 0.5)
        return
    stop, start = int(info["z_stop"] * scale), int(info["z_start"] * scale)
    cv2.rectangle(panel, (bx + 1, cy - stop), (bx + 39, cy + stop), (40, 80, 40), -1)
    for sign in (-1, 1):
        cv2.line(panel, (bx, cy + sign * start), (bx + 40, cy + sign * start), RED, 1)
    pz = cy - int(np.clip(info["offset"][2] * scale, -HALF, HALF))
    cv2.circle(panel, (bx + 20, pz), 9, GREEN if info["z_dir"] == 0 else RED, -1, cv2.LINE_AA)


def _wrist_gauge(panel, x, y, angle, max_angle, width=WIDTH - 30, height=18):
    """Barra centrada: el centro es la muñeca normal; se rellena hacia el lado al que gira."""
    mid = x + width // 2
    cv2.rectangle(panel, (x, y), (x + width, y + height), GRAY, 1)
    end = mid + int((width // 2 - 1) * max(-1.0, min(1.0, angle / max_angle)))
    cv2.rectangle(panel, (min(mid, end), y + 1), (max(mid, end), y + height - 1), AMBER, -1)
    cv2.line(panel, (mid, y - 4), (mid, y + height + 4), LIGHT, 1)
    _text(panel, "%+.0f grados" % angle, mid - 40, y + height + 22, WHITE, 0.55)


def _bar(panel, x, y, fraction, color, width=WIDTH - 30, height=18):
    cv2.rectangle(panel, (x, y), (x + width, y + height), GRAY, 1)
    cv2.rectangle(panel, (x + 1, y + 1), (x + 1 + int((width - 2) * fraction), y + height - 1), color, -1)


def _text(img, text, x, y, color, size=0.7, thickness=1):
    cv2.putText(img, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, size, color, thickness, cv2.LINE_AA)


def _width(text, size, thickness=1):
    return cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, size, thickness)[0][0]
