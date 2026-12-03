"""MediaPipe Hands: imagen -> 21 puntos de la mano -> palma, pellizco y puño.

Lo usan la webcam y la Kinect (la Leap ya da estos valores directamente).

Puntos de MediaPipe que usamos:
    0 = muñeca, 4 = punta del pulgar, 8 = punta del índice,
    5, 9, 13, 17 = nudillos, 12, 16, 20 = puntas de medio, anular y meñique
Las notas (pinch, fist, peace, ok) van de 0 a 1; los umbrales están en config.yaml.
"""
import math
import os
import urllib.request

import mediapipe as mp
from mediapipe.tasks import python as mp_tasks
from mediapipe.tasks.python import vision

MODEL_URL = ("https://storage.googleapis.com/mediapipe-models/hand_landmarker/"
             "hand_landmarker/float16/1/hand_landmarker.task")
MODEL_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "models", "hand_landmarker.task")

# La "palma" es el promedio de muñeca y nudillos: NO incluye pulgar ni índice,
# así no se mueve cuando pellizcamos.
PALM_POINTS = (0, 5, 9, 13, 17)


def _clip01(value):
    return max(0.0, min(1.0, value))


class HandDetector:
    def __init__(self, cfg):
        """cfg: sección 'mediapipe' de config.yaml."""
        self.cfg = cfg
        if not os.path.exists(MODEL_PATH):
            os.makedirs(os.path.dirname(MODEL_PATH), exist_ok=True)
            print("Descargando modelo de MediaPipe a", MODEL_PATH)
            urllib.request.urlretrieve(MODEL_URL, MODEL_PATH)
        options = vision.HandLandmarkerOptions(
            base_options=mp_tasks.BaseOptions(model_asset_path=MODEL_PATH),
            running_mode=vision.RunningMode.VIDEO,
            num_hands=1,
            min_hand_detection_confidence=cfg["min_detection_confidence"],
            min_tracking_confidence=cfg["min_tracking_confidence"],
        )
        self.landmarker = vision.HandLandmarker.create_from_options(options)
        self.last_ms = 0
        self.debug = {}

    def detect(self, rgb_image, t):
        """Devuelve los 21 puntos en píxeles [(u, v), ...] o None si no hay mano.

        rgb_image: imagen RGB (numpy, alto x ancho x 3). t: tiempo [s].
        """
        height, width = rgb_image.shape[:2]
        ms = max(int(t * 1000), self.last_ms + 1)  # MediaPipe exige tiempos crecientes
        self.last_ms = ms
        image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb_image)
        result = self.landmarker.detect_for_video(image, ms)
        if not result.hand_landmarks:
            return None
        return [(lm.x * width, lm.y * height) for lm in result.hand_landmarks[0]]

    def features(self, points):
        """De los 21 puntos (en píxeles) -> (palma_uv, gestos).

        gestos = {pinch, fist, peace, ok (pulgar arriba), circle (mantenerlo): notas 0..1; roll_img: dirección del pulgar en la imagen [rad],
                  0 = pulgar hacia arriba, positivo = girada hacia la DERECHA DE LA IMAGEN}
        Cada sensor pasa roll_img al frame de la mano (la cámara mira al usuario: puede ir en espejo).

        Las distancias se dividen por el tamaño de la mano (muñeca -> nudillo del medio),
        así no dependen de lo cerca que esté la mano de la cámara.
        """
        c = self.cfg

        def dist(a, b):
            return ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2) ** 0.5

        palm = (sum(points[i][0] for i in PALM_POINTS) / len(PALM_POINTS),
                sum(points[i][1] for i in PALM_POINTS) / len(PALM_POINTS))
        size = max(dist(points[0], points[9]), 1e-6)

        # Pellizco: distancia pulgar-índice
        d_pinch = dist(points[4], points[8]) / size
        pinch = _clip01((c["pinch_open"] - d_pinch) / (c["pinch_open"] - c["pinch_closed"]))

        # Puño: qué tan cerca están las puntas de medio, anular y meñique de la palma.
        # (No usamos el índice: al pellizcar se dobla y daría un falso puño.)
     
        wrist = points[0]

        def curl(tip, knuckle):  # 0 = dedo estirado, 1 = doblado
            ratio = dist(points[tip], wrist) / max(dist(points[knuckle], wrist), 1e-6)
            return _clip01((c["fist_open"] - ratio) / (c["fist_open"] - c["fist_closed"]))

        index, middle, ring, little = curl(8, 5), curl(12, 9), curl(16, 13), curl(20, 17)
        fist = min(middle, ring, little)

        # Al cerrar el puño el pulgar queda pegado al índice y pinch sube a 1 aunque no sea un pellizco.
        # Un pellizco solo cuenta con el resto de la mano abierta: cuanto más puño, menos pellizco.
        pinch_raw = pinch
        not_fist = _clip01((c["pinch_fist_block"] - fist) / (c["pinch_fist_block"] - c["pinch_fist_free"]))
        pinch = min(pinch_raw, not_fist)

        # Pulgar arriba -> girar la muñeca: los cuatro dedos doblados y el pulgar estirado, lejos del índice
        # (en el puño normal la punta del pulgar queda pegada a la falange media del índice, punto 6).
        # Pulgar e índice no se tocan: no se puede confundir con el pellizco ni abrir la pinza al formarlo.
        # Se publica en los campos ok/circle de HandState (ok = empezar el giro, circle = mantenerlo).
        thumb_out = dist(points[4], points[6]) / size
        thumb = _clip01((thumb_out - c["thumb_in"]) / (c["thumb_out"] - c["thumb_in"]))
        curled = min(index, middle, ring, little)
        ok = min(thumb, curled)
        # Para MANTENERLO basta con menos (al inclinar la mano la detección empeora): pulgar algo fuera
        # y la mano sin abrirse (medio, anular y meñique doblados a medias).
        thumb_loose = _clip01((thumb_out - c["thumb_in"]) / (c["thumb_hold"] - c["thumb_in"]))
        circle = min(thumb_loose, _clip01(2.0 * min(middle, ring, little)))
        # El pulgar arriba no es un puño (el puño es el hombre muerto): cuanto más pulgar fuera, menos puño
        fist = min(fist, 1.0 - thumb_loose)
        # Ángulo del giro: dirección del pulgar, base (2) -> punta (4); v de imagen crece hacia abajo.
        # 0 = pulgar hacia arriba, positivo = hacia la DERECHA DE LA IMAGEN.
        roll_img = math.atan2(points[4][0] - points[2][0], points[2][1] - points[4][1])

        # Paz (V) -> volver a home. Se exigen las tres cosas a la vez (el mínimo de las tres notas):
        #   1. índice y medio estirados; anular y meñique doblados
        shape = min(1.0 - index, 1.0 - middle, ring, little)
        #   2. índice y medio SEPARADOS en V: hueco entre las puntas medido en "longitudes de índice"
        #      (sin esto, dos dedos estirados pero juntos también contaban como paz)
        finger_len = max(dist(points[5], points[8]), 1e-6)
        gap = dist(points[8], points[12]) / finger_len
        spread = _clip01((gap - c["peace_gap_min"]) / (c["peace_gap_full"] - c["peace_gap_min"]))
        #   3. puntas de pulgar, anular y meñique juntas (el pulgar sujeta los dedos doblados)
        tucked_pts = (points[4], points[16], points[20])
        spread_tucked = max(dist(a, b) for a in tucked_pts for b in tucked_pts) / size
        tucked = _clip01((c["peace_tuck_open"] - spread_tucked) / (c["peace_tuck_open"] - c["peace_tuck_closed"]))

        peace = min(shape, spread, tucked)
        # Valores crudos para ajustar los umbrales (main.py --debug los dibuja)
        self.debug = {"pinch_raw": pinch_raw, "V": gap, "recog": spread_tucked,
                      "pulgar": thumb_out, "ok": ok, "circulo": circle, "giro": math.degrees(roll_img)}
        return palm, {"pinch": pinch, "fist": fist, "peace": peace, "ok": ok, "circle": circle, "roll_img": roll_img}
