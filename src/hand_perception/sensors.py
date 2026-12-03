"""Sensores de mano intercambiables. Todos tienen la misma interfaz:

    sensor.read() -> (HandState, imagen_bgr_o_None)   o None cuando no hay más datos
    sensor.close()

Cada sensor convierte a su manera al frame común de la mano (ver hand_state.py):
    x = derecha del usuario, y = arriba, z = adelante (alejándose del cuerpo)

Para agregar un sensor nuevo: una clase con read() y close(), y una línea en make_sensor().
"""
import math
import time

import cv2
import numpy as np

from hand_state import HandState


def make_sensor(name, cfg):
    if name == "webcam":
        return WebcamSensor(cfg)
    if name == "kinect":
        return KinectSensor(cfg)
    if name == "leap":
        return LeapSensor(cfg)
    raise ValueError("Sensor desconocido: %s" % name)


# =============================================================================
class WebcamSensor:
    """Webcam: solo x, y (sin profundidad). Para desarrollar sin la Kinect.

    No sabemos a qué distancia está la mano, así que suponemos `assumed_distance_m` para
    pasar de píxeles a metros (aproximado, alcanza para probar).
    """

    def __init__(self, cfg):
        from landmarks import HandDetector
        c = cfg["webcam"]
        self.cap = cv2.VideoCapture(c["camera_index"])
        if not self.cap.isOpened():
            raise RuntimeError("No se pudo abrir la webcam %s" % c["camera_index"])
        self.detector = HandDetector(cfg["mediapipe"])
        self.distance = c["assumed_distance_m"]
        self.hfov = math.radians(c["hfov_deg"])

    def read(self):
        ok, bgr = self.cap.read()
        if not ok:
            return None
        t = time.time()
        height, width = bgr.shape[:2]
        points = self.detector.detect(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), t)
        if points is None:
            return HandState(stamp=t), bgr
        (u, v), g = self.detector.features(points)
        _draw(bgr, points)

        # Píxeles -> metros a la distancia supuesta (modelo pinhole: f = (W/2) / tan(hfov/2))
        f = (width / 2) / math.tan(self.hfov / 2)
        x_cam = (u - width / 2) * self.distance / f
        y_cam = (v - height / 2) * self.distance / f
        # La cámara mira al usuario: derecha de la imagen = izquierda del usuario; y de imagen hacia abajo
        state = HandState(stamp=t, hand_present=True, x=-x_cam, y=-y_cam, z=0.0, has_depth=False,
                          **_gestures(g, mirrored=False))
        return state, bgr

    def close(self):
        self.cap.release()


# =============================================================================
class KinectSensor:
    """Kinect v2 con libfreenect2: MediaPipe en la imagen a color + profundidad real de la palma.

    Pasos:
      1. Registro color <-> profundidad (las dos cámaras están en lugares distintos):
         libfreenect2 da `bigdepth`, la profundidad para cada píxel de la imagen a color.
      2. MediaPipe encuentra la palma (u, v) en la imagen a color.
      3. Profundidad Z = MEDIANA de un parche alrededor de (u, v) (un solo píxel es muy ruidoso).
      4. Modelo pinhole: X = (u - cx) * Z / fx,  Y = (v - cy) * Z / fy.
    """

    def __init__(self, cfg):
        from pylibfreenect2 import (Frame, FrameType, Freenect2, Registration,
                                    SyncMultiFrameListener)
        from landmarks import HandDetector

        self.cfg = cfg["kinect"]
        self.detector = HandDetector(cfg["mediapipe"])
        self.Frame = Frame

        try:
            from pylibfreenect2 import OpenGLPacketPipeline
            pipeline = OpenGLPacketPipeline()
        except ImportError:
            from pylibfreenect2 import CpuPacketPipeline
            pipeline = CpuPacketPipeline()

        self.fn = Freenect2()
        if self.fn.enumerateDevices() == 0:
            raise RuntimeError("No se encontró ninguna Kinect (¿USB 3.0? ¿reglas udev?)")
        serial = self.fn.getDeviceSerialNumber(0)
        self.device = self.fn.openDevice(serial, pipeline=pipeline)
        self.listener = SyncMultiFrameListener(FrameType.Color | FrameType.Depth)
        self.device.setColorFrameListener(self.listener)
        self.device.setIrAndDepthFrameListener(self.listener)
        self.device.start()

        self.registration = Registration(self.device.getIrCameraParams(),
                                         self.device.getColorCameraParams())
        color_params = self.device.getColorCameraParams()
        self.fx, self.fy = color_params.fx, color_params.fy
        self.cx, self.cy = color_params.cx, color_params.cy
        self.undistorted = Frame(512, 424, 4)
        self.registered = Frame(512, 424, 4)
        self.bigdepth = Frame(1920, 1082, 4)

    def read(self):
        frames = self.listener.waitForNewFrame()
        t = time.time()
        color, depth = frames["color"], frames["depth"]
        self.registration.apply(color, depth, self.undistorted, self.registered,
                                bigdepth=self.bigdepth)
        bgr = cv2.cvtColor(color.asarray(), cv2.COLOR_BGRA2BGR)  # copia: ya podemos liberar el frame
        # bigdepth tiene una fila extra arriba y abajo -> nos quedamos con 1080 filas, en mm
        depth_mm = self.bigdepth.asarray(np.float32)[1:-1, :].copy()
        self.listener.release(frames)

        if self.cfg["mirror"]:
            bgr = cv2.flip(bgr, 1)
            depth_mm = cv2.flip(depth_mm, 1)

        # MediaPipe sobre una imagen más chica (más rápido); los puntos vuelven en píxeles de la grande
        scale = self.cfg["detect_width"] / bgr.shape[1]
        small = cv2.resize(bgr, None, fx=scale, fy=scale)
        points = self.detector.detect(cv2.cvtColor(small, cv2.COLOR_BGR2RGB), t)
        if points is None:
            return HandState(stamp=t), bgr
        points = [(u / scale, v / scale) for u, v in points]
        (u, v), g = self.detector.features(points)
        _draw(bgr, points)

        z_cam = _median_depth(depth_mm, u, v, self.cfg["depth_patch_px"])
        if z_cam is None:
            return HandState(stamp=t), bgr  # sin profundidad válida en la palma: como si no hubiera mano

        cx = (bgr.shape[1] - 1 - self.cx) if self.cfg["mirror"] else self.cx
        x_cam = (u - cx) * z_cam / self.fx
        y_cam = (v - self.cy) * z_cam / self.fy
        # La Kinect mira al usuario: su derecha es la izquierda del usuario, y de imagen va hacia abajo,
        # y acercar la mano a la Kinect (ir hacia adelante) hace bajar la profundidad.
        state = HandState(stamp=t, hand_present=True, x=-x_cam, y=-y_cam, z=-z_cam, has_depth=True,
                          **_gestures(g, mirrored=self.cfg["mirror"]))
        return state, bgr

    def close(self):
        self.device.stop()
        self.device.close()


def _gestures(g, mirrored):
    """Gestos de landmarks -> campos de HandState. La inclinación pasa al frame de la mano:
    positivo = mano girada hacia la DERECHA DEL USUARIO. La cámara mira al usuario, así que sin
    espejo la derecha de la imagen es su izquierda (mismo cambio de signo que en x)."""
    roll = g["roll_img"] if mirrored else -g["roll_img"]
    return {"pinch": g["pinch"], "fist": g["fist"], "peace": g["peace"], "ok": g["ok"], "circle": g["circle"], "roll": roll}


def _median_depth(depth_mm, u, v, half):
    """Mediana de la profundidad válida en un cuadrado de lado 2*half alrededor de (u, v). En metros."""
    height, width = depth_mm.shape
    u, v = int(round(u)), int(round(v))
    patch = depth_mm[max(0, v - half):min(height, v + half), max(0, u - half):min(width, u + half)]
    valid = patch[np.isfinite(patch) & (patch > 0)]
    if valid.size < 5:
        return None
    return float(np.median(valid)) / 1000.0


# =============================================================================
class LeapSensor:
    """Leap Motion (SDK Ultraleap Gemini + leapc-python-bindings).

    Leap ya da la palma, el pellizco y el puño. Con la Leap sobre la mesa mirando hacia arriba:
    x Leap = derecha del usuario, y Leap = arriba, z Leap = hacia el usuario (en mm).
    """

    def __init__(self, cfg):
        import threading
        import leap

        self.latest = HandState()
        self.lock = threading.Lock()
        sensor = self

        class Listener(leap.Listener):
            def on_tracking_event(self, event):
                t = time.time()
                if not event.hands:
                    state = HandState(stamp=t)
                else:
                    hand = event.hands[0]
                    p = hand.palm.position
                    state = HandState(stamp=t, hand_present=True,
                                      x=p.x / 1000.0, y=p.y / 1000.0, z=-p.z / 1000.0,
                                      has_depth=True,
                                      pinch=float(hand.pinch_strength), fist=float(hand.grab_strength))
                with sensor.lock:
                    sensor.latest = state

        self.connection = leap.Connection()
        self.connection.add_listener(Listener())
        self._ctx = self.connection.open()
        self._ctx.__enter__()
        self.connection.set_tracking_mode(leap.TrackingMode.Desktop)
        self.period = 1.0 / cfg["leap"]["rate_hz"]

    def read(self):
        time.sleep(self.period)
        with self.lock:
            return self.latest, None

    def close(self):
        self._ctx.__exit__(None, None, None)


# =============================================================================
def _draw(bgr, points):
    for u, v in points:
        cv2.circle(bgr, (int(u), int(v)), 4, (0, 255, 0), -1)
