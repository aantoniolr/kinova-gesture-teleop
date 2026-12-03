"""Lógica de teleoperación: estado de la mano -> velocidad de la pinza.

Python puro, SIN ROS: lo usa teleop_node.py (que solo conecta topics).

Uso:
    logic = TeleopLogic(cfg)              # cfg = contenido de config/teleop.yaml
    logic.update(hand, t)                 # cada vez que llega un HandState (~30 Hz)
    out = logic.command(t)                # a 100 Hz -> Command(velocity, gripper_closed, wrist_angle_deg, state)
    info = logic.display(t)               # lo que dibuja el panel de la pantalla (centro, mano, estado)

`hand` es un dict con: hand_present, x, y, z, has_depth, pinch, fist, peace, ok, circle, roll.
`t` es el tiempo en segundos (lo pasa quien llama).

Centro: al mostrar la mano abierta y quieta se guarda la posición como CENTRO. El puño (o sacar la
mano) frena todo; al volver a abrirla quieta se guarda un centro NUEVO donde esté la mano.

Mano -> velocidad (joystick: mano corrida y quieta = el robot sigue moviéndose):
    - X/Y (costados, arriba/abajo): proporcional, con zona muerta CIRCULAR de radio deadzone_xy_m.
    - Z (adelante/atrás): interruptor con histéresis. Alejarse del centro más de z_start_m -> velocidad
      fija z_speed en esa dirección; volver a menos de z_stop_m -> frena. (La profundidad de la propia
      mano es difícil de calcular a ojo: así alcanza con "volver más o menos a donde estaba".)

Pellizco (palma de frente): al SOLTARLO abre/cierra la pinza. Mientras dura, el robot no se mueve.

Pulgar arriba (resto de dedos doblados) -> muñeca (verter). En el código se llama "OK" (campos ok/circle):
    - mientras se mantiene, SOLO gira la muñeca: ni traslación, ni pinza, ni puño, ni paz;
    - la muñeca sigue la dirección del pulgar: hacia arriba = muñeca normal; inclinado a un lado =
      muñeca girada hacia ese lado (con zona muerta y tope wrist_max_deg);
    - funciona también en PARADO (el gesto se forma desde un puño, que para el control). Si se estaba
      controlando antes de ese puño, al soltar el giro se vuelve a CONTROLANDO sin enganchar de nuevo;
    - para EMPEZAR hace falta el gesto completo (ok); para MANTENERLO basta con menos (circle), y solo
      se suelta si se pierde más de ok_release_s seguidos;
    - al soltarlo la muñeca se queda en ese ángulo (para enderezarla: pulgar hacia arriba, o home)
      y, si estaba controlando, el centro pasa a ser donde está la mano, para que el robot no arranque solo.
"""
import math
from collections import namedtuple

PARADO = "PARADO"
CONTROLANDO = "CONTROLANDO"

_AXIS_INDEX = {"x": 0, "y": 1, "z": 2}

Command = namedtuple("Command", ["velocity", "gripper_closed", "wrist_angle_deg", "state"])


def parse_axes(axes_cfg):
    """{'robot_x': '-x', ...} -> [(índice_eje_mano, signo), ...] para robot x, y, z."""
    result = []
    for name in ("robot_x", "robot_y", "robot_z"):
        text = str(axes_cfg[name]).strip()
        if text == "0":
            result.append((None, 0.0))
            continue
        sign = -1.0 if text.startswith("-") else 1.0
        result.append((_AXIS_INDEX[text[-1]], sign))
    return result


def deadzone_circle(dx, dy, radius):
    """Zona muerta circular continua: dentro del círculo vale 0; fuera, se le resta el radio (sin salto)."""
    r = (dx * dx + dy * dy) ** 0.5
    if r <= radius:
        return 0.0, 0.0
    scale = (r - radius) / r
    return dx * scale, dy * scale


def _distance(a, b):
    return sum((ai - bi) ** 2 for ai, bi in zip(a, b)) ** 0.5


class TeleopLogic:
    def __init__(self, cfg):
        self.cfg = cfg
        self.axes = parse_axes(cfg["axes"])
        self.state = PARADO
        self.gripper_closed = False
        self.wrist_angle = 0.0    # [grados] giro de la muñeca respecto de la orientación normal (verter)

        self.filtered = None      # posición filtrada de la palma
        self.reference = None     # CENTRO: posición guardada al enganchar
        self.z_dir = 0            # Z como interruptor: -1 retrocede, 0 quieto, +1 avanza
        self.has_depth = False
        self.present = False      # ¿el último mensaje traía mano?
        self.last_seen = None     # última vez que se vio la mano

        self.still_anchor = None  # para detectar "mano quieta" antes de enganchar
        self.still_since = None

        self.pinching = False
        self.pinch_start = None
        self.last_pinch_end = float("-inf")
        self.ok_since = None       # desde cuándo se ve el OK (None = no se ve)
        self.ok_active = False     # OK confirmado: la muñeca sigue a la mano
        self.ok_lost_since = None  # desde cuándo pulgar e índice están separados (margen para soltar)
        self.fist_paused = False   # el puño paró un control en marcha: al soltar el giro se reanuda
        self.resume_after_ok = False
        self.roll_filtered = 0.0   # inclinación de la mano filtrada [rad]
        self.peace_since = None    # desde cuándo se mantiene el gesto de la paz
        self.peace_done = False    # ya se pidió home con este gesto: hay que deshacerlo para pedir otro
        self.home_requests = 0     # contador: teleop_node llama a home cada vez que sube
        self.freeze_until = float("-inf")  # no mover hasta aquí (rebotes justo después de un gesto)

    # ------------------------------------------------------------------ entrada
    def update(self, hand, t):
        """Procesa un HandState nuevo."""
        cfg = self.cfg
        self.present = bool(hand["hand_present"])
        if not self.present:
            self._check_lost(t)
            return

        self.last_seen = t
        # Modo giro (OK): mientras dure, SOLO gira la muñeca. Ni paz, ni puño, ni pinza, ni traslación
        # (al inclinar la mano MediaPipe ve falsos puños/paces que no deben colarse).
        in_ok = self.ok_since is not None
        if not in_ok and self._update_peace(hand, t):
            return
        self.has_depth = bool(hand["has_depth"])
        p = [hand["x"], hand["y"], hand["z"]]

        # Filtro EMA (media móvil exponencial)
        a = cfg["filter_alpha"]
        if self.filtered is None:
            self.filtered = p
        else:
            self.filtered = [a * pi + (1 - a) * fi for pi, fi in zip(p, self.filtered)]

        if in_ok:
            self._update_ok(hand, t)  # al soltar el OK, _end_ok congela un rato: no hay pellizco fantasma
            return

        # Puño = hombre muerto
        if hand["fist"] >= cfg["fist_threshold"]:
            # Puño -> pulgar arriba es la transición natural para girar: se recuerda que se estaba controlando
            paused = self.fist_paused or self.state == CONTROLANDO
            self._stop()
            self.fist_paused = paused
            return

        if self._update_ok(hand, t):
            return
        if self.state == PARADO:
            self._try_engage(hand, t)
        else:
            self._update_pinch(hand, t)
            self._update_z_switch()

    # ------------------------------------------------------------------ salida
    def command(self, t):
        """Velocidad de la pinza (frame del robot), pinza cerrada, ángulo de la muñeca y estado del control."""
        self._check_lost(t)
        zero = [0.0, 0.0, 0.0]
        moving_allowed = (
            self.state == CONTROLANDO
            and self.present
            and not self.pinching
            and self.ok_since is None
            and t >= self.freeze_until
        )
        if not moving_allowed:
            return Command(zero, self.gripper_closed, self.wrist_angle, self.state)

        cfg = self.cfg
        d = [f - r for f, r in zip(self.filtered, self.reference)]
        dx, dy = deadzone_circle(d[0], d[1], cfg["deadzone_xy_m"])
        v_hand = [cfg["gain"] * dx, cfg["gain"] * dy, self.z_dir * cfg["z_speed"]]

        v_robot = []
        for index, sign in self.axes:
            v_robot.append(0.0 if index is None else sign * v_hand[index])
        return Command(v_robot, self.gripper_closed, self.wrist_angle, self.state)

    def display(self, t):
        """Lo que dibuja el panel: estado, mano respecto del centro y umbrales (todo en metros)."""
        cfg = self.cfg
        info = {"state": self.state, "deadzone_xy": cfg["deadzone_xy_m"],
                "z_start": cfg["z_start_m"], "z_stop": cfg["z_stop_m"],
                "has_depth": self.has_depth, "z_dir": self.z_dir, "offset": None, "engage": 0.0,
                "gripper_closed": self.gripper_closed,
                "wrist_enabled": bool(cfg.get("wrist_enabled", True)), "wrist_angle": self.wrist_angle,
                "wrist_max": cfg.get("wrist_max_deg", 90.0), "ok_active": self.ok_active,
                "peace_progress": 0.0, "peace_done": self.peace_done}
        # Barra de progreso: cuánto falta para que la paz mantenida haga efecto (0..1)
        if self.peace_since is not None:
            info["peace_progress"] = min(1.0, (t - self.peace_since) / cfg.get("peace_hold_s", 1.0))
        if self.state == CONTROLANDO and self.filtered is not None:
            info["offset"] = [f - r for f, r in zip(self.filtered, self.reference)]
        elif self.still_anchor is not None:
            # PARADO con la mano abierta y quieta: cuánto falta para enganchar (0..1)
            info["engage"] = min(1.0, (t - self.still_since) / cfg["engage_still_time_s"])
        return info

    # ------------------------------------------------------------------ internos
    def _try_engage(self, hand, t):
        """PARADO -> CONTROLANDO si la mano está abierta y quieta un rato."""
        cfg = self.cfg
        is_open = hand["fist"] < cfg["engage_max_fist"] and hand["pinch"] < cfg["pinch_off"]
        if not is_open:
            self.still_anchor = None
            return
        if self.still_anchor is None or _distance(self.filtered, self.still_anchor) > cfg["engage_still_radius_m"]:
            self.still_anchor = list(self.filtered)
            self.still_since = t
            return
        if t - self.still_since >= cfg["engage_still_time_s"]:
            self.state = CONTROLANDO
            self.fist_paused = False
            self.reference = list(self.filtered)  # nuevo CENTRO
            self.still_anchor = None
            self.pinching = False
            self.z_dir = 0

    def _update_z_switch(self):
        """Z como interruptor con histéresis (arranca a z_start_m, frena al volver a z_stop_m)."""
        cfg = self.cfg
        if not self.has_depth:
            self.z_dir = 0
            return
        dz = self.filtered[2] - self.reference[2]
        if abs(dz) > cfg["z_start_m"]:
            self.z_dir = 1 if dz > 0 else -1
        elif abs(dz) < cfg["z_stop_m"]:
            self.z_dir = 0
        # entre z_stop_m y z_start_m: se mantiene lo que venía haciendo (histéresis)

    def _update_ok(self, hand, t):
        """Pulgar arriba -> la muñeca sigue la dirección del pulgar. True mientras dura el gesto."""
        cfg = self.cfg
        if not cfg.get("wrist_enabled", True):
            return False
        if self.ok_since is None:
            if hand.get("ok", 0.0) < cfg["ok_on"]:
                return False
            self.ok_since = t  # empieza: hace falta el gesto completo
            self.resume_after_ok = self.state == CONTROLANDO or self.fist_paused
            self.fist_paused = False
            self.ok_lost_since = None
            self.roll_filtered = hand["roll"]
        elif hand.get("circle", 0.0) < cfg["ok_hold"]:
            # Ya empezado, solo se mira que pulgar e índice sigan juntos. Separados: margen antes de soltar
            if self.ok_lost_since is None:
                self.ok_lost_since = t
            if t - self.ok_lost_since >= cfg["ok_release_s"]:
                self._end_ok(t)
                return False
            return True  # dentro del margen: todo quieto, la muñeca no cambia
        else:
            self.ok_lost_since = None

        # Mientras se forma el OK pulgar e índice se tocan: un pellizco empezado NO cuenta
        if self.pinching:
            self.pinching = False
            self.last_pinch_end = t
        self.z_dir = 0
        a = cfg["filter_alpha"]
        self.roll_filtered = a * hand["roll"] + (1 - a) * self.roll_filtered
        if t - self.ok_since < cfg["ok_min_s"]:
            return True  # confirmando que es un OK (no un parpadeo): quieto pero sin girar todavía

        self.ok_active = True
        degrees = math.degrees(self.roll_filtered)
        beyond = max(0.0, abs(degrees) - cfg["wrist_deadzone_deg"])  # zona muerta continua (sin salto)
        angle = math.copysign(beyond, degrees) * cfg["wrist_gain"] * cfg["wrist_sign"]
        self.wrist_angle = max(-cfg["wrist_max_deg"], min(cfg["wrist_max_deg"], angle))
        return True

    def _end_ok(self, t):
        """Fin del OK: centro nuevo donde está la mano (la mano se desplaza al girarla) y un rato quieto."""
        self.ok_since = None
        self.ok_active = False
        self.ok_lost_since = None
        if self.resume_after_ok and self.filtered is not None:
            self.state = CONTROLANDO  # se vuelve a controlar sin enganchar de nuevo
            self.reference = list(self.filtered)
        self.last_pinch_end = t  # al abrir el círculo no debe empezar un pellizco
        self.freeze_until = t + self.cfg["pinch_freeze_s"]

    def _update_pinch(self, hand, t):
        """Pellizco = abrir/cerrar la pinza al soltarlo. Con histéresis y antirrebote."""
        cfg = self.cfg
        if not self.pinching:
            recently = t - self.last_pinch_end < cfg.get("pinch_cooldown_s", 0.0)
            if hand["pinch"] >= cfg["pinch_on"] and not recently:
                # Empieza un pellizco: se actúa al soltarlo (por si acaba siendo un OK)
                self.pinching = True
                self.pinch_start = t
            return

        if hand["pinch"] <= cfg["pinch_off"]:
            self.pinching = False
            self.last_pinch_end = t
            # Abrir/cerrar, salvo que haya sido un parpadeo de la señal (más corto que pinch_min_s)
            if t - self.pinch_start >= cfg.get("pinch_min_s", 0.0):
                self.gripper_closed = not self.gripper_closed
            self.freeze_until = t + cfg["pinch_freeze_s"]

    def _update_peace(self, hand, t):
        """Gesto de la paz mantenido peace_hold_s -> PARADO y pedir home. True si el gesto está activo."""
        cfg = self.cfg
        if hand.get("peace", 0.0) < cfg.get("peace_on", 0.8):
            self.peace_since = None
            self.peace_done = False
            return False
        if self.peace_since is None:
            self.peace_since = t
        self._stop()  # mientras se hace la V el robot no se mueve
        if not self.peace_done and t - self.peace_since >= cfg.get("peace_hold_s", 1.0):
            self.peace_done = True
            self.home_requests += 1
            self.wrist_angle = 0.0  # home deja la muñeca en su orientación normal
        return True

    def _check_lost(self, t):
        """Sin mano (o sin mensajes) durante más de lost_timeout_s -> PARADO."""
        if self.last_seen is None or t - self.last_seen > self.cfg["lost_timeout_s"]:
            self._stop()
            self.filtered = None

    def _stop(self):
        self.state = PARADO
        self.reference = None
        self.still_anchor = None
        self.pinching = False
        self.ok_since = None
        self.ok_active = False
        self.z_dir = 0
        self.fist_paused = False  # perder la mano o la paz: hay que volver a enganchar
        self.resume_after_ok = False
