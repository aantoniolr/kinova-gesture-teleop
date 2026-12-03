"""Capa de seguridad: tres reglas que se aplican justo antes de mandar la velocidad al robot.

Python puro, SIN ROS. La llama robot_interface.py en cada ciclo (100 Hz).

    1. Timeout:      comando viejo o pose desconocida  -> velocidad 0 (también el giro)
    2. Vel. máxima:  si la norma supera el tope        -> se escala (mantiene la dirección)
                     (uno para avanzar, max_speed, y otro para girar, max_angular_speed)
    3. Caja:         en el borde, se anula la componente que saca la pinza de la caja
"""

ZERO = [0.0, 0.0, 0.0]


def _cap(vector, max_norm):
    """Si la norma supera max_norm, escala el vector (misma dirección). Devuelve (vector, ¿se escaló?)."""
    norm = sum(x * x for x in vector) ** 0.5
    if norm > max_norm:
        return [x * max_norm / norm for x in vector], True
    return list(vector), False


def limit(v, w, pose, cmd_age, pose_age, cfg, box):
    """Devuelve (velocidad_segura, giro_seguro, motivo). `motivo` es None si no se tocó nada.

    v:        velocidad pedida [vx, vy, vz] en m/s (frame base del robot)
    w:        giro pedido [wx, wy, wz] en rad/s (frame base del robot)
    pose:     posición actual de la pinza [x, y, z] en m, o None si no se conoce
    cmd_age:  segundos desde que llegó el último comando (None = nunca llegó)
    pose_age: segundos desde que llegó la última pose (None = nunca llegó)
    cfg:      config/safety.yaml
    box:      {'min': [x, y, z], 'max': [x, y, z]}
    """
    # 1) Timeout
    if cmd_age is None or cmd_age > cfg["cmd_timeout_s"]:
        return list(ZERO), list(ZERO), "sin comandos recientes"
    if pose is None or pose_age is None or pose_age > cfg["pose_timeout_s"]:
        return list(ZERO), list(ZERO), "no se conoce la pose del robot"

    v = list(v)
    reason = None

    # 3) Caja de trabajo
    for i in range(3):
        if pose[i] >= box["max"][i] and v[i] > 0:
            v[i] = 0.0
            reason = "borde de la caja de trabajo"
        elif pose[i] <= box["min"][i] and v[i] < 0:
            v[i] = 0.0
            reason = "borde de la caja de trabajo"

    # 2) Velocidad máxima (por norma, para no cambiar la dirección)
    v, capped = _cap(v, cfg["max_speed"])
    if capped:
        reason = reason or "velocidad limitada"
    w, _ = _cap(w, cfg["max_angular_speed"])  # el giro siempre llega al tope al empezar: no se avisa

    return v, w, reason
