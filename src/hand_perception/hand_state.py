"""HandState: lo que el programa de la mano le manda a ROS. Igual para todos los sensores.

Tiene los mismos campos que motion_director/msg/HandState.msg.

Frame común de la mano (cada sensor convierte al suyo):
    x = hacia la derecha del usuario
    y = hacia arriba
    z = hacia adelante (alejándose del cuerpo, "ir a agarrar")
"""
from dataclasses import asdict, dataclass


@dataclass
class HandState:
    stamp: float = 0.0          # hora de captura [s]
    hand_present: bool = False
    x: float = 0.0              # [m]
    y: float = 0.0              # [m]
    z: float = 0.0              # [m] (solo válido si has_depth)
    has_depth: bool = False
    pinch: float = 0.0          # 0 separados .. 1 pulgar e índice tocándose
    fist: float = 0.0           # 0 mano abierta .. 1 puño
    peace: float = 0.0          # 0 .. 1 gesto de la paz (V) -> home
    ok: float = 0.0             # 0 .. 1 pulgar arriba -> girar la muñeca (circle: mantenerlo; roll: dirección del pulgar)
    circle: float = 0.0         # 0 .. 1 pulgar e índice en círculo (criterio laxo: sirve para MANTENER el OK)
    roll: float = 0.0           # [rad] inclinación de la mano: 0 = vertical, + = girada a la derecha del usuario

    def to_dict(self):
        return asdict(self)
