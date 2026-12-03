"""Girar la muñeca: llevar la pinza a una orientación objetivo (normal o girada para verter).

Python puro (numpy), SIN ROS. Lo usa robot_interface.py en cada ciclo.

Control proporcional sobre la orientación:
    1. Rotación que falta:  q_err = q_objetivo · q_actual⁻¹   (expresada en el frame base)
    2. Pasarla a eje + ángulo.
    3. ω = ganancia · ángulo · eje   (el tope de velocidad lo pone safety.py)
Cuando la pinza llega al objetivo el ángulo es 0 y ω también: se detiene sola.

Cuaterniones en formato [x, y, z, w] (el mismo que geometry_msgs/Quaternion).
"""
import numpy as np


def quat_multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ])


def quat_conjugate(q):
    return np.array([-q[0], -q[1], -q[2], q[3]])  # inverso de un cuaternión unitario


def rotate_about_tool_axis(q, axis, angle_rad):
    """Orientación q girada `angle_rad` alrededor de `axis`, un eje PROPIO de la pinza (frame de la pinza).

    Multiplicar por la derecha = girar en el frame de la pinza (para verter: su eje longitudinal).
    """
    axis = np.asarray(axis, dtype=float) / np.linalg.norm(axis)
    half = angle_rad / 2.0
    rotation = np.concatenate([axis * np.sin(half), [np.cos(half)]])
    return quat_multiply(np.asarray(q, dtype=float), rotation).tolist()


def angular_velocity(q_current, q_target, gain):
    """Velocidad angular [wx, wy, wz] (rad/s, frame base) para ir de q_current a q_target."""
    q_current = np.asarray(q_current, dtype=float) / np.linalg.norm(q_current)
    q_target = np.asarray(q_target, dtype=float) / np.linalg.norm(q_target)
    q_err = quat_multiply(q_target, quat_conjugate(q_current))
    if q_err[3] < 0:
        q_err = -q_err  # mismo giro, pero por el camino corto

    sin_half = np.linalg.norm(q_err[:3])
    if sin_half < 1e-9:
        return [0.0, 0.0, 0.0]  # ya está en el objetivo
    angle = 2.0 * np.arctan2(sin_half, q_err[3])
    axis = q_err[:3] / sin_half

    return (gain * angle * axis).tolist()


# -----------------------------------------------------------------------------
# Robot real: el driver de kinova-ros NO interpreta twist_angular como velocidad angular ω, sino como
# derivadas de los ángulos de Euler XYZ del firmware (R = Rx(a)·Ry(b)·Rz(c), ver getEulerXYZ en
# kinova_driver/src/kinova_ros_types.cpp). Si se le manda ω tal cual, la pinza gira sobre otro eje.
#
# Relación entre ambas (derivando R = Rx·Ry·Rz):
#     ω = ȧ·x + ḃ·(Rx·y) + ċ·(Rx·Ry·z)  ->  ω = M(a, b)·[ȧ, ḃ, ċ]
#         | 1    0         sin b       |
#     M = | 0    cos a    -sin a·cos b |      (det M = cos b: singular con b = ±90°)
#         | 0    sin a     cos a·cos b |

def euler_xyz(q):
    """Ángulos (a, b, c) de Euler XYZ del firmware Kinova a partir de un cuaternión [x, y, z, w]."""
    qx, qy, qz, qw = q
    a = np.arctan2(2 * qw * qx - 2 * qy * qz, qw * qw - qx * qx - qy * qy + qz * qz)
    b = np.arcsin(np.clip(2 * qw * qy + 2 * qx * qz, -1.0, 1.0))
    c = np.arctan2(2 * qw * qz - 2 * qx * qy, qw * qw + qx * qx - qy * qy - qz * qz)
    return a, b, c


def omega_to_euler_rates(q, omega, min_cos_b=0.1):
    """Velocidad angular ω (frame base) -> derivadas de Euler XYZ [ȧ, ḃ, ċ] para el driver real.

    Cerca de b = ±90° (gimbal lock) la conversión explota: si |cos b| < min_cos_b devuelve None
    y quien llama no gira.
    """
    a, b, _ = euler_xyz(np.asarray(q, dtype=float) / np.linalg.norm(q))
    if abs(np.cos(b)) < min_cos_b:
        return None
    M = np.array([
        [1.0, 0.0, np.sin(b)],
        [0.0, np.cos(a), -np.sin(a) * np.cos(b)],
        [0.0, np.sin(a), np.cos(a) * np.cos(b)],
    ])
    return np.linalg.solve(M, np.asarray(omega, dtype=float)).tolist()
