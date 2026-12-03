"""Tests de orientation.py (sin ROS):  python3 -m pytest test/  o  python3 test/test_orientation.py"""
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from motion_director import orientation  # noqa: E402


def euler_xyz_to_quat(a, b, c):
    """Copia de EulerXYZ2Quaternion de kinova_driver (kinova_ros_types.cpp)."""
    sx, cx = np.sin(a / 2), np.cos(a / 2)
    sy, cy = np.sin(b / 2), np.cos(b / 2)
    sz, cz = np.sin(c / 2), np.cos(c / 2)
    return np.array([sx * cy * cz + cx * sy * sz,
                     -sx * cy * sz + cx * sy * cz,
                     sx * sy * cz + cx * cy * sz,
                     -sx * sy * sz + cx * cy * cz])


class EulerRatesTest(unittest.TestCase):
    def setUp(self):
        self.rng = np.random.default_rng(0)

    def random_angles(self):
        # b lejos de ±90° (ahí la conversión se niega a girar)
        return self.rng.uniform(-3, 3), self.rng.uniform(-1.3, 1.3), self.rng.uniform(-3, 3)

    def test_euler_roundtrip(self):
        for _ in range(200):
            angles = self.random_angles()
            got = orientation.euler_xyz(euler_xyz_to_quat(*angles))
            np.testing.assert_allclose(got, angles, atol=1e-9)

    def test_rates_produce_requested_omega(self):
        """Integrar las derivadas de Euler un dt pequeño tiene que girar ω·dt en el frame base."""
        dt = 1e-6
        for _ in range(200):
            angles = np.array(self.random_angles())
            omega = self.rng.uniform(-1, 1, 3)
            q0 = euler_xyz_to_quat(*angles)
            rates = orientation.omega_to_euler_rates(q0, omega)
            q1 = euler_xyz_to_quat(*(angles + np.array(rates) * dt))
            # la misma función que usa el control: ω que lleva de q0 a q1 en 1 s, dividido por dt
            got = np.array(orientation.angular_velocity(q0, q1, 1.0)) / dt
            np.testing.assert_allclose(got, omega, atol=1e-4)

    def test_gimbal_lock_refuses(self):
        q = euler_xyz_to_quat(0.3, np.pi / 2 - 0.01, 0.2)
        self.assertIsNone(orientation.omega_to_euler_rates(q, [0.1, 0.0, 0.0]))

    def test_tool_axis_rotation_converges(self):
        """Control proporcional + conversión: girar 90° sobre el eje de la pinza llega al objetivo."""
        angles = np.array([2.8, 0.4, -1.1])
        q_target = orientation.rotate_about_tool_axis(euler_xyz_to_quat(*angles), [0, 0, 1], np.pi / 2)
        dt = 0.01
        for _ in range(1000):
            q = euler_xyz_to_quat(*angles)
            w = orientation.angular_velocity(q, q_target, 1.5)
            angles = angles + np.array(orientation.omega_to_euler_rates(q, w)) * dt
        remaining = np.linalg.norm(orientation.angular_velocity(euler_xyz_to_quat(*angles), q_target, 1.0))
        self.assertLess(remaining, np.radians(0.5))


if __name__ == "__main__":
    unittest.main()
