"""Cinemática para la simulación: velocidad de la pinza -> velocidad de las articulaciones.

En Gazebo no existe el driver de Kinova (que hace esto solo en el robot real), así que
lo resolvemos nosotros con el jacobiano:

    v = J(q) · q̇        (velocidad de la pinza a partir de la de las articulaciones)
    q̇ = J⁺ · v          (lo que necesitamos: la inversa)

J⁺ es la pseudoinversa AMORTIGUADA:  J⁺ = Jᵀ (J Jᵀ + λ² I)⁻¹
Cerca de una singularidad J Jᵀ casi no se puede invertir y la pseudoinversa normal daría
velocidades enormes; el término λ² I lo evita a cambio de un pequeño error.

La velocidad angular ω la decide robot_interface: 0 para mantener la orientación,
o la que calcula orientation.py para girar la pinza (horizontal <-> abajo).
Sin rospy: solo PyKDL (cálculo de J y cinemática directa a partir del URDF) y numpy.
"""
import numpy as np
import PyKDL
from kdl_parser_py.urdf import treeFromString


class SimKinematics:
    def __init__(self, urdf_xml, base_link, tip_link, damping):
        ok, tree = treeFromString(urdf_xml)
        if not ok:
            raise RuntimeError("No se pudo leer el URDF")
        self.chain = tree.getChain(base_link, tip_link)
        self.n = self.chain.getNrOfJoints()
        self.damping = damping
        self.jac_solver = PyKDL.ChainJntToJacSolver(self.chain)
        self.fk_solver = PyKDL.ChainFkSolverPos_recursive(self.chain)

        # Nombres de las articulaciones móviles, en orden de la base a la pinza
        self.joint_names = []
        for i in range(self.chain.getNrOfSegments()):
            joint = self.chain.getSegment(i).getJoint()
            # Las fijas se llaman "None" o "Fixed" según la versión de PyKDL
            if joint.getTypeName() not in ("None", "Fixed"):
                self.joint_names.append(joint.getName())

    def _to_kdl(self, q):
        arr = PyKDL.JntArray(self.n)
        for i, value in enumerate(q):
            arr[i] = value
        return arr

    def jacobian(self, q):
        """Jacobiano 6xN (filas: vx, vy, vz, wx, wy, wz) en el frame base."""
        jac = PyKDL.Jacobian(self.n)
        self.jac_solver.JntToJac(self._to_kdl(q), jac)
        return np.array([[jac[r, c] for c in range(self.n)] for r in range(6)])

    def joint_velocities(self, q, v_linear, w_angular):
        """q̇ para mover la pinza a v_linear [m/s] y girarla a w_angular [rad/s] (frame base)."""
        J = self.jacobian(q)
        twist = np.array([v_linear[0], v_linear[1], v_linear[2],
                          w_angular[0], w_angular[1], w_angular[2]])
        lam2 = self.damping ** 2
        return J.T @ np.linalg.solve(J @ J.T + lam2 * np.eye(6), twist)

    def tip_pose(self, q):
        """Cinemática directa: (posición [x, y, z], cuaternión [x, y, z, w]) de la pinza."""
        frame = PyKDL.Frame()
        self.fk_solver.JntToCart(self._to_kdl(q), frame)
        return [frame.p.x(), frame.p.y(), frame.p.z()], list(frame.M.GetQuaternion())
