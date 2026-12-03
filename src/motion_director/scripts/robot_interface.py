#!/usr/bin/env python3
"""robot_interface: el ÚNICO nodo que le habla al robot. Esconde la diferencia sim / real.

Escucha:  /md/cmd_vel         (geometry_msgs/Twist)  velocidad deseada de la pinza [m/s]
          /md/gripper_closed  (std_msgs/Bool)        true = cerrar, false = abrir
          /md/wrist_angle     (std_msgs/Float32)     giro de la muñeca [grados] respecto de la orientación normal
Ofrece:   /md/robot/home      (std_srvs/Trigger)     volver a la pose home
Publica:  /md/robot/tool_pose (geometry_msgs/PoseStamped)

Antes de mandar cada comando aplica la capa de seguridad (motion_director/safety.py).

Orientación de la pinza (orientation.py calcula el giro que falta):
  - Mover sin girar:
      real -> se manda giro 0 y el propio robot de Kinova mantiene la orientación (como siempre).
      sim  -> nuestro jacobiano inclina un poco la pinza al moverse, así que se CORRIGE en cada
              ciclo hacia la orientación que tenía al empezar a moverla (hold_orientation: true).
  - Muñeca girada (verter): la orientación normal girada /md/wrist_angle grados sobre el eje de la pinza.
    Se gira hasta llegar; en real, al llegar se deja de corregir (giro 0).
  - Real: el driver interpreta el giro como derivadas de Euler XYZ, no como ω: se convierte antes de
    mandarlo (orientation.omega_to_euler_rates; parámetro real.angular_mode).

Backends (parámetro ~backend):
  real -> driver de kinova-ros: PoseVelocity a 100 Hz, action de dedos, servicio home_arm
  sim  -> Gazebo: convierte velocidad cartesiana en articulaciones con el jacobiano
"""
import math
import time

import rospy
from geometry_msgs.msg import PoseStamped, Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32, Float64
from std_srvs.srv import Trigger, TriggerResponse

from motion_director import orientation, safety


# =============================================================================
class RealBackend:
    """Robot real a través del driver de kinova-ros."""

    def __init__(self, robot_type, cfg):
        import actionlib
        from kinova_msgs.msg import PoseVelocity, SetFingersPositionAction, SetFingersPositionGoal
        from kinova_msgs.srv import HomeArm

        self.PoseVelocity = PoseVelocity
        self.FingersGoal = SetFingersPositionGoal
        self.HomeArm = HomeArm
        self.cfg = cfg
        # Código Kinova: el 6.º carácter es el nº de dedos (m1n6s200 -> 2, m1n6s300 -> 3)
        self.n_fingers = int(robot_type[5]) if len(robot_type) > 5 and robot_type[5].isdigit() else 2
        prefix = "/%s_driver" % robot_type

        self.vel_pub = rospy.Publisher(prefix + "/in/cartesian_velocity", PoseVelocity, queue_size=1)
        self.fingers = actionlib.SimpleActionClient(
            prefix + "/fingers_action/finger_positions", SetFingersPositionAction)
        self.home_service = prefix + "/in/home_arm"

        self.pose_msg = None
        self.pose_time = None
        self.homing = False
        rospy.Subscriber(prefix + "/out/tool_pose", PoseStamped, self._on_pose, queue_size=1)

    def _on_pose(self, msg):
        self.pose_msg = msg
        self.pose_time = time.monotonic()

    def is_homing(self):
        return self.homing

    def step(self, v, w, dt):
        if self.homing:
            return  # mientras el driver hace home no le mandamos velocidades
        msg = self.PoseVelocity()
        msg.twist_linear_x, msg.twist_linear_y, msg.twist_linear_z = v
        msg.twist_angular_x, msg.twist_angular_y, msg.twist_angular_z = w
        self.vel_pub.publish(msg)

    def set_gripper(self, closed):
        if not self.fingers.wait_for_server(rospy.Duration(1.0)):
            rospy.logwarn("No responde el action de los dedos")
            return
        value = self.cfg["finger_closed"] if closed else self.cfg["finger_open"]
        goal = self.FingersGoal()
        goal.fingers.finger1 = value
        goal.fingers.finger2 = value
        goal.fingers.finger3 = value if self.n_fingers >= 3 else 0.0
        self.fingers.send_goal(goal)

    def home(self):
        self.homing = True
        try:
            rospy.wait_for_service(self.home_service, timeout=2.0)
            rospy.ServiceProxy(self.home_service, self.HomeArm)()
            return True, "Home completado"
        except Exception as e:  # noqa: BLE001 - informamos cualquier error al que llamó
            return False, "Error en home: %s" % e
        finally:
            self.homing = False

    def pose(self):
        """(posición [x, y, z], cuaternión [x, y, z, w], hora de llegada) o (None, None, None)."""
        if self.pose_msg is None:
            return None, None, None
        p = self.pose_msg.pose.position
        o = self.pose_msg.pose.orientation
        return [p.x, p.y, p.z], [o.x, o.y, o.z, o.w], self.pose_time

    def pose_stamped(self):
        return self.pose_msg


# =============================================================================
class SimBackend:
    """Gazebo: velocidad cartesiana -> posiciones de articulaciones (con el jacobiano)."""

    def __init__(self, robot_type, cfg):
        from motion_director.sim_kinematics import SimKinematics

        self.cfg = cfg
        rospy.loginfo("Esperando /robot_description (¿está corriendo Gazebo?)...")
        while not rospy.has_param("/robot_description") and not rospy.is_shutdown():
            time.sleep(0.5)
        self.kin = SimKinematics(rospy.get_param("/robot_description"),
                                 cfg["base_link"], cfg["tip_link"], cfg["damping"])
        self.names = self.kin.joint_names
        rospy.loginfo("Articulaciones: %s", self.names)

        # m1n6s200_joint_3 -> /m1n6s200/joint_3_position_controller/command
        self.joint_pubs = [
            rospy.Publisher("/%s/joint_%s_position_controller/command" % (robot_type, n.split("_")[-1]),
                            Float64, queue_size=1)
            for n in self.names]
        self.finger_pubs = [
            rospy.Publisher("/%s/finger_%d_position_controller/command" % (robot_type, i),
                            Float64, queue_size=1, latch=True)
            for i in (1, 2)]

        self.q_meas = None      # ángulos medidos (joint_states)
        self.q_time = None
        self.q_cmd = None       # ángulos que mandamos (se integran)
        self.home_target = None
        rospy.Subscriber("/%s/joint_states" % robot_type, JointState, self._on_joints, queue_size=1)

    def _on_joints(self, msg):
        positions = dict(zip(msg.name, msg.position))
        if not all(n in positions for n in self.names):
            return
        self.q_meas = [positions[n] for n in self.names]
        self.q_time = time.monotonic()
        if self.q_cmd is None:
            self.q_cmd = list(self.q_meas)  # arrancamos desde donde está el robot

    def is_homing(self):
        return self.home_target is not None

    def step(self, v, w, dt):
        if self.q_cmd is None:
            return
        max_step = self.cfg["max_joint_speed"] * dt

        if self.home_target is not None:
            # Ir a home: cada articulación se acerca a su objetivo a velocidad limitada
            done = True
            for i, target in enumerate(self.home_target):
                error = target - self.q_cmd[i]
                self.q_cmd[i] += max(-max_step, min(max_step, error))
                if abs(error) > 1e-3:
                    done = False
            if done:
                self.home_target = None
        else:
            qdot = self.kin.joint_velocities(self.q_cmd, v, w)
            # Si alguna articulación supera su tope, escalamos todo (mantiene la dirección)
            biggest = max(abs(x) for x in qdot)
            if biggest > self.cfg["max_joint_speed"]:
                qdot = qdot * (self.cfg["max_joint_speed"] / biggest)
            self.q_cmd = [q + qd * dt for q, qd in zip(self.q_cmd, qdot)]

        for pub, q in zip(self.joint_pubs, self.q_cmd):
            pub.publish(Float64(data=q))

    def set_gripper(self, closed):
        value = self.cfg["finger_closed"] if closed else self.cfg["finger_open"]
        for pub in self.finger_pubs:
            pub.publish(Float64(data=value))

    def home(self):
        if self.q_cmd is None:
            return False, "Todavía no llegaron joint_states"
        self.home_target = list(self.cfg["home_joints"])
        return True, "Volviendo a home"

    def pose(self):
        """(posición [x, y, z], cuaternión [x, y, z, w], hora de llegada) o (None, None, None)."""
        if self.q_meas is None:
            return None, None, None
        position, quat = self.kin.tip_pose(self.q_meas)
        return position, quat, self.q_time

    def pose_stamped(self):
        if self.q_meas is None:
            return None
        position, quat = self.kin.tip_pose(self.q_meas)
        msg = PoseStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = self.cfg["base_link"]
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = position
        (msg.pose.orientation.x, msg.pose.orientation.y,
         msg.pose.orientation.z, msg.pose.orientation.w) = quat
        return msg


# =============================================================================
def main():
    rospy.init_node("robot_interface")
    backend_name = rospy.get_param("~backend", "sim")
    robot_type = rospy.get_param("~robot_type", "m1n6s200")
    rate_hz = rospy.get_param("~rate_hz", 100)
    safety_cfg = rospy.get_param("~safety")
    box = safety_cfg["box"][backend_name]

    if backend_name not in ("real", "sim"):
        raise ValueError("backend tiene que ser 'sim' o 'real', no '%s'" % backend_name)
    backend_cfg = rospy.get_param("~" + backend_name)
    backend = RealBackend(robot_type, backend_cfg) if backend_name == "real" else SimBackend(robot_type, backend_cfg)
    wrist_cfg = rospy.get_param("~wrist")

    last_cmd = {"v": [0.0, 0.0, 0.0], "time": None}
    # Orientación normal (se toma al empezar a mover) y orientación objetivo que se mantiene
    wrist = {"normal": None, "target": None, "turning": False}
    hold_orientation = backend_cfg["hold_orientation"]  # sim: true, real: false (ver arriba)
    # real: cómo entiende el driver el giro ("euler_xyz" = derivadas de Euler; "omega" = mandar ω tal cual)
    euler_rates = backend_name == "real" and backend_cfg.get("angular_mode", "euler_xyz") == "euler_xyz"

    def on_wrist(msg):
        """Nuevo ángulo de muñeca [grados]. Llega seguido mientras se mantiene el OK."""
        if wrist["normal"] is None:
            if msg.data != 0.0:
                rospy.logwarn_throttle(2.0, "Muñeca: primero hay que mover el robot "
                                            "(todavía no hay orientación de referencia)")
            return
        wrist["target"] = orientation.rotate_about_tool_axis(
            wrist["normal"], wrist_cfg["axis"], math.radians(msg.data))
        wrist["turning"] = True

    def on_home(req):
        wrist["normal"] = wrist["target"] = None  # tras home se toma de nuevo la orientación normal
        wrist["turning"] = False
        return TriggerResponse(*backend.home())

    def on_cmd(msg):
        last_cmd["v"] = [msg.linear.x, msg.linear.y, msg.linear.z]
        last_cmd["time"] = time.monotonic()  # hora de llegada (ver corrección 12 de la arquitectura)

    rospy.Subscriber("/md/cmd_vel", Twist, on_cmd, queue_size=1)
    rospy.Subscriber("/md/gripper_closed", Bool, lambda m: backend.set_gripper(m.data), queue_size=1)
    rospy.Subscriber("/md/wrist_angle", Float32, on_wrist, queue_size=1)
    rospy.Service("/md/robot/home", Trigger, on_home)
    pose_pub = rospy.Publisher("/md/robot/tool_pose", PoseStamped, queue_size=1)

    rospy.loginfo("robot_interface listo (backend=%s, robot=%s)", backend_name, robot_type)
    period = 1.0 / rate_hz
    next_tick = time.monotonic()
    last_reason = "inicio"
    pose_counter = 0

    while not rospy.is_shutdown():
        now = time.monotonic()
        position, quat, pose_time = backend.pose()
        cmd_age = None if last_cmd["time"] is None else now - last_cmd["time"]
        pose_age = None if pose_time is None else now - pose_time

        # Al empezar a mover (primer comando), guardar la orientación normal y mantenerla
        cmd_fresh = cmd_age is not None and cmd_age < safety_cfg["cmd_timeout_s"]
        if wrist["normal"] is None and quat is not None and cmd_fresh and not backend.is_homing():
            wrist["normal"] = wrist["target"] = quat

        # Giro que falta para llegar a la orientación objetivo (si se está girando la muñeca,
        # o siempre en sim para que la pinza no se incline al moverse)
        w = [0.0, 0.0, 0.0]
        if wrist["target"] is not None and quat is not None and (hold_orientation or wrist["turning"]):
            w = orientation.angular_velocity(quat, wrist["target"], wrist_cfg["gain"])
            remaining = math.sqrt(sum(x * x for x in w)) / wrist_cfg["gain"]  # ángulo que falta [rad]
            if remaining < math.radians(2):  # llegó
                wrist["turning"] = False
                if not hold_orientation:
                    w = [0.0, 0.0, 0.0]

        v, w, reason = safety.limit(last_cmd["v"], w, position, cmd_age, pose_age, safety_cfg, box)
        if euler_rates and any(w):
            rates = orientation.omega_to_euler_rates(quat, w)
            if rates is None:
                w = [0.0, 0.0, 0.0]
                reason = reason or "muneca: orientacion singular (Euler b = 90°), no se gira"
            else:
                w = rates
        if reason != last_reason:
            if reason:
                rospy.loginfo("Seguridad: %s", reason)
            last_reason = reason

        backend.step(v, w, period)

        pose_counter += 1
        if pose_counter % 5 == 0:  # la pose a 20 Hz alcanza
            msg = backend.pose_stamped()
            if msg is not None:
                pose_pub.publish(msg)

        next_tick += period
        time.sleep(max(0.0, next_tick - time.monotonic()))


if __name__ == "__main__":
    main()
