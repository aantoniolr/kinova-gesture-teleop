#!/usr/bin/env python3
"""teleop_node: mano -> comandos para el robot.

Escucha:  /md/hand_state      (motion_director/HandState, ~30 Hz, viene del host por rosbridge)
Publica:  /md/cmd_vel         (geometry_msgs/Twist, 100 Hz, frame base del robot) SOLO mientras
                              está CONTROLANDO. En PARADO deja de publicar y robot_interface,
                              por la regla de timeout, para todo (también el giro de la muñeca).
          /md/gripper_closed  (std_msgs/Bool, latched, solo cuando cambia)
          /md/wrist_angle     (std_msgs/Float32, latched, solo cuando cambia: giro de la muñeca [grados]
                              respecto de la orientación normal; lo controla el pulgar arriba)
          /md/teleop_state    (std_msgs/String, latched: PARADO / CONTROLANDO)
          /md/teleop_display  (std_msgs/String con JSON, 20 Hz): centro, mano y umbrales para el panel
                              que dibuja hand_perception/main.py en la pantalla de la cámara

Toda la lógica está en motion_director/teleop_logic.py (sin ROS). Este archivo solo conecta topics.
Parámetros: config/teleop.yaml.
"""
import json
import threading
import time

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger

from motion_director.msg import HandState
from motion_director.teleop_logic import CONTROLANDO, TeleopLogic


def main():
    rospy.init_node("teleop_node")
    cfg = rospy.get_param("~")
    logic = TeleopLogic(cfg)
    lock = threading.Lock()

    def on_hand(msg):
        hand = {
            "hand_present": msg.hand_present,
            "x": msg.x, "y": msg.y, "z": msg.z,
            "has_depth": msg.has_depth,
            "pinch": msg.pinch, "fist": msg.fist, "peace": msg.peace,
            "ok": msg.ok, "circle": msg.circle, "roll": msg.roll,
        }
        with lock:
            # Hora de LLEGADA (reloj del contenedor), no msg.stamp: en sim el reloj de ROS es el de Gazebo.
            logic.update(hand, time.monotonic())

    rospy.Subscriber("/md/hand_state", HandState, on_hand, queue_size=1)
    vel_pub = rospy.Publisher("/md/cmd_vel", Twist, queue_size=1)
    gripper_pub = rospy.Publisher("/md/gripper_closed", Bool, queue_size=1, latch=True)
    wrist_pub = rospy.Publisher("/md/wrist_angle", Float32, queue_size=1, latch=True)
    state_pub = rospy.Publisher("/md/teleop_state", String, queue_size=1, latch=True)
    display_pub = rospy.Publisher("/md/teleop_display", String, queue_size=1)

    last_gripper = None
    last_wrist = 0.0  # empieza sin girar; solo se publica cuando cambia (al arrancar no se gira nada)
    last_ok = False
    last_state = None
    last_home_requests = 0
    home_srv = rospy.ServiceProxy("/md/robot/home", Trigger)

    def call_home():
        try:
            res = home_srv()
            rospy.loginfo("Home: %s", res.message)
        except rospy.ServiceException as e:
            rospy.logwarn("Home falló: %s", e)

    period = 1.0 / cfg.get("rate_hz", 100)
    next_tick = time.monotonic()
    tick = 0
    rospy.loginfo("teleop_node listo. Mostrá la mano abierta y quieta para empezar a controlar.")

    while not rospy.is_shutdown():
        now = time.monotonic()
        with lock:
            v, gripper_closed, wrist_angle, state = logic.command(now)
            ok_active = logic.ok_active
            wrist_mode = logic.ok_since is not None  # pulgar arriba (también desde PARADO)
            info = logic.display(now) if tick % 5 == 0 else None
            home_requests = logic.home_requests
        tick += 1
        if info is not None:  # 100 Hz / 5 = 20 Hz alcanza para el panel
            display_pub.publish(String(data=json.dumps(info)))

        # Mientras controla, 100 Hz. Al pasar a PARADO, un último 0 y después silencio.
        # En modo giro también a 100 Hz (en PARADO, ceros): si no, el watchdog de robot_interface
        # ("sin comandos recientes") anula también el giro de la muñeca.
        if state == CONTROLANDO or wrist_mode or state != last_state:
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.linear.z = v
            vel_pub.publish(msg)

        # Medio grado de umbral para no saturar el topic con el ruido de la mano (pero el 0 exacto sí se manda)
        if abs(wrist_angle - last_wrist) >= 0.5 or (wrist_angle == 0.0 and last_wrist != 0.0):
            wrist_pub.publish(Float32(data=wrist_angle))
            last_wrist = wrist_angle
        if ok_active != last_ok:
            rospy.loginfo("Muñeca: %s", "sigue a la mano (OK)" if ok_active else "fija en %+.0f°" % wrist_angle)
            last_ok = ok_active
        if gripper_closed != last_gripper:
            gripper_pub.publish(Bool(data=gripper_closed))
            if last_gripper is not None:
                rospy.loginfo("Pinza: %s", "CERRAR" if gripper_closed else "ABRIR")
            last_gripper = gripper_closed
        if home_requests != last_home_requests:
            last_home_requests = home_requests
            rospy.loginfo("Home: pedido con el gesto de la paz")
            threading.Thread(target=call_home, daemon=True).start()  # tarda varios segundos: no bloquear el bucle
        if state != last_state:
            state_pub.publish(String(data=state))
            rospy.loginfo("Estado: %s", state)
            last_state = state

        # Bucle con reloj real (no rospy.Rate, que en sim usa el reloj de Gazebo)
        next_tick += period
        time.sleep(max(0.0, next_tick - time.monotonic()))


if __name__ == "__main__":
    main()
