#!/usr/bin/env python3
"""experiment_logger: registro de ensayos para el experimento joystick vs gestos.

Uso:
    rosrun motion_director experiment_logger.py _participant:=P01 _condition:=gestos
    (condition: gestos | joystick)

En la terminal, escribir una letra y Enter:
    s = empezar ensayo    e = terminar ensayo    x = marcar un error    q = salir

Guarda en ~out_dir (por defecto ~/motion_director_experimento):
    <participante>_<condición>_<n>.csv  -> todos los eventos del ensayo con su tiempo
    resumen.csv                         -> una fila por ensayo

Con gestos, los cambios de estado y de pinza se registran solos (de /md/teleop_state y
/md/gripper_closed). Con joystick el robot no pasa por ROS: los cambios de modo se cuentan
mirando el vídeo y se agregan a mano en la columna cambios_modo_video.
"""
import csv
import os
import time

import rospy
from std_msgs.msg import Bool, Float32, String


class Trial:
    def __init__(self):
        self.start = time.time()
        self.events = [(0.0, "inicio", "")]

    def add(self, event, value=""):
        self.events.append((round(time.time() - self.start, 3), event, value))

    def count(self, event, value=None):
        return sum(1 for _, e, v in self.events if e == event and (value is None or v == value))


def main():
    rospy.init_node("experiment_logger")
    participant = rospy.get_param("~participant", "P00")
    condition = rospy.get_param("~condition", "gestos")
    out_dir = os.path.expanduser(rospy.get_param("~out_dir", "~/motion_director_experimento"))
    os.makedirs(out_dir, exist_ok=True)

    state = {"trial": None, "number": 0, "wrist": 0.0}

    def on_teleop_state(msg):
        if state["trial"]:
            state["trial"].add("estado", msg.data)

    def on_gripper(msg):
        if state["trial"]:
            state["trial"].add("pinza", "cerrar" if msg.data else "abrir")

    def on_wrist(msg):
        # El ángulo llega seguido mientras se hace el OK: se registra cada 5° para no llenar el CSV
        if state["trial"] and (abs(msg.data - state["wrist"]) >= 5.0 or msg.data == 0.0):
            state["trial"].add("muneca_deg", "%.0f" % msg.data)
            state["wrist"] = msg.data

    rospy.Subscriber("/md/teleop_state", String, on_teleop_state)
    rospy.Subscriber("/md/gripper_closed", Bool, on_gripper)
    rospy.Subscriber("/md/wrist_angle", Float32, on_wrist)

    print("Participante %s, condición %s. Guardando en %s" % (participant, condition, out_dir))
    print("s = empezar, e = terminar, x = error, q = salir")

    while not rospy.is_shutdown():
        key = input("> ").strip().lower()
        trial = state["trial"]
        if key == "s":
            if trial:
                print("Ya hay un ensayo en curso (e para terminarlo)")
                continue
            state["number"] += 1
            state["trial"] = Trial()
            print("Ensayo %d EMPEZADO" % state["number"])
        elif key == "x":
            if trial:
                trial.add("error")
                print("Error marcado (%d)" % trial.count("error"))
        elif key == "e":
            if not trial:
                print("No hay ensayo en curso")
                continue
            trial.add("fin")
            _save(trial, out_dir, participant, condition, state["number"])
            state["trial"] = None
        elif key == "q":
            break


def _save(trial, out_dir, participant, condition, number):
    duration = trial.events[-1][0]
    name = "%s_%s_%d.csv" % (participant, condition, number)
    with open(os.path.join(out_dir, name), "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["t_s", "evento", "valor"])
        writer.writerows(trial.events)

    summary_path = os.path.join(out_dir, "resumen.csv")
    new_file = not os.path.exists(summary_path)
    with open(summary_path, "a", newline="") as f:
        writer = csv.writer(f)
        if new_file:
            writer.writerow(["participante", "condicion", "ensayo", "duracion_s", "errores",
                             "enganches", "paradas", "cambios_pinza", "cambios_muneca",
                             "cambios_modo_video"])
        writer.writerow([participant, condition, number, duration, trial.count("error"),
                         trial.count("estado", "CONTROLANDO"), trial.count("estado", "PARADO"),
                         trial.count("pinza"), trial.count("muneca"), ""])
    print("Ensayo %d guardado: %.1f s, %d errores -> %s" % (number, duration, trial.count("error"), name))


if __name__ == "__main__":
    main()
