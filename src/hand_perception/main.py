"""Programa de la mano (corre en el host, sin ROS).

Lee el sensor, calcula el HandState y lo publica en ROS por rosbridge (roslibpy).
Si está conectado a ROS, al lado de la imagen dibuja el panel con el CENTRO y la mano (panel.py).

Ejemplos:
    python main.py --sensor webcam --no-publish                 # solo ver la mano y los números
    python main.py --sensor kinect                              # publicar en /md/hand_state
    python main.py --sensor leap
    python main.py --sensor kinect --debug                      # además, los valores de los gestos en la imagen

Tecla q (en la ventana) o Ctrl+C para salir.
"""
import argparse
import json
import os
import time

import cv2
import numpy as np
import yaml

from panel import draw_panel
from sensors import make_sensor

HERE = os.path.dirname(os.path.abspath(__file__))


def main():
    parser = argparse.ArgumentParser(description="Motion Director: percepción de la mano")
    parser.add_argument("--sensor", default="webcam", choices=["webcam", "kinect", "leap"])
    parser.add_argument("--no-publish", action="store_true", help="no conectarse a ROS")
    parser.add_argument("--host", default="localhost", help="dónde corre rosbridge")
    parser.add_argument("--port", type=int, default=9090)
    parser.add_argument("--config", default=os.path.join(HERE, "config.yaml"))
    parser.add_argument("--debug", action="store_true",
                        help="dibujar en la imagen los valores de la mano (para ajustar umbrales)")
    args = parser.parse_args()

    with open(args.config) as f:
        cfg = yaml.safe_load(f)

    publisher = None if args.no_publish else RosbridgePublisher(args.host, args.port)
    sensor = make_sensor(args.sensor, cfg)
    print("Sensor: %s. Tecla q para salir." % args.sensor)

    try:
        while True:
            result = sensor.read()
            if result is None:
                print("El sensor dejó de dar imágenes")
                break
            state, image = result

            display = None
            if publisher:
                publisher.publish(state)
                display = publisher.latest_display()
            # Sin ROS no hay panel: los números son lo único que se ve, así que se muestran siempre
            debug = getattr(getattr(sensor, "detector", None), "debug", {})
            numbers = debug if (args.debug or publisher is None) else None
            if _show(state, image, display, show_panel=publisher is not None, numbers=numbers):
                break
    except KeyboardInterrupt:
        pass
    finally:
        sensor.close()
        if publisher:
            publisher.close()
        cv2.destroyAllWindows()


class RosbridgePublisher:
    """Publica HandState en /md/hand_state a través de rosbridge (sin instalar ROS en el host).

    También escucha /md/teleop_display (lo publica teleop_node) para dibujar el panel.
    """

    def __init__(self, host, port):
        import roslibpy
        self.roslibpy = roslibpy
        self.client = roslibpy.Ros(host=host, port=port)
        try:
            self.client.run(timeout=5)
        except Exception as e:
            raise SystemExit("No me pude conectar a rosbridge en %s:%d (%s).\n"
                             "¿Está corriendo motion_director.launch en el Docker? "
                             "Para probar sin ROS usá --no-publish." % (host, port, e))
        self.topic = roslibpy.Topic(self.client, "/md/hand_state", "motion_director/HandState")
        self.topic.advertise()
        self.display, self.display_time = None, 0.0
        self.display_topic = roslibpy.Topic(self.client, "/md/teleop_display", "std_msgs/String")
        self.display_topic.subscribe(self._on_display)
        print("Conectado a rosbridge en %s:%d" % (host, port))

    def _on_display(self, msg):
        self.display = json.loads(msg["data"])
        self.display_time = time.time()

    def latest_display(self):
        """Último estado de teleop_node, o None si hace más de medio segundo que no llega."""
        return self.display if time.time() - self.display_time < 0.5 else None

    def publish(self, state):
        self.topic.publish(self.roslibpy.Message(state.to_dict()))

    def close(self):
        self.display_topic.unsubscribe()
        self.topic.unadvertise()
        self.client.terminate()


def _show(state, image, display, show_panel, numbers=None):
    """Dibuja la imagen y, si hay ROS, el panel al costado. True si se apretó q.

    numbers: None = imagen limpia; dict = dibujar arriba los valores de la mano y estos extras (depuración).
    """
    if image is None:
        image = np.zeros((220, 520, 3), np.uint8)  # Leap: sin imagen, solo texto
    else:
        width = 960
        image = cv2.resize(image, (width, int(image.shape[0] * width / image.shape[1])))

    if numbers is not None and state.hand_present:
        lines = ["x=%+.3f  y=%+.3f  z=%s m" % (state.x, state.y,
                                                "%+.3f" % state.z if state.has_depth else "--"),
                 "pinch=%.2f  fist=%.2f  paz=%.2f" % (state.pinch, state.fist, state.peace)]
        if numbers:
            lines.append("  ".join("%s=%.2f" % kv for kv in numbers.items()))
        for i, text in enumerate(lines):
            cv2.putText(image, text, (10, 35 + 35 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2, cv2.LINE_AA)
    elif not state.hand_present:
        cv2.putText(image, "sin mano", (10, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2, cv2.LINE_AA)

    if show_panel:
        panel = draw_panel(image.shape[0], display)
        if panel.shape[0] > image.shape[0]:  # igualar alturas para pegarlos lado a lado
            pad = np.zeros((panel.shape[0] - image.shape[0], image.shape[1], 3), np.uint8)
            image = np.vstack([image, pad])
        image = np.hstack([image, panel])

    cv2.imshow("Motion Director - mano", image)
    return (cv2.waitKey(1) & 0xFF) == ord("q")


if __name__ == "__main__":
    main()
