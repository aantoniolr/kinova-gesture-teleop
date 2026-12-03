# Teleoperación por gestos de un brazo Kinova MICO²

Control de un brazo robótico **Kinova MICO²** con los gestos de la mano. Una **Kinect v2** mira al operador, **MediaPipe** detecta la mano y un sistema en **ROS1 Noetic** convierte sus movimientos en velocidades para la pinza. No hace falta mando ni experiencia previa con robots: se mueve la mano y el brazo la sigue.

<!-- Sustituir por el GIF o el vídeo del brazo real, por ejemplo:
     ![Demo](docs/demo.gif)   o   [Ver vídeo](https://...) -->
> 🎥 *Vídeo de la demo con el brazo real: próximamente.*

## Contexto

Proyecto en equipo de la **Universidad de Alicante** (curso 2026-27). El enunciado pedía dos cosas: que lo pudiera usar alguien sin experiencia con robots y que tuviera sentido en un entorno de servicios real, no industrial.

El caso de uso elegido es un **asistente de cocina para personas en silla de ruedas** que no llegan a las baldas altas. En el diseño, el brazo iría montado en un carril a lo largo de la cocina; en la demo está fijo en una mesa con una balda simulada. El robot es 100 % teleoperado: no lleva cámara ni percepción propia, solo existe la cámara del operador.

### Equipo

| Persona | Parte del proyecto |
|---|---|
| **Antonio Lillo** | Comunicación entre la visión y ROS (rosbridge), entorno ROS1 en Docker, control del brazo real, montaje de la Kinect y pruebas en el laboratorio |
| **Santiago De Giuda** | Visión (`hand_perception`) y paquete ROS `motion_director` (lógica de gestos, seguridad e interfaz con el robot) |
| **Sebastián Travieso** | Configuración y pruebas del brazo con Kinova Development Center |

## Gestos

| Gesto | Qué hace el robot |
|---|---|
| Mano abierta y quieta 0,5 s | Empieza a controlar. Esa posición de la mano pasa a ser el **centro**. |
| Mover la mano fuera de un círculo de 5 cm (izquierda/derecha, arriba/abajo) | La pinza se mueve hacia ese lado, como un joystick: más lejos del centro, más rápido. |
| Empujar o retirar la mano más de 6 cm | La pinza avanza o retrocede a 4 cm/s. Frena al volver a menos de 3 cm del centro. |
| Pellizco (pulgar e índice) | Abre o cierra la pinza al soltarlo. |
| Pulgar arriba e inclinarlo | La muñeca gira siguiendo la dirección del pulgar (hasta ±90°), por ejemplo para verter. Mientras dura, el brazo no se traslada. |
| Gesto de la paz (V) mantenido 1 s | El robot se para y vuelve a la posición de inicio (home). |
| Puño, o sacar la mano de la cámara | El robot se para. Para seguir, se vuelve a mostrar la mano abierta y quieta. |

En pantalla, junto a la imagen de la cámara, un panel muestra el estado (PARADO / CONTROLANDO), la pinza, el ángulo de la muñeca y dónde está la mano respecto al centro.

## Arquitectura

```mermaid
flowchart LR
    K[Kinect v2] --> HP["hand_perception<br/>(host, MediaPipe)"]
    HP -- "/md/hand_state<br/>rosbridge, ~30 Hz" --> T["teleop_node<br/>gestos → velocidad"]
    T -- "/md/cmd_vel<br/>/md/gripper_closed<br/>/md/wrist_angle" --> RI["robot_interface<br/>seguridad"]
    RI -- "100 Hz" --> R[Kinova MICO²]
    RI -. "backend sim" .-> G[Gazebo]
```

- **`hand_perception`** (en el host, fuera de ROS): lee la Kinect, localiza la mano con MediaPipe, calcula la posición de la palma en metros y una nota de 0 a 1 para cada gesto, y lo publica en ROS a través de rosbridge.
- **`teleop_node`**: decide si se está controlando o no, filtra la posición de la mano y la convierte en velocidad de la pinza, órdenes de pinza y ángulo de muñeca.
- **`robot_interface`**: es el único nodo que habla con el robot. Aplica tres reglas de seguridad antes de mandar nada:
  - si dejan de llegar órdenes durante 0,1 s, el robot se para;
  - la velocidad nunca pasa de 8 cm/s (0,5 rad/s en giro);
  - la pinza no puede salir de una caja de trabajo.

  Tiene dos modos: `real` (driver oficial [kinova-ros](https://github.com/Kinovarobotics/kinova-ros)) y `sim` (Gazebo, con la cinemática calculada con KDL).

La lógica de gestos, la seguridad y la orientación están en módulos de Python sin dependencias de ROS (`src/motion_director/src/motion_director/`), así que se pueden probar por separado.

## Resultados

Todo lo siguiente se probó con el brazo real (MICO², modelo `m1n6s300`, pinza de 3 dedos) y la Kinect v2:

- **Cadena completa funcionando:** Kinect → visión → rosbridge → teleop → seguridad → driver → brazo.
- **Agarre de una botella** de principio a fin (unos 9 minutos de ensayo). Los datos grabados están en [`data/2026-11-24_botella/`](data/2026-11-24_botella/): pose de la pinza, velocidades, posición de los dedos y fuerzas.
- **Pinza de 3 dedos:** abre y cierra con el pellizco. Con una botella de plástico el agarre es firme.
- **Vuelta a home** con el gesto de la paz.
- **Muñeca con el pulgar arriba:** gira en el lado correcto y el control resulta cómodo. En las pruebas no aparecieron errores.
- **Seguridad:** se vio actuar el límite de velocidad y el borde de la caja de trabajo.

Limitaciones:
- La caja de trabajo está medida a mano para la mesa del laboratorio.
- Solo se ha usado la Kinect v2. El código también admite webcam y Leap Motion, pero no se han probado.
- No se llegó a hacer un estudio formal con usuarios.

## Instalación

Requisitos: Ubuntu con Docker, el brazo conectado por USB y una Kinect v2 en un puerto USB 3.

```bash
git clone --recurse-submodules https://github.com/aantoniolr/kinova-gesture-teleop.git
cd kinova-gesture-teleop
./scripts/udev.sh                 # reglas udev del brazo (pide sudo)
docker build -t ros1-kinova docker/
./docker/run.sh                   # crea el contenedor "ros1"; este repo se monta como /root/catkin_ws
```

Dentro del contenedor, la primera vez:

```bash
cd /root/catkin_ws && catkin_make && source devel/setup.bash
```

Visión, en el host:

1. Compilar e instalar [libfreenect2](https://github.com/OpenKinect/libfreenect2) en `$HOME/freenect2` y comprobar que `Protonect` da imagen.
2. Crear el entorno de Python (3.11 o 3.12, MediaPipe no siempre admite la última versión):

```bash
cd src/hand_perception
uv venv -p 3.12 --seed .venv && source .venv/bin/activate
pip install -r requirements.txt "numpy<2" "cython<3" "setuptools<80" wheel
LIBFREENECT2_INSTALL_PREFIX=$HOME/freenect2 pip install --no-build-isolation pylibfreenect2
```

El modelo de MediaPipe (`hand_landmarker.task`, unos 8 MB) se descarga solo la primera vez. También se puede bajar antes con `./scripts/download_model.sh`.

## Uso

El script `scripts/kinova` lo arranca todo:

| Comando | Qué hace |
|---|---|
| `kinova todo [--debug]` | Contenedor + ROS con el brazo real + cámara |
| `kinova ros` | Contenedor + ROS, sin cámara |
| `kinova cam [--debug]` | Solo la cámara (con ROS ya en marcha) |
| `kinova vision` | Cámara sin ROS, para ver la detección |
| `kinova teclado` | Mover el brazo con el teclado |
| `kinova parar` / `kinova apagar` | Para ROS y la cámara / además apaga el contenedor |

Antes de mover el brazo, el script pide confirmación y lo lleva a home. Con `--debug` se ven en pantalla los valores de cada gesto, útiles para ajustar umbrales.

A mano, sin el script:

```bash
# Contenedor
roslaunch motion_director motion_director.launch backend:=real
rosservice call /md/robot/home
# Host, otra terminal (sin ROS 2 cargado)
cd src/hand_perception && source .venv/bin/activate
unset PYTHONPATH; export LD_LIBRARY_PATH=$HOME/freenect2/lib:$LD_LIBRARY_PATH
python main.py --sensor kinect
```

Para probar sin robot: `backend:=sim` abre el brazo en Gazebo.

Los parámetros (ejes, ganancias, umbrales de los gestos, límites de seguridad) están en `src/motion_director/config/*.yaml` y `src/hand_perception/config.yaml`. El [README técnico](src/README.md) explica cada uno, cómo probar cada parte por separado y qué hacer si algo falla.

## Seguridad

Este software mueve un brazo robótico real. Antes de lanzar `backend:=real`:
- deja la zona despejada;
- ten a alguien junto a la parada de emergencia;
- empieza con velocidades bajas (`max_speed` en `safety.yaml`).

## Estructura del repositorio

```
docker/            Dockerfile de la imagen ROS1 Noetic y run.sh para crear el contenedor
scripts/           kinova (arranque), udev.sh, download_model.sh
src/
  hand_perception/   visión en el host (Kinect + MediaPipe), sin ROS
  motion_director/   paquete ROS: gestos, seguridad e interfaz con el robot
  kinova-ros/        submódulo: driver oficial de Kinova
  README.md          README técnico
data/              datos del ensayo con la botella
```

## Problemas comunes

| Síntoma | Solución |
|---|---|
| `Could not initialize Kinova API (1015)` | El brazo está apagado, conectado a otro equipo o hay otro programa usándolo (por ejemplo, Development Center). Comprobar con `lsusb \| grep -i 22cd`. |
| `No module named motion_director` y el launch se cierra | Falta `catkin_make && source devel/setup.bash` en esa terminal. |
| El tercer dedo no cierra / no existen los topics `/m1n6s200_driver/...` | El modelo debe ser `robot_type:=m1n6s300` (es el valor por defecto). |
| Error de cabeceras de Cython al instalar `pylibfreenect2` | Instalar con `"numpy<2" "cython<3"` y `--no-build-isolation`. |
| `No module named pkg_resources` | `pip install "setuptools<80"`. |
| Avisos de paquetes de ROS 2 al usar pip | Hay ROS 2 cargado en la terminal: `unset PYTHONPATH`. |
| El brazo se bloquea casi estirado | Es un límite del firmware; por eso la caja de trabajo llega como mucho a z = 0,55 m. |

## Licencia

[MIT](LICENSE). El driver `kinova-ros` se incluye como submódulo y tiene su propia licencia.
