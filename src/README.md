# README técnico

Detalle de cada módulo, cómo probar cada parte por separado, los parámetros que se ajustan y los problemas habituales. Para la visión general y la instalación, ver el [README principal](../README.md).

La idea de fondo: la mano funciona como un ratón y la pinza como el cursor.

---

## 1. Gestos en detalle

| Gesto | Qué hace el robot |
|---|---|
| Mano **abierta y quieta 0,5 s** | Empieza a controlar. La posición de la mano en ese momento queda como **centro**. |
| Mover la mano izquierda/derecha, arriba/abajo, fuera del círculo de 5 cm | La pinza va hacia ese lado, como un joystick: si la mano se queda ahí, **sigue moviéndose**. Cuanto más lejos del centro, más rápido. Para frenar, se vuelve la mano dentro del círculo. |
| **Empujar** la mano hacia la Kinect / retirarla más de 6 cm | La pinza avanza / retrocede a velocidad fija. Frena cuando la mano vuelve a menos de 3 cm del centro (no hace falta volver exacto). |
| **Pellizco** (pulgar + índice con la palma de frente, y soltar) | Cierra la pinza **al soltar**. El siguiente pellizco la abre. Con el puño cerrado no cuenta como pellizco. |
| **Pulgar arriba** (resto de dedos doblados) e **inclinarlo** | La muñeca sigue la dirección del pulgar: pulgar vertical = muñeca normal, zona muerta de 10°, tope de ±90°. Mientras dura solo gira la muñeca: no hay traslación, ni pinza, ni puño, ni paz. Funciona también desde PARADO. Al soltarlo la muñeca se queda en su ángulo y, si se venía controlando (aunque el puño de la transición lo parara), se sigue controlando con un centro nuevo. |
| **Gesto de la paz** (V: índice y medio separados, pulgar, anular y meñique recogidos) mantenido 1 s | Para y va a home (con la muñeca en su orientación normal). |
| **Puño** o sacar la mano de la cámara | El robot se para. Para seguir, se muestra de nuevo la mano abierta y quieta: se guarda un **centro nuevo** donde esté la mano. Sirve para "reiniciar el centro" cuando la mano ha quedado en una postura incómoda. |

**Panel en pantalla.** Con ROS conectado, al lado de la imagen de la cámara se ve:
- una cabecera con el estado (PARADO en rojo, CONTROLANDO en verde) y debajo el estado de la pinza (ABIERTA/CERRADA) y el ángulo de la muñeca;
- en PARADO: "Mano abierta y quieta para empezar" con una barra que se llena;
- en CONTROLANDO: un cuadro **X/Y** con el círculo de la zona muerta y un punto que es la mano, y una barra **Z** con la franja de frenado (verde) y las líneas de arranque (rojas). Punto verde = el robot no se mueve en ese eje; rojo = se mueve;
- mientras se mantiene la paz, una barra hasta HOME; con el pulgar arriba, un indicador del giro de la muñeca;
- abajo, un recordatorio de los gestos.

Los valores numéricos de cada gesto solo se dibujan con `--debug` (`python main.py --sensor kinect --debug`), para ajustar umbrales.

**El pellizco actúa al soltarlo:** al juntar los dedos el robot se queda quieto y no cambia nada hasta que se separan.

---

## 2. Cómo funciona (las piezas)

```
   HOST (Ubuntu, sin ROS)                          DOCKER (ROS Noetic)
┌──────────────────────────┐   /md/hand_state   ┌───────────────┐  /md/cmd_vel   ┌──────────────────┐
│ hand_perception/main.py  │ ─────────────────► │ teleop_node   │ ─────────────► │ robot_interface  │ ─► robot real (driver kinova)
│ Kinect/Webcam/Leap       │   (rosbridge,      │ gestos +      │ /md/gripper_   │ + seguridad      │ ─► o Gazebo
│ → HandState              │    ~30 Hz)         │ mano→velocidad│   closed,      │ (3 reglas)       │
│                          │                    │               │ /md/wrist_     │ + giro muñeca    │
│                          │                    │               │   angle        │                  │
└──────────────────────────┘                    └───────────────┘                └──────────────────┘
```

| Pieza | Archivo | Qué hace |
|---|---|---|
| Percepción | `hand_perception/main.py`, `sensors.py`, `landmarks.py` | Lee el sensor, MediaPipe encuentra la mano y se calcula la palma (x, y, z en m), `pinch`, `fist`, `peace`, el pulgar arriba (`ok` para empezar, `circle` para mantenerlo) y su dirección (`roll`). Lo publica por rosbridge. |
| Teleop | `motion_director/scripts/teleop_node.py` + `src/motion_director/teleop_logic.py` | Embrague (PARADO/CONTROLANDO), filtro, zona muerta, ganancia, pellizco → pinza, pulgar arriba → ángulo de muñeca, paz → home. Publica velocidad a 100 Hz **solo mientras controla** (y ceros durante el giro de muñeca). En PARADO deja de publicar y la seguridad lo para todo. |
| Interfaz con el robot | `motion_director/scripts/robot_interface.py` | Único nodo que habla con el robot. `backend:=real` traduce al driver de Kinova. `backend:=sim` convierte velocidad → articulaciones con el jacobiano (`sim_kinematics.py`). **Mantiene la orientación de la pinza** mientras se mueve y la gira al ángulo pedido (`orientation.py`). En el real convierte el giro a derivadas de Euler XYZ, que es como lo interpreta el driver (`angular_mode` en `robot.yaml`). |
| Seguridad | `motion_director/src/motion_director/safety.py` | Dentro de `robot_interface`: **timeout** (sin comandos → 0, también el giro), **velocidad máxima** (de avance y de giro) y **caja de trabajo**. |
| Experimento | `motion_director/scripts/experiment_logger.py` | CSV por ensayo: tiempo, errores, enganches, cambios de pinza y de muñeca. |

En el código, el gesto del pulgar arriba se sigue llamando `ok` porque sustituyó a un gesto OK anterior.

**Ejes de la mano** (iguales para todos los sensores): `x` = derecha del usuario, `y` = arriba, `z` = adelante (alejándose del cuerpo). En `config/teleop.yaml` se elige qué eje de la mano mueve cada eje del robot.

**Topics:**

| Topic | Tipo | De → a |
|---|---|---|
| `/md/hand_state` | `motion_director/HandState` | host → teleop_node |
| `/md/cmd_vel` | `geometry_msgs/Twist` | teleop_node (o el teclado) → robot_interface |
| `/md/gripper_closed` | `std_msgs/Bool` | teleop_node → robot_interface (`true` = cerrar) |
| `/md/wrist_angle` | `std_msgs/Float32` | teleop_node → robot_interface (giro de la muñeca en grados respecto de la orientación normal) |
| `/md/teleop_state` | `std_msgs/String` | teleop_node → logger |
| `/md/teleop_display` | `std_msgs/String` | teleop_node → panel de la visión |
| `/md/robot/tool_pose` | `geometry_msgs/PoseStamped` | robot_interface → quien lo necesite |
| `/md/robot/home` | servicio `std_srvs/Trigger` | → robot_interface |

---

## 3. Qué está probado

| Parte | Estado |
|---|---|
| Brazo real (`m1n6s300`, pinza de 3 dedos) con la Kinect v2 | ✅ Cadena completa Kinect → visión → rosbridge → teleop → interfaz → driver. Enganche y parada, pinza, home con la paz y giro de muñeca con el pulgar arriba. La seguridad actúa (velocidad limitada, borde de la caja). Ensayo de coger una botella en `data/`. |
| Simulación con teclado | ✅ Docker Noetic + Gazebo. |
| Avance, orientación fija y giro de muñeca en Gazebo | ✅ 2 s a 5 cm/s avanza ~9 cm con 0° de inclinación; la muñeca gira 89,6° sin mover la pinza, vuelve a 0,5° y con la muñeca girada se sigue moviendo. |
| `teleop_logic.py`, `safety.py`, `orientation.py` | ✅ Probados con datos sintéticos: embrague, pellizco, giro de muñeca, puño, timeout y las tres reglas de seguridad. `test/test_orientation.py` comprueba la conversión ω → derivadas de Euler XYZ del driver. |
| Webcam y Leap Motion | ⚠️ Implementados pero sin probar con hardware (la Leap depende de la versión del SDK). |
| Caja de trabajo real | ⚠️ Medida a mano para la mesa del laboratorio. |

---

## 4. Instalación

La forma recomendada está en el [README principal](../README.md#instalación): imagen Docker (`docker/Dockerfile`), `docker/run.sh` y el venv de visión. Aquí van los detalles.

### 4.1 Contenedor (ROS Noetic)

Además de kinova-ros (submódulo en `src/kinova-ros`), hacen falta estos paquetes (ya incluidos en el Dockerfile):

```bash
apt install ros-noetic-rosbridge-server ros-noetic-teleop-twist-keyboard \
            ros-noetic-kdl-parser-py python3-pykdl python3-numpy python3-yaml
```

Compilar:

```bash
cd /root/catkin_ws
catkin_make
source devel/setup.bash
```

> **Importante:** el `source devel/setup.bash` hay que repetirlo en **cada terminal nueva** del contenedor. Si no, `roslaunch`/`rosrun` no encuentran `motion_director`.

Requisitos del contenedor: `--network host` (así el host llega a rosbridge en `localhost:9090`) y acceso al USB del robot. Las reglas udev de Kinova se instalan en el **host** (`scripts/udev.sh`).

### 4.2 Host (programa de la mano)

Usar **Python 3.11 o 3.12**: MediaPipe no siempre soporta el último Python.

```bash
cd src/hand_perception
uv venv -p 3.12 --seed .venv && source .venv/bin/activate
pip install -r requirements.txt
```

La primera vez se descarga solo el modelo de MediaPipe (`models/hand_landmarker.task`, unos 8 MB).

**Kinect v2:**
1. Compilar libfreenect2 (https://github.com/OpenKinect/libfreenect2), con sus reglas udev.
2. Comprobar que `./bin/Protonect` muestra imagen.
3. Dentro del venv: `pip install "numpy<2" "cython<3" "setuptools<80" wheel` y después `LIBFREENECT2_INSTALL_PREFIX=<donde se instaló libfreenect2> pip install --no-build-isolation pylibfreenect2`.

**Leap Motion** (sin probar):
1. Instalar el SDK Ultraleap Gemini.
2. Instalar `leapc-python-bindings` (https://github.com/ultraleap/leapc-python-bindings) dentro del venv.

---

## 5. Pruebas paso a paso

Conviene hacerlas **en este orden**: cada una se apoya en la anterior.

### 5.1 Robot simulado con el teclado, sin la mano

**Terminal 1 (contenedor):** Gazebo + robot_interface, sin teleop_node para que no compita con el teclado.

```bash
roslaunch motion_director motion_director.launch backend:=sim teleop:=false
```

**Terminal 2 (contenedor):** el teclado.

```bash
rosrun teleop_twist_keyboard teleop_twist_keyboard.py _speed:=0.05 _turn:=0 _repeat_rate:=20 _key_timeout:=0.6 cmd_vel:=/md/cmd_vel
```

`i`/`,` mueven en X; con **Shift** (`J`/`L`) se mueve en Y; `t`/`b` en Z; `k` para.

`_repeat_rate:=20 _key_timeout:=0.6` son necesarios: sin ellos el robot se mueve a tirones.

**Terminal 3 (contenedor):** pinza, muñeca y home, que no tienen tecla. Hay que mover el robot con el teclado al menos una vez antes de girar la muñeca, porque en ese momento se guarda la orientación "normal".

```bash
rostopic pub -1 /md/gripper_closed std_msgs/Bool true        # cerrar pinza (false = abrir)
rostopic pub -r 100 /md/cmd_vel geometry_msgs/Twist '{}' &   # la muñeca solo gira si llegan comandos (regla de timeout)
rostopic pub -1 /md/wrist_angle std_msgs/Float32 45          # girar muñeca 45° (0 = volver)
rosservice call /md/robot/home                               # volver a home
```

**Qué tiene que pasar:**
- [ ] Gazebo abre el MICO² y en la terminal 1 aparece `robot_interface listo (backend=sim...)` y la lista de articulaciones.
- [ ] Con `i` mantenido ~2 s, la pinza avanza ~10 cm en X. Para verlo: `rostopic echo /md/robot/tool_pose`.
- [ ] La orientación de la pinza no cambia al moverse.
- [ ] Al soltar la tecla, el robot se para (en ~0,6 s).
- [ ] Home vuelve a la pose inicial y la pinza abre y cierra.
- [ ] Muñeca: `45` gira la pinza sobre su eje sin moverla de sitio y `0` la vuelve. Se puede mover la pinza con la muñeca girada. Si gira sobre otro eje, cambiar `wrist.axis` en `config/robot.yaml`; si gira hacia el lado contrario, `wrist_sign` en `config/teleop.yaml`.

**Si falla:**
- **Se queda en "Esperando /robot_description":** Gazebo no arrancó.
- **No se mueve nada:** revisar que existan los controladores de posición con `rostopic list | grep position_controller`. El launch pide `use_trajectory_controller:=false`.
- **Error de `tip_link` o `base_link`:** revisar los nombres de los links con `rosparam get /robot_description | grep "link name"` y corregirlos en `config/robot.yaml`.

### 5.2 La mano sola, sin ROS

```bash
cd src/hand_perception && source .venv/bin/activate
python main.py --sensor kinect --no-publish --debug     # o --sensor webcam
```

Aparece una ventana con los puntos de la mano y los valores. `q` para salir.

- [ ] Mover la mano 10 cm a la derecha del usuario hace subir `x` ~0,10. Si baja, con Kinect poner `mirror: true` en `config.yaml`.
- [ ] Subir la mano hace subir `y`.
- [ ] (Kinect) Acercar la mano a la Kinect hace subir `z`.
- [ ] `pinch` llega a ~1 al pellizcar y vuelve a ~0 al separar.
- [ ] `fist` llega a ~1 con el puño y queda en ~0 con la mano abierta.
- [ ] Si no llegan a 0 o a 1, ajustar `pinch_open/closed`, `fist_open/closed`, `thumb_*` o `peace_*` en `config.yaml` mirando los valores en pantalla.

### 5.3 La mano mueve el robot simulado

```bash
roslaunch motion_director motion_director.launch backend:=sim     # contenedor
python main.py --sensor kinect                                    # host
```

- [ ] En el contenedor aparece `Estado: CONTROLANDO` al mostrar la mano abierta y quieta.
- [ ] Junto a la imagen aparece el panel: círculo X/Y y barra Z. Mano fuera del círculo → punto rojo y el robot se mueve; dentro → punto verde y quieto.
- [ ] Mover la mano mueve el robot hacia el mismo lado **visto por el usuario**. Si algún eje va al revés o es otro, cambiar `axes` en `config/teleop.yaml`.
- [ ] Puño → `Estado: PARADO` y el robot se para.
- [ ] Pellizco → al soltar, `Pinza: CERRAR` y los dedos se cierran en Gazebo.
- [ ] Pulgar arriba e inclinarlo → la muñeca gira sin mover la pinza de sitio.
- [ ] Seguridad: cerrar `main.py` en pleno movimiento → el robot se para.
- [ ] Seguridad: mover la mano muy rápido → la velocidad no pasa de 8 cm/s.

### 5.4 Robot real

**Antes de empezar:**
- Una persona **siempre** con la mano en el apagado del robot.
- Espacio libre alrededor del brazo.
- `max_speed` bajo (0,05) las primeras veces.

**Paso 1: la cadena ROS con el teclado.**

```bash
roslaunch motion_director motion_director.launch backend:=real teleop:=false
rosrun teleop_twist_keyboard teleop_twist_keyboard.py _speed:=0.05 _turn:=0 _repeat_rate:=20 _key_timeout:=0.6 cmd_vel:=/md/cmd_vel
```

- [ ] El driver arranca y dice el tipo de robot. El valor por defecto es `m1n6s300`; si el brazo es otro, pasar `robot_type:=<el que diga>` al launch.
- [ ] `i` mueve el robot ~5 cm/s y al soltar se para.

**Paso 2: medir y anotar** (también se puede con Kinova Development Center):

| Qué | Dónde se anota | Cómo |
|---|---|---|
| Hacia dónde va +X, +Y, +Z del robot respecto del usuario | `config/teleop.yaml` → `axes` | mover con `i`, `J`, `t` y mirar |
| Valor de dedos "cerrado sobre un objeto" | `config/robot.yaml` → `real.finger_closed` | `rostopic echo /m1n6s300_driver/out/finger_position` |
| Caja de trabajo segura (mín/máx de x, y, z) | `config/safety.yaml` → `box.real` | llevar la pinza a los límites seguros y leer `rostopic echo /md/robot/tool_pose` |

- [ ] Pinza: `rostopic pub -1 /md/gripper_closed std_msgs/Bool true` cierra y `false` abre.
- [ ] Muñeca, **con `max_angular_speed` bajo (0,3) la primera vez**: con `rostopic pub -r 100 /md/cmd_vel geometry_msgs/Twist '{}'` en otra terminal, `rostopic pub -1 /md/wrist_angle std_msgs/Float32 30` → la pinza gira sobre su eje. Si gira sobre otro eje, **parar** (`0` o apagar) y probar `real.angular_mode: omega` en `robot.yaml`, o cambiar `wrist.axis`.
- [ ] Home: `rosservice call /md/robot/home`.

**Paso 3: con la mano.**

```bash
roslaunch motion_director motion_director.launch backend:=real      # contenedor
python main.py --sensor kinect                                       # host
```

- [ ] Primero movimientos pequeños, y probar el puño (parar) varias veces.
- [ ] Tarea: coger un objeto de un punto A y dejarlo en un punto B.

### 5.5 Registro de ensayos

```bash
rosrun motion_director experiment_logger.py _participant:=P01 _condition:=gestos   # o joystick
```

En esa terminal, escribir una letra y Enter: `s` empieza el ensayo, `x` marca un error, `e` lo termina y `q` sale.

Los CSV se guardan en `~/motion_director_experimento/`: uno por ensayo y un `resumen.csv`.

Con joystick, los cambios de modo se cuentan mirando el vídeo del ensayo y se apuntan a mano en la columna `cambios_modo_video`.

---

## 6. Parámetros que se ajustan

Todo está en YAML; no hace falta tocar el código.

| Archivo | Parámetro | Qué cambia |
|---|---|---|
| `motion_director/config/teleop.yaml` | `axes` | Qué eje de la mano mueve cada eje del robot y con qué signo. |
| | `gain` | Rapidez: m/s de robot por cada m de mano. |
| | `deadzone_xy_m` | Radio del círculo X/Y (se ve en el panel): dentro, el robot no se mueve. |
| | `z_start_m`, `z_stop_m`, `z_speed` | Z: cuánto empujar para que avance, a cuánto volver para que frene, y a qué velocidad. |
| | `filter_alpha` | Suavizado: más pequeño = más suave pero con más retraso. |
| | `engage_*`, `fist_threshold`, `pinch_on/off` | Sensibilidad de los gestos. |
| | `wrist_enabled`, `ok_*`, `wrist_deadzone_deg`, `wrist_gain`, `wrist_max_deg`, `wrist_sign` | Pulgar arriba → muñeca: activarlo, umbrales para empezar/mantener, zona muerta, ganancia, tope y lado de giro. |
| | `peace_on`, `peace_hold_s` | Gesto de la paz: umbral y cuánto mantenerlo para ir a home. |
| `motion_director/config/safety.yaml` | `max_speed` | Velocidad máxima de la pinza (m/s). |
| | `box.sim`, `box.real` | Caja de trabajo. |
| | `cmd_timeout_s` | Cuánto tarda en parar si dejan de llegar comandos. |
| | `max_angular_speed` | Velocidad máxima de giro de la muñeca (rad/s). Con 0,5, 90° tardan ~3 s. |
| `motion_director/config/robot.yaml` | `real.finger_open/closed` | Valores crudos de los dedos. |
| | `wrist.axis`, `real.angular_mode` | Sobre qué eje de la pinza gira la muñeca y cómo entiende el giro el driver real (`euler_xyz` u `omega`). |
| | `sim.*` | Links, amortiguación del jacobiano y pose home de la simulación. |
| `hand_perception/config.yaml` | `pinch_*`, `fist_*`, `thumb_*`, `peace_*` | Calibración del pellizco, el puño, el pulgar arriba y la paz (mirar los valores con `--debug`). |
| | `kinect.mirror` | Si x sale al revés con la Kinect. |

---

## 7. Estructura

```
src/
  README.md                         ← este archivo
  motion_director/                  paquete ROS (catkin)
    msg/HandState.msg
    scripts/                        nodos: teleop_node, robot_interface, experiment_logger
    src/motion_director/            lógica sin ROS: teleop_logic, safety, orientation, sim_kinematics
    config/                         teleop.yaml, safety.yaml, robot.yaml
    launch/motion_director.launch
    test/                           test_orientation.py
  hand_perception/                  programa del host (sin ROS)
    main.py, sensors.py, landmarks.py, panel.py, hand_state.py, config.yaml
  kinova-ros/                       submódulo: driver oficial de Kinova
```

---

## 8. Problemas comunes

| Síntoma | Causa probable |
|---|---|
| `No me pude conectar a rosbridge` | El launch no está corriendo, o el contenedor no usa `--network host`. |
| El robot no se mueve y dice `Seguridad: no se conoce la pose del robot` | No llegan `joint_states` (sim) o `out/tool_pose` (real). |
| El robot no se mueve y dice `Seguridad: borde de la caja de trabajo` | La pinza está fuera o en el borde de la caja: revisar `box` en `safety.yaml`. Solo se puede mover hacia dentro. |
| Nunca pasa a CONTROLANDO | `fist` no baja de 0,3 con la mano abierta (ajustar `fist_open/closed`), o la mano tiembla más de 2 cm (`engage_still_radius_m`). |
| La pinza se abre y se cierra sola | `pinch` oscila: subir `pinch_on` o calibrar `pinch_open/closed`. |
| El robot va hacia el lado contrario | Cambiar el signo en `axes` (`teleop.yaml`). |
| La muñeca no gira y dice `primero hay que mover el robot` | La orientación normal se guarda con el primer movimiento: mover un poco y volver a intentarlo. |
| `rostopic hz` muestra un hueco de unos 4 s | Es el home: la interfaz no publica mientras dura. |
| Teclado y mano a la vez → el robot "pelea" | No usar teleop_node y teleop_twist_keyboard juntos: usar `teleop:=false` para el teclado. |
