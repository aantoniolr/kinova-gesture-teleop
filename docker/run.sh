#!/bin/bash
# Crea el contenedor "ros1" (solo la primera vez). Después: docker start ros1 && docker exec -it ros1 bash
# El workspace (este repo, o KINOVA_WS si lo defines) se monta como /root/catkin_ws dentro del contenedor.
set -e
REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
WS="${KINOVA_WS:-$REPO_DIR}"
xhost +local:docker
docker run -it --name ros1 --network host --privileged \
  -e DISPLAY="$DISPLAY" -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v /dev/bus/usb:/dev/bus/usb -v "$WS":/root/catkin_ws ros1-kinova
