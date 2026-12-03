#!/bin/bash
# Instala en el HOST las reglas udev del brazo Kinova (necesita el submódulo src/kinova-ros).
set -e
REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
RULES="$REPO_DIR/src/kinova-ros/kinova_driver/udev/10-kinova-arm.rules"
[ -f "$RULES" ] || { echo "No encuentro $RULES. ¿Hiciste 'git submodule update --init'?"; exit 1; }
sudo cp "$RULES" /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
echo "Reglas instaladas. Desconecta y vuelve a conectar el USB del brazo."
