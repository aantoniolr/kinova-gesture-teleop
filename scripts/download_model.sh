#!/bin/bash
# Descarga el modelo de MediaPipe (hand_landmarker.task, ~7,8 MB) y comprueba que es el mismo que se usó en las pruebas.
set -e
REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
DEST="$REPO_DIR/src/hand_perception/models/hand_landmarker.task"
URL="https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task"
SHA256_PRUEBAS="fbc2a30080c3c557093b5ddfc334698132eb341044ccee322ccf8bcf3607cde1"
mkdir -p "$(dirname "$DEST")"
curl -fL --progress-bar -o "$DEST" "$URL"
H=$(sha256sum "$DEST" | cut -d' ' -f1)
if [ "$H" = "$SHA256_PRUEBAS" ]; then
  echo "OK: modelo descargado y es el mismo que se usó en las pruebas del 24/11/2026."
else
  echo "AVISO: el modelo descargado es distinto al de las pruebas (Google lo ha actualizado)."
  echo "       Debería funcionar igual; si no, borra el archivo y deja que landmarks.py descargue la versión 1."
fi
