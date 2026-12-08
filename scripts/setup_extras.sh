#!/usr/bin/env bash
# Cài thư viện Python bổ sung vào hri_final/.pydeps (không đụng tới Python hệ thống / ~/.local):
#   ./scripts/setup_extras.sh --voice     vosk + sounddevice + model tiếng Việt vosk-model-small-vn-0.4 (~32 MB)
#   ./scripts/setup_extras.sh --gesture   mediapipe (ghim numpy<2 vì cv2 của ROS Humble cần numpy 1.x)
#   ./scripts/setup_extras.sh --all
# Cần Internet. sounddevice cần thư viện hệ thống PortAudio:  sudo apt install libportaudio2
set -e
HRI_DIR="$(cd "$(dirname "$0")/.." && pwd)"
DEPS="$HRI_DIR/.pydeps"; mkdir -p "$DEPS/models"
PY=/usr/bin/python3
pipi() { PYTHONNOUSERSITE=1 $PY -m pip install --upgrade --target "$DEPS" "$@"; }
want_voice=0; want_gesture=0
for a in "$@"; do case $a in --voice) want_voice=1;; --gesture) want_gesture=1;; --all) want_voice=1; want_gesture=1;;
  *) echo "Tham số không hợp lệ: $a"; exit 1;; esac; done
[ $want_voice = 0 ] && [ $want_gesture = 0 ] && { sed -n 2,6p "$0"; exit 1; }

if [ $want_voice = 1 ]; then
  ldconfig -p | grep -q libportaudio || echo "!! Thiếu PortAudio: sudo apt install libportaudio2"
  pipi vosk sounddevice
  M=vosk-model-small-vn-0.4
  if [ ! -d "$DEPS/models/$M" ]; then
    wget -q --show-progress -O "/tmp/$M.zip" "https://alphacephei.com/vosk/models/$M.zip"
    (cd "$DEPS/models" && unzip -q "/tmp/$M.zip") && rm -f "/tmp/$M.zip"
  fi
  echo "Voice OK. Kiểm tra micro:  PYTHONPATH=$DEPS $PY -c 'import sounddevice as sd; print(sd.query_devices())'"
fi
if [ $want_gesture = 1 ]; then
  pipi "mediapipe==0.10.14" "numpy<2" "protobuf<5"
  # mediapipe kéo theo opencv-contrib-python; xoá để dùng cv2 hệ thống (tránh xung đột với cv_bridge)
  rm -rf "$DEPS"/cv2 "$DEPS"/opencv_* 2>/dev/null || true
  PYTHONNOUSERSITE=1 PYTHONPATH="$DEPS" $PY -c "import mediapipe, cv2, numpy; print('mediapipe', mediapipe.__version__, 'cv2', cv2.__version__, 'numpy', numpy.__version__)"
fi
