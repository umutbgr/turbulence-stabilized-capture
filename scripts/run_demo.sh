#!/usr/bin/env bash
# PX4/Gazebo/ROS2 koprusu kurulmadan, gercek stabilizasyon koduyla
# sentetik ruzgar sallanmasi uretip sonucu gozlemlenebilir hale getirir.
#
# Kullanim:
#   ./scripts/run_demo.sh [hafif|orta|siddetli]
#
# Cikis: ../demo_output/karsilastirma.mp4 (izlenebilir video, sallanan vs
# stabilize edilmis, yan yana) ve metrikler.csv (kare bazinda sayisal veri).
set -euo pipefail

SEVERITY="${1:-orta}"
PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_DIR="$PROJECT_DIR/ros2_ws"
OUTPUT_DIR="$PROJECT_DIR/demo_output"
DEMO_BIN="$WS_DIR/install/ruzgar_stabilizasyon/lib/ruzgar_stabilizasyon/stabilizasyon_demo"

if [ ! -x "$DEMO_BIN" ]; then
  echo "Demo derlenmemis, once build ediliyor..."
  source /opt/ros/jazzy/setup.bash
  (cd "$WS_DIR" && colcon build --symlink-install --packages-select ruzgar_stabilizasyon)
fi

mkdir -p "$OUTPUT_DIR"
"$DEMO_BIN" "$SEVERITY" "$OUTPUT_DIR"

if command -v ffmpeg >/dev/null 2>&1; then
  ffmpeg -y -loglevel error -i "$OUTPUT_DIR/karsilastirma.avi" \
    -c:v libx264 -crf 23 -pix_fmt yuv420p "$OUTPUT_DIR/karsilastirma.mp4"
  echo "Izlenebilir video: $OUTPUT_DIR/karsilastirma.mp4"
else
  echo "ffmpeg bulunamadi; video $OUTPUT_DIR/karsilastirma.avi olarak kaldi (MJPG, oynatilabilir)."
fi

echo "Metrikler: $OUTPUT_DIR/metrikler.csv"
