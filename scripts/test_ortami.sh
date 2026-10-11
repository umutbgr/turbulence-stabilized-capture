#!/usr/bin/env bash
# Turbulans test ortamini tek komutla baslatir:
#   1) Gazebo: worlds/turbulans_test.sdf (gorsel hedefli dunya) + GUI
#   2) PX4 SITL: kamerali drone (gz_x500_mono_cam)
#   3) ros_gz_bridge: kamera + IMU -> ROS2 (/camera/image_raw, /imu)
#   4) QGroundControl
#   5) Turbulans enjeksiyonu (scripts/ruzgar_enjekte.py)
#
# PX4-Autopilot klasorune hicbir dosya eklenmez. Gazebo bu script ile
# proje dunyasini acar; PX4 calisan dunyayi bulur ve drone'u oraya koyar.
#
# Kullanim:
#   ./scripts/test_ortami.sh low|medium|high      # hazir seviye (3 / 8 / 14 m/s)
#   ./scripts/test_ortami.sh 11                    # ortalama ruzgar, m/s (0-40)
#   ./scripts/test_ortami.sh 11 --yon 90           # ruzgar yonu, derece
#   ./scripts/test_ortami.sh high --kalkis         # otomatik arm + 5 m kalkis
#   ./scripts/test_ortami.sh medium --qgc-yok      # QGroundControl acma
#   ./scripts/test_ortami.sh --ruzgar 6            # sadece ruzgari degistir
#   ./scripts/test_ortami.sh --durdur              # hepsini durdur
set -uo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
PX4_BIN="$PX4_DIR/build/px4_sitl_default/bin/px4"
PX4_ROOTFS="$PX4_DIR/build/px4_sitl_default/rootfs"
WORLD_FILE="$PROJECT_DIR/worlds/turbulans_test.sdf"
WORLD_NAME="turbulans_test"
PX4_MODEL="gz_x500_mono_cam"
GZ_MODEL_NAME="x500_mono_cam_0"
BRIDGE_CONFIG="$PROJECT_DIR/config/gz_bridge.yaml"
QGC_APPIMAGE="$HOME/Applications/QGroundControl-x86_64.AppImage"
LOG_DIR="$PROJECT_DIR/logs"
RUN_DIR="$PROJECT_DIR/.run"
export GZ_IP=127.0.0.1

kullanim() {
  sed -n '2,19p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
  exit 1
}

# ---- Argumanlar ----
SEVIYE=""
YON=0
KALKIS=0
QGC=1
SADECE_RUZGAR=0
while [ $# -gt 0 ]; do
  case "$1" in
    --durdur) exec "$PROJECT_DIR/scripts/ortami_durdur.sh" ;;
    --yon) YON="${2:?--yon icin derece gir}"; shift ;;
    --kalkis) KALKIS=1 ;;
    --qgc-yok) QGC=0 ;;
    --ruzgar) SADECE_RUZGAR=1; SEVIYE="${2:?--ruzgar icin seviye gir}"; shift ;;
    -h|--help) kullanim ;;
    -*) echo "Bilinmeyen secenek: $1"; kullanim ;;
    *) SEVIYE="$1" ;;
  esac
  shift
done
SEVIYE="${SEVIYE:-medium}"

case "${SEVIYE,,}" in
  low|medium|high|hafif|orta|siddetli) ;;
  *)
    if ! [[ "$SEVIYE" =~ ^[0-9]+([.][0-9]+)?$ ]] || \
       ! awk -v v="$SEVIYE" 'BEGIN{exit !(v>=0 && v<=40)}'; then
      echo "HATA: '$SEVIYE' gecersiz. low | medium | high veya 0-40 arasi sayi (m/s) gir."
      exit 1
    fi ;;
esac

mkdir -p "$LOG_DIR" "$RUN_DIR"
cd "$PROJECT_DIR"

calisiyor() { pgrep -f "$1" >/dev/null 2>&1; }

ruzgar_baslat() {
  pkill -f "ruzgar_enjekte.py" 2>/dev/null && sleep 0.5
  nohup python3 -u "$PROJECT_DIR/scripts/ruzgar_enjekte.py" "$SEVIYE" --yon "$YON" \
    --world "$WORLD_NAME" --model "$GZ_MODEL_NAME" > "$LOG_DIR/ruzgar_enjekte.log" 2>&1 &
  echo $! > "$RUN_DIR/ruzgar.pid"; disown
  sleep 1
  if calisiyor "ruzgar_enjekte.py"; then
    head -1 "$LOG_DIR/ruzgar_enjekte.log"
  else
    echo "HATA: ruzgar enjeksiyonu baslamadi:"; tail -5 "$LOG_DIR/ruzgar_enjekte.log"
  fi
}

if [ "$SADECE_RUZGAR" = "1" ]; then
  echo "=== Ruzgar degistiriliyor (seviye=$SEVIYE, yon=$YON) ==="
  ruzgar_baslat
  exit 0
fi

# ---- On kontroller ----
[ -x "$PX4_BIN" ] || { echo "HATA: PX4 derlenmemis: $PX4_BIN (cd $PX4_DIR && make px4_sitl)"; exit 1; }
[ -f "$WORLD_FILE" ] || { echo "HATA: dunya dosyasi yok: $WORLD_FILE"; exit 1; }

# ---- Onceki ortami temizle (cakisma olmasin) ----
echo "=== 0) Onceki ortam temizleniyor ==="
"$PROJECT_DIR/scripts/ortami_durdur.sh" > /dev/null 2>&1
sleep 2

# ---- 1) Gazebo ----
echo "=== 1) Gazebo (dunya=$WORLD_NAME) ==="
# PX4'un model/plugin yollarini ve server.config'i (ApplyLinkWrench vb.) yukle.
set +u
# shellcheck disable=SC1091
. "$PX4_ROOTFS/gz_env.sh"
set -u
nohup gz sim --verbose=1 -r -s "$WORLD_FILE" > "$LOG_DIR/gazebo.log" 2>&1 &
echo $! > "$RUN_DIR/gz_server.pid"; disown
nohup gz sim -g > "$LOG_DIR/gazebo_gui.log" 2>&1 &
echo $! > "$RUN_DIR/gz_gui.pid"; disown

echo -n "Dunya bekleniyor"
ok=0
for _ in $(seq 1 30); do
  sleep 1; echo -n "."
  if gz topic -l 2>/dev/null | grep -q "^/world/$WORLD_NAME/clock"; then ok=1; break; fi
done
echo ""
[ "$ok" = "1" ] || { echo "HATA: Gazebo dunyasi acilmadi. Log: $LOG_DIR/gazebo.log"; tail -15 "$LOG_DIR/gazebo.log"; exit 1; }
echo "Gazebo hazir."

# ---- 2) PX4 SITL ----
echo "=== 2) PX4 SITL (model=$PX4_MODEL) ==="
(
  cd "$PX4_ROOTFS" && \
  PX4_SIM_MODEL="$PX4_MODEL" PX4_GZ_WORLD="$WORLD_NAME" \
  nohup "$PX4_BIN" -d > "$LOG_DIR/px4_sitl.log" 2>&1 &
  echo $! > "$RUN_DIR/px4_sitl.pid"
)
echo -n "Kamerali drone bekleniyor"
ok=0
for _ in $(seq 1 40); do
  sleep 1; echo -n "."
  if gz topic -l 2>/dev/null | grep -q "/model/$GZ_MODEL_NAME/link/camera_link/sensor/camera/image"; then ok=1; break; fi
done
echo ""
[ "$ok" = "1" ] || { echo "HATA: drone/kamera gelmedi. Log: $LOG_DIR/px4_sitl.log"; tail -15 "$LOG_DIR/px4_sitl.log"; exit 1; }
echo "Drone ve kamera hazir."

# ---- 3) ROS2 kopru ----
echo "=== 3) ros_gz_bridge (kamera + IMU -> ROS2) ==="
if [ -d /opt/ros/jazzy/share/ros_gz_bridge ]; then
  (
    set +u
    # shellcheck disable=SC1091
    . /opt/ros/jazzy/setup.bash
    nohup ros2 run ros_gz_bridge parameter_bridge --ros-args \
      -p config_file:="$BRIDGE_CONFIG" > "$LOG_DIR/gz_bridge.log" 2>&1 &
    echo $! > "$RUN_DIR/gz_bridge.pid"
  )
  echo "Baslatildi. ROS2 topic'leri: /camera/image_raw, /camera/camera_info, /imu, /clock"
else
  echo "UYARI: ros_gz_bridge kurulu degil. Kopru atlandi."
  echo "  Kurmak icin: sudo apt install ros-jazzy-ros-gz-bridge"
fi

# ---- 4) QGroundControl ----
echo "=== 4) QGroundControl ==="
if [ "$QGC" = "0" ]; then
  echo "Atlandi (--qgc-yok)."
elif [ -x "$QGC_APPIMAGE" ]; then
  nohup "$QGC_APPIMAGE" > "$LOG_DIR/qgc.log" 2>&1 &
  echo $! > "$RUN_DIR/qgc.pid"; disown
  echo "Baslatildi."
else
  echo "Bulunamadi: $QGC_APPIMAGE"
fi

# ---- 5) Turbulans ----
echo "=== 5) Turbulans (seviye=$SEVIYE, yon=$YON derece) ==="
ruzgar_baslat

# ---- 6) Opsiyonel otomatik kalkis ----
if [ "$KALKIS" = "1" ]; then
  echo "=== 6) Otomatik arm + kalkis ==="
  GCS_ARG=""
  [ "$QGC" = "0" ] && GCS_ARG="--gcs-yok"
  nohup python3 -u "$PROJECT_DIR/scripts/kalkis.py" --irtifa 5 $GCS_ARG \
    > "$LOG_DIR/kalkis.log" 2>&1 &
  echo $! > "$RUN_DIR/kalkis.pid"; disown
  echo -n "Kalkis bekleniyor"
  for _ in $(seq 1 90); do
    sleep 1; echo -n "."
    grep -q "Kalkis basladi\|HATA" "$LOG_DIR/kalkis.log" 2>/dev/null && break
  done
  echo ""
  tail -2 "$LOG_DIR/kalkis.log"
fi

echo ""
echo "Hazir. Arm + Takeoff yap (QGC veya --kalkis). Sallanma havada gorulur."
echo "Kamera goruntusu: Gazebo GUI > sag ust menu > 'Image Display' eklentisi."
echo "Ruzgari degistir:  ./scripts/test_ortami.sh --ruzgar <low|medium|high|sayi>"
echo "Durdur:            ./scripts/test_ortami.sh --durdur"
echo "Loglar:            $LOG_DIR/"
