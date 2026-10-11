#!/usr/bin/env bash
# ortami_baslat.sh ile baslatilan surecleri (PX4 SITL+Gazebo, QGroundControl,
# ruzgar enjeksiyonu) .run/ altindaki PID dosyalarina gore durdurur.
#
# Not: PX4 SITL + Gazebo bir surec agaci baslatir (make -> cmake -> px4 ->
# gz sim). Sadece ilk PID'i oldurmek yeterli olmayabilir; bu yuzden tum
# agac icin pkill ile ilgili ikili/komut desenleri de hedeflenir.
set -uo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RUN_DIR="$PROJECT_DIR/.run"

stop_by_pidfile() {
  local name="$1" pid_file="$2"
  if [ -f "$pid_file" ]; then
    local pid
    pid="$(cat "$pid_file" 2>/dev/null)"
    if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
      kill "$pid" 2>/dev/null
      echo "$name durduruldu (PID $pid)."
    fi
    rm -f "$pid_file"
  fi
}

echo "=== Kalkis yardimcisi durduruluyor ==="
stop_by_pidfile "kalkis.py" "$RUN_DIR/kalkis.pid"

echo ""
echo "=== ROS2 kopru durduruluyor ==="
stop_by_pidfile "ros_gz_bridge" "$RUN_DIR/gz_bridge.pid"
pkill -f "ros_gz_bridge/parameter_bridge" 2>/dev/null && echo "(kalan surecler de temizlendi)"

echo ""
echo "=== Ruzgar enjeksiyonu durduruluyor ==="
stop_by_pidfile "ruzgar_enjekte.py" "$RUN_DIR/ruzgar.pid"
pkill -f "ruzgar_enjekte.py" 2>/dev/null && echo "(kalan surecler de temizlendi)"

echo ""
echo "=== QGroundControl durduruluyor ==="
stop_by_pidfile "QGroundControl" "$RUN_DIR/qgc.pid"
pkill -f "QGroundControl-x86_64.AppImage" 2>/dev/null
pkill -f "/usr/bin/QGroundControl" 2>/dev/null && echo "(kalan surecler de temizlendi)"

echo ""
echo "=== PX4 SITL + Gazebo durduruluyor ==="
stop_by_pidfile "PX4 SITL" "$RUN_DIR/px4_sitl.pid"
# run_sitl_gazebo.sh bir surec agaci baslatiyor (make/cmake/px4/gz sim);
# tek PID yeterli olmadigindan ilgili tum surecleri hedefle.
pkill -f "px4_sitl_default/bin/px4" 2>/dev/null
pkill -f "gz sim --verbose=1 -r -s" 2>/dev/null
pkill -f "gz sim -g" 2>/dev/null
rm -f "$RUN_DIR/gz_server.pid" "$RUN_DIR/gz_gui.pid"
echo "(ilgili tum PX4/Gazebo surecleri hedeflendi)"

echo ""
echo "Durduruldu. Yeniden baslatmak icin: ./scripts/test_ortami.sh <low|medium|high|sayi>"
