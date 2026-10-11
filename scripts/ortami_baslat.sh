#!/usr/bin/env bash
# Tum gozlem ortamini tek komutla ayaga kaldirir:
#   1) PX4 SITL + Gazebo (ruzgarli dunya, varsayilan: windy)
#   2) QGroundControl (kuruluysa; degilse atlanir, bilgi verir)
#   3) Ruzgar enjeksiyonu (scripts/ruzgar_enjekte.py, arka planda surekli)
#
# Her bilesen idempotent'tir: zaten calisiyorsa yeniden baslatilmaz,
# sadece bilgi verilir. PID'ler .run/ altina yazilir; durdurmak icin:
#   ./scripts/ortami_durdur.sh
#
# Kullanim:
#   ./scripts/ortami_baslat.sh [hafif|orta|siddetli] [world]
#   WORLD ve SIDDET varsayilan: orta / windy
set -uo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LOG_DIR="$PROJECT_DIR/logs"
RUN_DIR="$PROJECT_DIR/.run"
mkdir -p "$LOG_DIR" "$RUN_DIR"
cd "$PROJECT_DIR"

SIDDET="${1:-orta}"
WORLD="${2:-windy}"
QGC_APPIMAGE="$HOME/Applications/QGroundControl-x86_64.AppImage"

is_running() {
  # Surec, bu script tarafindan baslatilmamis olsa bile (orn. elle
  # baslatilmis bir onceki oturumdan) pgrep deseniyle tespit edilir -
  # PID dosyasi sadece bizim baslattigimizi hatirlamak icin, zorunlu degil.
  local pattern="$1"
  pgrep -f "$pattern" >/dev/null 2>&1
}

echo "=== 1) PX4 SITL + Gazebo (world=$WORLD) ==="
if is_running "gz sim --verbose=1 -r -s"; then
  echo "Zaten calisiyor (PID $(pgrep -f "gz sim --verbose=1 -r -s" | head -1))."
else
  # Gazebo onceki bir oturumda cokup/kapanip px4 surecini "instance 0"
  # kilidini tutar halde yetim birakmis olabilir (bkz. LOG.md) - bu durumda
  # yeni bir "make px4_sitl" denemesi "PX4 server already running for
  # instance 0" hatasiyla SESSIZCE basarisiz olur ve Gazebo hic acilmaz.
  # Once bu yetim sureci temizle.
  if is_running "px4_sitl_default/bin/px4"; then
    echo "Yetim kalmis eski bir PX4 sureci bulundu (Gazebo'suz) - temizleniyor..."
    pkill -f "px4_sitl_default/bin/px4" 2>/dev/null
    sleep 2
  fi

  WORLD="$WORLD" nohup "$PROJECT_DIR/scripts/run_sitl_gazebo.sh" \
    > "$LOG_DIR/px4_sitl_gazebo.log" 2>&1 &
  echo $! > "$RUN_DIR/px4_sitl.pid"
  disown
  echo "Baslatiliyor (PID $!), log: $LOG_DIR/px4_sitl_gazebo.log"
  echo -n "Gazebo'nun acilmasi bekleniyor"
  ok=0
  for _ in $(seq 1 30); do
    sleep 1
    echo -n "."
    if is_running "gz sim --verbose=1 -r -s"; then
      ok=1
      break
    fi
  done
  echo ""
  if [ "$ok" = "1" ]; then
    echo "Gazebo acildi (PID $(pgrep -f "gz sim --verbose=1 -r -s" | head -1))."
  else
    echo "HATA: Gazebo 30 saniyede acilmadi. Log'a bak:"
    echo "  tail -40 $LOG_DIR/px4_sitl_gazebo.log"
    tail -15 "$LOG_DIR/px4_sitl_gazebo.log" | grep -av "pxh>"
  fi
fi

echo ""
echo "=== 2) QGroundControl ==="
if is_running "QGroundControl-x86_64.AppImage"; then
  echo "Zaten calisiyor (PID $(pgrep -f "QGroundControl-x86_64.AppImage" | head -1))."
elif [ -x "$QGC_APPIMAGE" ]; then
  nohup "$QGC_APPIMAGE" > "$LOG_DIR/qgc.log" 2>&1 &
  echo $! > "$RUN_DIR/qgc.pid"
  disown
  echo "Baslatildi (PID $!), log: $LOG_DIR/qgc.log"
else
  echo "Bulunamadi: $QGC_APPIMAGE"
  echo "Kurulum icin: https://qgroundcontrol.com adresinden Linux AppImage indir."
fi

echo ""
echo "=== 3) Ruzgar enjeksiyonu (siddet=$SIDDET) ==="
if is_running "ruzgar_enjekte.py"; then
  echo "Zaten calisiyor (PID $(pgrep -f "ruzgar_enjekte.py" | head -1))."
  echo "Siddeti degistirmek icin once ./scripts/ortami_durdur.sh calistir."
else
  nohup python3 -u scripts/ruzgar_enjekte.py "$SIDDET" --world "$WORLD" \
    > "$LOG_DIR/ruzgar_enjekte.log" 2>&1 &
  echo $! > "$RUN_DIR/ruzgar.pid"
  disown
  echo "Baslatildi (PID $!), log: $LOG_DIR/ruzgar_enjekte.log"
fi

echo ""
echo "Hepsi hazir. QGroundControl'den arm edip Takeoff yaparak sallanmayi gozlemleyebilirsin."
echo "Durdurmak icin: ./scripts/ortami_durdur.sh"
