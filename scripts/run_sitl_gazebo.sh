#!/usr/bin/env bash
# PX4 SITL'i, ruzgar plugin'i etkin bir Gazebo Harmonic dunyasinda baslatir.
#
# PX4_GZ_WORLD mekanizmasi PX4'un kendi dokumantasyonunda dogrulanmistir
# (docs/en/sim_gazebo_gz/index.md, "Specify World"): PX4 bu dunyalari
# $PX4_DIR/Tools/simulation/gz/worlds/<isim>.sdf altinda arar.
#
# Bu projenin ../worlds/ altindaki ruzgar_hafif.sdf / ruzgar_orta.sdf /
# ruzgar_siddetli.sdf dosyalari, PX4'un kendi windy.sdf'ine dayanir ama
# farkli ruzgar hizlariyla (~3 / ~8.5 / ~15.8 m/s). PX4'un bunlari
# bulabilmesi icin ONCE asagidaki gibi (manuel, tek seferlik) sembolik
# link olusturulmasi gerekir - bu script PX4-Autopilot checkout'una
# otomatik dosya eklemez:
#
#   ln -s "$(pwd)/../worlds/ruzgar_hafif.sdf" \
#     "$PX4_DIR/Tools/simulation/gz/worlds/ruzgar_hafif.sdf"
#   (ruzgar_orta.sdf ve ruzgar_siddetli.sdf icin de ayni sekilde)
#
# Kurulumdan sonra:
#   WORLD=ruzgar_orta ./run_sitl_gazebo.sh
set -euo pipefail

PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
WORLD="${WORLD:-windy}"  # kurulum yapilmadiysa PX4'un hazir 'windy' dunyasini kullan

if [ ! -d "$PX4_DIR" ]; then
  echo "PX4-Autopilot bulunamadi: $PX4_DIR (PX4_DIR env degiskeniyle belirtebilirsin)" >&2
  exit 1
fi

cd "$PX4_DIR"

export PX4_SIM_MODEL="${PX4_SIM_MODEL:-gz_x500}"
export PX4_GZ_WORLD="$WORLD"

echo "PX4 SITL + Gazebo baslatiliyor (model=$PX4_SIM_MODEL, world=$PX4_GZ_WORLD)..."
make px4_sitl "$PX4_SIM_MODEL"

# TODO: ros_gz_bridge kurulumu + kamera/IMU topic koprusu eklenecek
# (bkz. docs/optimizasyon_plani.md "Sonraki adimlar").
