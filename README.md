# px4-ruzgar-goruntu-stabilizasyon

Rüzgardan kaynaklanan sallanma/titreşime karşı drone kamera görüntüsünü
stabilize eden, PX4 + MAVLink + ROS2 + Gazebo ile test edilen bir proje.

> **Not:** Kamera/iletim hattı gecikmesinin (latency) telafisi **2. aşama**
> olarak planlandı, bu depo şimdilik sadece 1. aşamayı (rüzgar/titreşim
> stabilizasyonu) kapsıyor. Detaylar ve gerekçeler:
> [`docs/optimizasyon_plani.md`](docs/optimizasyon_plani.md).
> Yapılan işlerin günlüğü: [`LOG.md`](LOG.md).

## Yaklaşım (özet)

Gerçek gimbal-siz EIS sistemlerinde kullanılan yöntem: IMU gyro + optical
flow tabanlı görüntü ölçümünün Kalman füzyonu (roll + gyro bias tahmini),
artı öteleme titremesi için trajektori yumuşatma:

```
IMU (sensor_msgs/Imu)      ──> RollRateFusionFilter (gyro predict) ─┐
                                                                     ├─> warpAffine ─> /ruzgar_stabilizasyon_node/stabilized
kamera (sensor_msgs/Image) ──> FrameMotionEstimator (optical flow) ─┤
                                │                                   │
                                └─> RollRateFusionFilter.update()    │
                                └─> TranslationTrajectorySmoother ───┘
```

## Dizin yapısı

```
docs/optimizasyon_plani.md              optimizasyon yöntemi kararları + test planı
LOG.md                                  yapılan işlerin kronolojik günlüğü
worlds/ruzgar_{hafif,orta,siddetli}.sdf PX4 windy.sdf tabanlı, farklı rüzgar hızlı Gazebo dünyaları
ros2_ws/src/ruzgar_stabilizasyon/       ana algoritma paketi (C++, ament_cmake)
ros2_ws/src/stabilizasyon_metrikleri_py/ jitter metriklerini CSV'ye yazan logger (Python, ament_python)
scripts/ortami_baslat.sh                PX4+Gazebo+QGC+rüzgarı TEK KOMUTLA başlatır (idempotent)
scripts/ortami_durdur.sh                yukarıdakini durdurur
scripts/run_sitl_gazebo.sh              sadece PX4 SITL + Gazebo (rüzgarlı dünya) başlatma betiği
scripts/ruzgar_enjekte.py               çalışan simülasyona gerçek zamanlı rüzgar kuvveti enjekte eder
scripts/run_demo.sh                     bağımsız demo (PX4/Gazebo gerekmez, bkz. aşağıda)
demo_output/                            run_demo.sh çıktıları (video + CSV)
```

## Gereksinimler (bu makinede doğrulandı)

- ROS2 Jazzy (`/opt/ros/jazzy`)
- Gazebo Harmonic / gz-sim 8.x
- OpenCV 4.6, Eigen3 3.4, `cv_bridge`
- `~/PX4-Autopilot` (klonlu, `px4_sitl_default` ile build edilmiş;
  `PX4_GZ_WORLD` ile rüzgarlı dünya seçimi PX4'ün kendi dokümantasyonunda
  doğrulandı)

Henüz kurulu değil, SITL entegrasyonu için gerekecek: `ros_gz_bridge`
(Gazebo <-> ROS2 kamera/IMU topic köprüsü).

## Türbülans test ortamı (ana yöntem)

Kameralı drone (`gz_x500_mono_cam`) + görsel hedefli dünya
(`worlds/turbulans_test.sdf`) + türbülans. PX4-Autopilot klasörüne dosya eklemez.

```bash
./scripts/test_ortami.sh low|medium|high     # hazır seviye: 3 / 8 / 14 m/s
./scripts/test_ortami.sh 11                   # ortalama rüzgar, m/s (0-40)
./scripts/test_ortami.sh 11 --yon 90          # rüzgar yönü, derece
./scripts/test_ortami.sh high --kalkis        # otomatik arm + 5 m kalkış
./scripts/test_ortami.sh medium --qgc-yok     # QGroundControl açma
./scripts/test_ortami.sh --ruzgar 6           # çalışırken sadece rüzgarı değiştir
./scripts/test_ortami.sh --durdur             # hepsini durdur
```

Türbülans modeli (`scripts/ruzgar_enjekte.py`): ortalama rüzgar +
Dryden'e yakın Gauss-Markov türbülans + rastgele ani esinti + dönme
türbülansı (tork). Ayar sabitleri dosyanın başında.

ROS2 topic'leri (`config/gz_bridge.yaml`): `/camera/image_raw`,
`/camera/camera_info`, `/imu`, `/clock`. `params.yaml` ile aynı.
Köprü için bir kez: `sudo apt install ros-jazzy-ros-gz-bridge`.

## Eski: windy dünyası ile başlat/durdur

PX4 SITL + Gazebo (rüzgarlı dünya) + QGroundControl + rüzgar enjeksiyonunu
tek seferde ayağa kaldırmak için:

```bash
./scripts/ortami_baslat.sh orta windy   # [siddet] [world], ikisi de opsiyonel
```

Her bileşen **idempotent**'tir — zaten çalışıyorsa yeniden başlatılmaz,
sadece bilgi verir (çakışan ikinci bir PX4/Gazebo/QGC örneği açılmaz).
Loglar `logs/` altına yazılır. Durdurmak için:

```bash
./scripts/ortami_durdur.sh
```

## Hemen deneyip gözlemlemek istersen (PX4/Gazebo gerekmez)

`ros_gz_bridge` henüz kurulmadığı için tam SITL testi için biraz daha
altyapı gerekiyor. Ama gerçek stabilizasyon kodunu hemen görmek için:

```bash
./scripts/run_demo.sh orta   # hafif | orta | siddetli
```

Bu, sentetik (ama bilinen gerçek değerli) bir rüzgar sallanması üretip
gerçek `RollRateFusionFilter` + `FrameMotionEstimator` +
`TranslationTrajectorySmoother` sınıflarını çalıştırır ve
`demo_output/karsilastirma.mp4` (sallanan vs stabilize edilmiş, yan yana)
ile `demo_output/metrikler.csv` (kare bazında sayısal veri) üretir.

Bu demo sayesinde, görüntü tabanlı dönüş ölçümünün (`estimateAffinePartial2D`)
render/düzeltme adımlarıyla (`getRotationMatrix2D`) ters işaretli
çalıştığı **gerçek bir hata** bulunup düzeltildi — detaylar
`docs/optimizasyon_plani.md` ve `LOG.md`'de.

## Build

```bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
```

Bu komutla paket **gerçekten derlendi ve çalıştırıldı** (bkz. LOG.md) —
`ruzgar_stabilizasyon_node` parametreleri yükleyip başlıyor.

## Çalıştırma (rüzgar testi)

1. **(Tek seferlik, manuel)** Proje dünyalarını PX4'e bağla:
   ```bash
   ln -s "$(pwd)/worlds/ruzgar_orta.sdf" \
     ~/PX4-Autopilot/Tools/simulation/gz/worlds/ruzgar_orta.sdf
   # ruzgar_hafif.sdf ve ruzgar_siddetli.sdf için de aynısı
   ```
2. Terminal 1 — PX4 SITL + rüzgarlı Gazebo dünyası:
   ```bash
   WORLD=ruzgar_orta ./scripts/run_sitl_gazebo.sh
   # sembolik link atlanırsa, PX4'ün hazır 'windy' dünyasıyla da test edilebilir (varsayılan):
   # ./scripts/run_sitl_gazebo.sh
   ```
3. **Önemli:** PX4'ün `windy`/`ruzgar_*` dünyaları, rüzgar verisini doğru
   yüklüyor ama x500 araç modelinde `enable_wind` olmadığı için bu kuvvet
   **drone'a hiç uygulanmıyor** (kök neden: `docs/optimizasyon_plani.md`).
   Gerçek bir sallanma görmek için Terminal 2'de:
   ```bash
   python3 scripts/ruzgar_enjekte.py orta   # hafif | orta | siddetli
   ```
   Bu, çalışan simülasyona gz-transport üzerinden doğrudan kuvvet
   yayınlar (PX4-Autopilot'a hiçbir dosya eklenmez/değiştirilmez).
   Drone **yerdeyken** etkisi görünmez (zemin sürtünmesi) — QGroundControl
   ile arm edip Takeoff yaptıktan sonra sallanma hemen gözlenir.
4. Terminal 3 — stabilizasyon node'u:
   ```bash
   cd ros2_ws && source install/setup.bash
   ros2 launch ruzgar_stabilizasyon sitl_test.launch.py
   ```
5. Terminal 4 (opsiyonel) — jitter metriklerini CSV'ye kaydet:
   ```bash
   source install/setup.bash
   ros2 run stabilizasyon_metrikleri_py stabilization_logger
   ```

## Durum / eksikler

Bu bir **başlangıç iskeletidir**: `ruzgar_stabilizasyon` paketi
derlenip (`colcon build`) node olarak çalıştırıldı ve parametreleri
yükleyip beklemeye geçtiği doğrulandı, ama henüz gerçek PX4 SITL +
Gazebo kamera/IMU verisiyle uçuş testinden geçmedi. Bilinen eksikler
`docs/optimizasyon_plani.md` → "Sonraki adımlar" bölümünde listeli; en
önemlisi Gazebo kamera/IMU topic'lerini ROS2'ye bağlayan
`ros_gz_bridge` konfigürasyonunun yazılması.
