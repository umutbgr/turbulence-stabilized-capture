# Optimizasyon Planı (Test Dosyası)

> **Revizyon notu (2026-10-05):** Bu dosyanın ilk sürümü yanlış bir kapsam
> üzerine kuruluydu (kamera/iletim gecikmesinin telafisi). Kullanıcı
> kapsamı düzeltti: proje **1. aşamada rüzgardan kaynaklanan
> sallanma/titreşime karşı görüntü stabilizasyonu**nu hedefliyor.
> Gecikme (latency) telafisi **2. aşama** olarak ileride ele alınacak,
> şimdilik kapsam dışı. Bu dosya yeni kapsama göre yeniden yazılmıştır.

## Problem tanımı

Drone, belirli bir rüzgar hızında uçarken sallanır/titrer; bu titreşim
kameraya da yansır ve görüntüde yüksek frekanslı sarsıntı (roll/jitter) ve
kare-kare öteleme kayması olarak görülür. Hedef: bu titreşime karşı
**düzgün (stabilize) bir görüntü** üretebilen, PX4 + ROS2 + Gazebo'da
gerçekçi rüzgar koşulları altında test edilebilen bir sistem kurmak.

Gecikmeli kameralarla ilgili optimizasyon (latency compensation) **2.
aşamaya** bırakıldı — kullanıcının notu: "ilk etapta rüzgardaki sallanmaya
karşı düzgün görüntü yakalayabilecek bir sistem" öncelikli.

## Seçilen yöntem: gyro + optical flow füzyonu (kullanıcı onayı)

Kullanıcının "profesyonel, gerçek hayattaki sorunları da çözecek" talebi
üzerine, gerçek gimbal-siz EIS (Electronic Image Stabilization) ve dijital
görüntü stabilizasyonu (DIS) sistemlerinde kullanılan füzyon yaklaşımı
seçildi:

1. **IMU gyro entegrasyonu** — yüksek frekanslı, düşük gecikmeli ama
   zamanla **bias nedeniyle kayan (drift)** bir roll tahmini verir.
2. **Görüntü tabanlı donus olcumu** (`FrameMotionEstimator`) —
   `goodFeaturesToTrack` + `calcOpticalFlowPyrLK` ile özellik takibi, ardından
   RANSAC ile robust bir 2B benzerlik dönüşümü (`estimateAffinePartial2D`)
   kestirimi. Dönüş bileşeni kameranın optik eksen etrafındaki rotasyonuna
   (roll) karşılık gelir; düşük frekanslı/bias'sız ama gürültülü ve
   düşük orandır.
3. **Kalman füzyonu** (`RollRateFusionFilter`) — gyro'nun yüksek bant
   genişliğini, görüntünün bias'sız ölçümüyle düzeltir; durum: `[theta
   (roll), bias (gyro bias)]`. Bu, gerçek sistemlerde "senior mühendislerin
   bile zorlandığı" klasik problemdir: gyro bias tahmini ve doğru
   kovaryans yayılımı ile iki farklı-karakterli sensörün tutarlı füzyonu.
4. **Trajektori yumuşatma** (`TranslationTrajectorySmoother`) — rotasyon
   dışında kalan öteleme titremesini (pitch/yaw kaynaklı görünür kayma,
   vibrasyon) kümülatif yörüngenin düşük geçirgen filtrelenmesiyle
   bastırır (OpenCV videostab / Gyroflow'un kullandığı klasik "trajectory
   smoothing" tekniği).

Her kare, füzyon filtresinin verdiği roll tahminine göre ters döndürülüp
(`warpAffine` + `getRotationMatrix2D`) trajektori düzeltmesiyle ötelenerek
yayınlanır.

## Neden bu füzyon?

- Sadece gyro: hassas ve hızlı ama bias nedeniyle zamanla kayar (drift).
- Sadece optical flow: bias'sız ama gürültülü, düşük dokulu sahnelerde
  (örn. gökyüzü, düz zemin) güvenilirliği düşer, ve düşük orandır (her
  karede çalışması gerekir, gecikmeli olabilir).
- Füzyon: gyro'nun hızını, görüntünün bias düzeltmesini kullanır — gerçek
  gimbal/EIS sistemlerinde (DJI, GoPro HyperSmooth, Gyroflow) kullanılan
  yöntem.

## Bulunan ve düzeltilen gerçek bir hata: işaret (yön) kuralı çatışması

`scripts/run_demo.sh` ile oluşturulan bağımsız test (bkz. "Nasıl gözlemlenir"
bölümü) ilk çalıştırıldığında stabilizasyonun neredeyse hiç işe yaramadığını
gösterdi (roll jitter'da sadece %11.6 iyileşme). Kök neden incelendi:

- `cv::estimateAffinePartial2D` standart matematik yakınsamasıyla (CCW
  pozitif) bir dönüş matrisi döndürür: `atan2(M(1,0), M(0,0)) = +theta`.
- `cv::getRotationMatrix2D` (render VE düzeltme adımlarında kullanılan
  fonksiyon) ise **ters işaret kuralı** kullanır: `angle=+A` verildiğinde
  üretilen matris `atan2(M(1,0), M(0,0)) = -A` olur.
- `FrameMotionEstimator`, ilk yazımında bu farkı hesaba katmadan doğrudan
  `atan2(b, a)` döndürüyordu — yani görüntü tabanlı ölçüm, gyro/düzeltme
  ile **ters yönlü** çalışıyordu. Kalman füzyonu, birbirini iptal eden iki
  zıt işaretli sinyali birleştirmeye çalışınca filtre sapıyordu
  (`gyro_bias_est` değeri gerçek değerin (0.01 rad/s) çok üzerine
  çıkıyordu, tahmini roll gerçek değerden bağımsızlaşıyordu).
- **Düzeltme:** `frame_motion_estimator.cpp` içinde
  `motion.roll_delta_rad = -std::atan2(b, a);` (eksi işaretiyle). Düzeltme
  sonrası aynı test: roll jitter iyileşmesi %11.6 → %45.1, öteleme jitter
  iyileşmesi %2.8 → %20.5 (orta şiddet rüzgar senaryosunda).

Bu, tam olarak "senior mühendislerin bile yaşadığı" türden bir hataydı —
iki farklı OpenCV fonksiyonunun açı işareti kuralı farklı, ve kodu okuyarak
fark etmek kolay değil; ancak gerçek bir sayısal test (sentetik ama bilinen
gerçek değerle karşılaştırma) anında ortaya çıkardı. Bu da neden gerçek bir
test ortamı/demo kurmanın (sadece "kod derleniyor" demekten çok daha
değerli) gerekli olduğunu gösteriyor.

## Bulunan ve düzeltilen ikinci bir gerçek sorun: Gazebo'da rüzgar etkisiz kalıyordu

Kullanıcı gerçek PX4 SITL + Gazebo'da arm edip kalkış yaptığında rüzgarın
drone'u hiç etkilemediğini bildirdi. Kök neden araştırıldı:

- PX4, Gazebo'nun `WindEffects` sistemini (`gz-sim-wind-effects-system`)
  **her dünyaya otomatik yüklüyor** (`src/modules/simulation/gz_bridge/server.config`
  üzerinden, `GZ_SIM_SERVER_CONFIG_PATH` ile). `windy.sdf`'teki
  `<wind><linear_velocity>5 2 0</linear_velocity></wind>` de doğru okunuyor.
- AMA `WindEffects` sistemi, kuvveti SADECE `<enable_wind>true</enable_wind>`
  işaretli link'lere uyguluyor. PX4'ün `x500`/`x500_base` araç modellerinde
  (`Tools/simulation/gz/models/x500_base/model.sdf`) **hiçbir link'te
  `enable_wind` yok** — doğrulandı: `grep -rl enable_wind .../models/`
  boş döndü. Sonuç: rüzgar kuvveti hesaplanıyor ama hiçbir zaman drone'a
  uygulanmıyor.
- Referans olarak Gazebo'nun kendi `/usr/share/gz/gz-sim8/worlds/wind.sdf`
  dünyasına bakıldı — orada hem `WindEffects` plugin'i açıkça yüklü hem de
  rüzgardan etkilenecek her link'te `<enable_wind>true</enable_wind>` var.
  PX4'ün `windy.sdf`'i bu ikinci parçayı (araç tarafını) hiç içermiyor.

**Çözüm (PX4-Autopilot'a hiç dokunmadan):** Model dosyalarını değiştirmek
yerine (ayrı bir git deposu, otomatik değiştirilmedi), zaten yüklü olan
`ApplyLinkWrench` sistemine (`gz-sim-apply-link-wrench-system`, bu da
server.config'te hazır) **çalışan simülasyona gz-transport üzerinden
doğrudan kuvvet yayınlayarak** aynı etki (ve proje için daha kontrollü,
tekrarlanabilir bir rüzgar modeli) sağlandı:
`scripts/ruzgar_enjekte.py` — `/world/<dunya>/wrench` topic'ine
`gz.msgs.EntityWrench` mesajı yayınlar, `demo_output` ile aynı iki-sinüzoid
esinti modelini (1.3 Hz + 3.7 Hz) kullanır, aynı hafif/orta/siddetli
şiddet seviyeleri. Doğrulama: `gz topic -i -t /world/windy/wrench` ile
publisher/subscriber bağlantısı onaylandı (ApplyLinkWrench sistemi tek
subscriber olarak görünüyor).

```sh
python3 scripts/ruzgar_enjekte.py orta   # hafif | orta | siddetli
# Ctrl+C ile durdurulunca kuvvet de aninda kesilir (persistent degil)
```

Not: Drone YERDEYKEN (disarmed/landed) bu kuvvet zemin sürtünmesi
nedeniyle görünür bir etki yaratmaz — gözlemlemek için QGroundControl'den
arm edip Takeoff yapmak gerekir.

## Nasıl gözlemlenir / denenir (PX4 SITL + ROS2 köprüsü olmadan)

`ros_gz_bridge` henüz kurulmadığından gerçek SITL testi için biraz daha
altyapı gerekiyor (bkz. "Sonraki adımlar"). Bu arada, **gerçek stabilizasyon
sınıflarını** (ROS2/rclcpp olmadan, sadece OpenCV+Eigen) çalıştıran bağımsız
bir demo eklendi:

```sh
./scripts/run_demo.sh hafif    # ~3 derece / ~4 px genlikli sallanma
./scripts/run_demo.sh orta     # ~3-4.5 derece / ~10-15 px (varsayilan)
./scripts/run_demo.sh siddetli # ~6-9 derece / ~20-30 px
```

Çıkış (`demo_output/`):
- `karsilastirma.mp4` — sentetik, sallanan (ham) kamera görüntüsü ile
  stabilize edilmiş halinin **yan yana** videosu. Alt yazıda her karede
  gerçek roll açısı ve filtre tahmini gösterilir.
- `metrikler.csv` — kare bazında gerçek roll, füzyon tahmini, gyro bias
  tahmini, stabilizasyon öncesi/sonrası jitter (derece ve piksel).
- stdout'ta RMS jitter özet karşılaştırması.

Sentetik senaryo: `t` zamanında `roll_true(t)` ve `translation_true(t)`,
iki sinüzoidin toplamı olarak (1.3 Hz "yavaş esinti" + 3.7 Hz "mekanik
titreşim") üretiliyor; IMU, bu sinyalin analitik türevine gerçekçi bias
(0.01 rad/s) ve gürültü (std 0.005 rad/s) eklenerek simüle ediliyor; kamera
görüntüsü ise dokulu bir sahnenin bu sinyale göre döndürülüp ötelenmiş
kırpması. Bu, gerçek PX4 SITL verisi DEĞİL — ama pipeline'ın matematiğini
ve kod yollarını gerçek sınıflarla doğrulamak için yeterli ve hızlı.

## Fiziksel kabul ve sınırlamalar (açıkça not edilmeli)

- `estimateAffinePartial2D`'nin döndürdüğü 2B dönüş, kameranın **optik
  eksen etrafındaki (roll)** rotasyonuna karşılık gelir. Pitch/yaw
  rotasyonları (uzak sahne için) görüntüde öteleme gibi görünür —
  bu yüzden onları ayrı olarak `TranslationTrajectorySmoother` ile ele
  alıyoruz, rotasyon olarak değil.
- Gyro'nun hangi ekseninin kameranın roll eksenine karşılık geldiği, IMU
  ile kameranın montaj hizalamasına bağlıdır. Şu an `msg->angular_velocity.z`
  kullanılıyor ve kamera optik ekseninin drone body +z ekseniyle hizalı
  olduğu **varsayılıyor**. Gerçek donanımda bu varsayım doğrulanmalı veya
  bir eksen dönüşümü (extrinsic calibration) eklenmelidir.
- Çok düşük dokulu sahnelerde (`FrameMotionEstimator` < 12 inlier
  bulursa) görüntü ölçümü atlanır, sadece gyro entegrasyonu kullanılır
  (drift birikebilir) — bu normal ve beklenen bir "graceful degradation".

## ROS2 / Gazebo sürümü ve rüzgar testi

- Kurulu ortam: **ROS2 Jazzy + Gazebo Harmonic (gz-sim 8.15)**, Ubuntu
  24.04. `~/PX4-Autopilot` zaten klonlu ve `px4_sitl_default` ile build
  edilmiş.
- Kullanıcı notu: "aşırı uzun ömürlü olmasına gerek yok, proje ömrü
  biterse farklı bir ROS2/Gazebo kombinasyonuna geçmeye hazır olsun." Bu
  nedenle `ruzgar_stabilizasyon` paketi sadece standart ROS2 arayüzlerine
  bağımlı: `sensor_msgs/msg/Image`, `sensor_msgs/msg/Imu`. PX4'e özel
  mesaj tiplerine (`px4_msgs`) veya Gazebo'ya özel API'lere **doğrudan
  bağımlılık yok** — hangi köprüden (ros_gz_bridge, MAVROS, gerçek
  sürücü) geldiği önemsiz.
- **Rüzgar testi (doğrulanmış, PX4 dokümantasyonundan):** PX4 Gazebo
  Harmonic entegrasyonu `PX4_GZ_WORLD` ortam değişkenini destekliyor;
  PX4'ün kendi hazır `windy` dünyası (`Tools/simulation/gz/worlds/windy.sdf`,
  `<wind><linear_velocity>5 2 0</linear_velocity></wind>`) doğrudan
  kullanılabilir:
  ```sh
  PX4_GZ_WORLD=windy make px4_sitl gz_x500
  # veya
  make px4_sitl gz_x500_windy
  ```
- Farklı rüzgar hızlarını test etmek için bu projenin `../worlds/`
  klasöründe `windy.sdf`'e dayanan 3 varyant hazırlandı:
  `ruzgar_hafif.sdf` (~3 m/s), `ruzgar_orta.sdf` (~8.5 m/s),
  `ruzgar_siddetli.sdf` (~15.8 m/s). Bunların PX4 tarafından bulunması
  için `PX4-Autopilot/Tools/simulation/gz/worlds/` altına sembolik link
  olarak eklenmesi gerekiyor (bkz. `scripts/run_sitl_gazebo.sh` içindeki
  talimat) — bu adım **PX4-Autopilot checkout'unu değiştirdiği için
  otomatik yapılmadı**, kullanıcı onayıyla manuel çalıştırılmalı.

## Test planı

1. **Birim/offline test:** Sabit test görüntüleri + sentetik roll/
   translation jitter enjekte edilmiş bir sekans ile `FrameMotionEstimator`
   ve `RollRateFusionFilter`'ın tahminini bilinen gerçek değerle karşılaştır.
2. **SITL rüzgar testi:** `ruzgar_hafif` / `ruzgar_orta` / `ruzgar_siddetli`
   dünyalarında uçuş yaparken `/ruzgar_stabilizasyon_node/roll_jitter_rad`
   ve `/ruzgar_stabilizasyon_node/translation_jitter_px` metriklerini
   karşılaştır; rüzgar arttıkça stabilizasyon kalitesinin nasıl
   bozulduğunu gözlemle.
3. **Metrik toplama:** `stabilizasyon_metrikleri_py` (Python)
   `stabilization_logger` node'u, jitter metriklerini zaman damgasıyla
   CSV'ye yazar.

## Kullanılmayan ama not edilen alternatifler

- Tam 3B (quaternion) EKF ile pitch/yaw'ı da gyro üzerinden tahmin edip
  kamera intrinsics (K) ile reprojeksiyon yapmak (Gyroflow'un yaptığı
  gibi): daha genel ama kamera kalibrasyonu + daha karmaşık matematik
  gerektirir. Roll-only + ayrı translation-smoothing yaklaşımı, çoğu
  rüzgar-kaynaklı titreşim senaryosu için yeterli ve daha basit; ihtiyaç
  görülürse bu notla birlikte genişletilebilir.
- Öğrenme tabanlı stabilizasyon (deep video stabilization): GPU gerektirir,
  companion computer hedefiyle şimdilik kapsam dışı.

## Sonraki adımlar (henüz yapılmadı, onay gerektirir)

- [ ] Kalman filtresi kovaryans/süreç gürültüsü ayarının ince ayarı
      (demo'da %45/%20 iyileşme elde edildi; gerçek EIS sistemleri genelde
      daha yüksek oranlara çıkar — `RollRateFusionFilter`'ın başlangıç
      kovaryansı ve `TranslationTrajectorySmoother`'ın `alpha` değeri
      üzerinde deneysel ayar yapılabilir, bkz. `scripts/run_demo.sh`).
- [ ] `ros_gz_bridge` ile Gazebo kamera + IMU topic'lerinin ROS2'ye
      köprülenmesi (gerçek SITL testi için şart).
- [ ] IMU-kamera eksen hizalaması varsayımının doğrulanması/düzeltilmesi.
- [ ] `ruzgar_*.sdf` dünyalarının PX4-Autopilot'a sembolik link ile
      eklenmesi (kullanıcı onayıyla, manuel).
- [ ] Birim testlerinin (gtest) eklenmesi.
- [ ] **2. aşama (ileride):** Kamera/iletim hattı gecikmesinin telafisi
      (zaman senkronizasyonu + tahmin tabanlı) — bu oturumun kapsamı
      dışında, ayrı bir görev olarak ele alınacak.
