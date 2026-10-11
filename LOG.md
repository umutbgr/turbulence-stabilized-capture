# Çalışma Günlüğü

Bu dosya, projede yapılan işleri kronolojik olarak kaydeder. Her oturumda
yeni bir `##` başlığı altında eklenir, önceki girdiler silinmez.

## 2026-10-05 — Kapsam düzeltmesi (ÖNEMLİ)

Kullanıcı ilk taslaktan sonra kapsamı düzeltti: proje **gecikme (latency)
telafisi değil**, **rüzgardan kaynaklanan sallanma/titreşime karşı görüntü
stabilizasyonu** hakkında.

- **1. aşama (şimdiki odak):** Belirli bir rüzgar hızında drone'un
  sallanmasına/titremesine karşı düzgün (stabilize) görüntü yakalayabilen
  bir sistem. PX4 SITL + Gazebo'da rüzgar simülasyonu altında test
  edilecek.
- **2. aşama (daha sonra, şimdilik kapsam dışı):** Kamera/iletim hattındaki
  latency'nin telafisi. İlk taslakta yazılan `artificial_delay_sec` /
  "gecikme telafisi" çerçevesi bu nedenle YANLIŞ kapsamdaydı ve
  yeniden ele alınacak (bkz. aşağıdaki revizyon notu).
- Klasör adı (`px4-gecikme-toleransli-goruntu-isleme`) ve bazı dosya/değişken
  adları ("gecikme_goruntu" vb.) ilk (hatalı) kapsamdan kaldı; kullanıcıyla
  yeniden adlandırma konusu henüz netleşmedi, şimdilik isimler korunuyor
  ama anlamı "titreşim/sallanma stabilizasyonu" olarak güncellendi.

## 2026-10-05 — Proje başlangıcı

- Klasör oluşturuldu: `~/Desktop/projeler/px4-gecikme-toleransli-goruntu-isleme/`
- Kullanıcıyla optimizasyon yöntemi seçimi netleştirildi (bkz.
  `docs/optimizasyon_plani.md`): zaman senkronizasyonu + Kalman tahmini +
  optical flow telafisinin kombinasyonu.
- Sistem taraması yapıldı: ROS2 Jazzy, Gazebo Sim 8.15 (Harmonic), OpenCV
  4.6.0, Eigen3 3.4.0, `cv_bridge` kurulu bulundu; `~/PX4-Autopilot` zaten
  klonlu ve `px4_sitl_default` ile build edilmiş durumda.
- ROS2 iş alanı iskeleti kuruldu:
  - `ros2_ws/src/gecikme_goruntu` (ament_cmake, C++): ana algoritma paketi.
    - `time_sync_buffer.hpp`: zaman damgalı ring buffer (template).
    - `kalman_predictor.hpp/.cpp`: sabit hızlı Kalman filtresi (Eigen).
    - `optical_flow_compensator.hpp/.cpp`: Farneback optical flow ile
      kare telafisi (OpenCV).
    - `gecikme_goruntu_node.cpp`: üç bileşeni birleştiren ROS2 node'u.
    - `launch/sitl_test.launch.py`, `config/params.yaml`.
  - `ros2_ws/src/gecikme_metrikleri_py` (ament_python): latency/metrik
    kaydını CSV'ye yazan basit bir Python node'u (python kullanımı:
    grafik/analiz amaçlı, performans kritik yol değil).
  - `scripts/run_sitl_gazebo.sh`: PX4 SITL + Gazebo Harmonic + ROS2
    node'larını tek komutla başlatan yardımcı betik (henüz köprü/bridge
    konfigürasyonu eksik, bkz. TODO).
- Henüz yapılmadı / bir sonraki oturuma bırakıldı:
  - `colcon build` ile gerçek derleme denemesi.
  - PX4 SITL ↔ ROS2 köprüsünün (uXRCE-DDS veya ros_gz_bridge) gerçek
    konfigürasyonu.
  - Birim testleri.

## 2026-10-05 — Kapsam düzeltmesi sonrası: gerçek stabilizasyon koduna geçiş

Kapsam düzeltmesinden sonra (yukarıdaki not), proje klasörü ve paketler
yeniden adlandırıldı ve kod sıfırdan, doğru kapsamla yazıldı:

- **Klasör:** `px4-gecikme-toleransli-goruntu-isleme` →
  `px4-ruzgar-goruntu-stabilizasyon`.
- **C++ paketi:** `gecikme_goruntu` → `ruzgar_stabilizasyon`. Eski
  `kalman_predictor.*`, `optical_flow_compensator.*`, `gecikme_goruntu_node.cpp`
  ve `time_sync_buffer.hpp` **silindi** (yanlış kapsamdaydı / bu kapsamda
  gereksizdi — `TimeSyncBuffer` latency-buffer kullanım senaryosu için
  tasarlanmıştı, stabilizasyonda tek bir "önceki kare" yeterli olduğundan
  kaldırıldı). Yerine yazılanlar:
  - `roll_rate_fusion_filter.hpp/.cpp`: gyro + görüntü ölçümünü fuze eden
    2 durumlu Kalman filtresi (roll, gyro bias).
  - `frame_motion_estimator.hpp/.cpp`: `goodFeaturesToTrack` +
    `calcOpticalFlowPyrLK` + RANSAC `estimateAffinePartial2D` ile
    kare-kare roll + öteleme ölçümü.
  - `translation_trajectory_smoother.hpp/.cpp`: kümülatif yörünge
    düşük-geçirgen filtrelemesiyle öteleme titremesi bastırma.
  - `ruzgar_stabilizasyon_node.cpp`: üçünü birleştiren, IMU + kamera
    subscribe eden, stabilize kare + jitter metrikleri yayınlayan node.
- **Python paketi:** `gecikme_metrikleri_py` → `stabilizasyon_metrikleri_py`,
  `latency_logger.py` → `stabilization_logger.py` (roll/translation
  jitter metriklerini CSV'ye yazar). Gereksiz ament_lint boilerplate
  test dosyaları (`test_copyright.py` vb.) kullanıcı onayıyla kaldırıldı.
- **Gazebo rüzgar testi:** PX4'ün kendi `Tools/simulation/gz/worlds/windy.sdf`
  dosyası incelendi; `PX4_GZ_WORLD` ortam değişkeni mekanizması PX4
  dokümantasyonundan (`docs/en/sim_gazebo_gz/index.md`) doğrulandı.
  Bu projeye `worlds/ruzgar_{hafif,orta,siddetli}.sdf` (sırasıyla ~3,
  ~8.5, ~15.8 m/s) eklendi — PX4'ün `windy.sdf`'ine dayanıyor. Bu
  dosyalar **PX4-Autopilot checkout'una otomatik kopyalanmadı/sembolik
  link atılmadı** (başka bir git deposunu değiştirmek olacağından);
  README/script'te manuel kurulum adımı olarak belgelendi.
- **Doğrulama:** `colcon build --symlink-install` hatasız tamamlandı
  (derleme uyarısı/hatası yok); `ruzgar_stabilizasyon_node`
  `--ros-args --params-file config/params.yaml` ile çalıştırılıp
  parametreleri yükleyip beklemeye geçtiği, SIGINT ile düzgün kapandığı
  doğrulandı.
- Henüz yapılmadı:
  - `ros_gz_bridge` ile Gazebo kamera/IMU → ROS2 köprüsü (gerçek SITL
    uçuş testi için şart).
  - `ruzgar_*.sdf` dünyalarının PX4'e sembolik link ile eklenmesi
    (kullanıcı onayı gerektirir, bkz. README).
  - IMU-kamera eksen hizalama varsayımının donanımda doğrulanması.
  - Birim testleri (gtest).
  - **2. aşama (ayrı görev):** kamera/iletim gecikmesi telafisi.

## 2026-10-05 — Bağımsız test/demo eklendi, gerçek bir işaret hatası bulunup düzeltildi

Kullanıcı "ortamı görüp deneyebileceğim, gözlemleme yapabileyim" dedi;
`ros_gz_bridge` henüz kurulmadığı için tam PX4 SITL testi mümkün değildi.
Bunun yerine, gerçek stabilizasyon sınıflarını (ROS2 bağımsız, sadece
OpenCV+Eigen) sentetik rüzgar sallanması üzerinde çalıştıran bir demo
eklendi:

- `ros2_ws/src/ruzgar_stabilizasyon/demo/stabilizasyon_demo.cpp`: dokulu
  sahte bir sahne üretir, bilinen gerçek roll/translation sinyaliyle
  "sallanmış" kareler render eder, eşlik eden sentetik gyro verisi üretir,
  gerçek `RollRateFusionFilter` + `FrameMotionEstimator` +
  `TranslationTrajectorySmoother` sınıflarını çalıştırır, sonucu
  yan-yana video + CSV metrik olarak kaydeder.
- `scripts/run_demo.sh hafif|orta|siddetli`: derleyip demoyu çalıştırır,
  çıkışı mp4'e dönüştürür (`demo_output/karsilastirma.mp4`,
  `metrikler.csv`).
- CMakeLists.txt'e `stabilizasyon_demo` executable'ı eklendi (sadece
  `ruzgar_stabilizasyon_core` + OpenCV'ye bağımlı, rclcpp gerektirmez).

**Önemli bulgu:** İlk çalıştırmada stabilizasyon hemen hemen işe
yaramıyordu (roll jitter iyileşmesi sadece %11.6). CSV'yi inceleyip
`fused_roll_deg`'in `true_roll_deg`'den tamamen bağımsızlaştığını
(hatta ters yöne gittiğini) görünce kök nedeni araştırdım: Python'da
`cv2.estimateAffinePartial2D` ve `cv2.getRotationMatrix2D`'nin açı işareti
kurallarını izole testlerle karşılaştırdım — ikisi TERS yönlü çalışıyor
(`getRotationMatrix2D(+A)` üretilen matriste `atan2(M10,M00)=-A` veriyor,
oysa `estimateAffinePartial2D`'nin döndürdüğü matriste `atan2(b,a)=+A`).
`FrameMotionEstimator::estimate()` bu farkı hesaba katmadan yazılmıştı —
yani görüntü tabanlı roll ölçümü, render/düzeltme adımlarıyla (ikisi de
`getRotationMatrix2D` kullanıyor) ters yönde çalışıyordu. Bu, Kalman
füzyonunun gyro ve görüntü ölçümünü ters işaretli iki sinyal olarak
birleştirmeye çalışmasına, filtrenin sapmasına (`gyro_bias_est`
gerçek değerin çok üzerine çıkmasına) yol açıyordu.

**Düzeltme:** `frame_motion_estimator.cpp`'de
`motion.roll_delta_rad = -std::atan2(b, a);` (önceden işaretsiz).
Düzeltme sonrası demo sonuçları: roll jitter iyileşmesi %11.6 → %45.1,
öteleme jitter iyileşmesi %2.8 → %20.5 (orta şiddet senaryosu). Detaylar
`docs/optimizasyon_plani.md` → "Bulunan ve düzeltilen gerçek bir hata"
bölümünde.

Bu, gerçek ROS2 node'unu (`ruzgar_stabilizasyon_node.cpp`) da etkileyen
GERÇEK bir hataydı (demo'ya özgü değil) — `colcon build`'in hatasız
geçmesi ve node'un "başladı" demesi, ALGORİTMANIN DOĞRU ÇALIŞTIĞI anlamına
gelmiyormuş; bu yüzden kullanıcının "gözlemleyeyim" talebi gerçekten
kritik bir hatayı yakaladı.

- Çıkış dosyaları doğrulandı: `demo_output/karsilastirma.mp4` (1280x480,
  30fps, h264, ~5MB), `demo_output/metrikler.csv`.
- Henüz yapılmadı:
  - Kalman/trajektori-yumuşatma parametrelerinin ince ayarı (daha yüksek
    iyileşme oranları için).
  - `ros_gz_bridge` entegrasyonu (gerçek SITL testi).

## 2026-10-05 — PX4 SITL + Gazebo canlı test: üçüncü gerçek sorun bulundu ve düzeltildi

Kullanıcı Gazebo ortamını görmek istedi; `./scripts/run_sitl_gazebo.sh` ile
PX4 SITL + Gazebo (`windy` dünyası) başlatıldı, pencere X11 EWMH ile öne
getirildi (`python-xlib`, `pip3 install --user` ile kuruldu), ekran
görüntüsüyle doğrulandı. Ardından kullanıcı QGroundControl istedi — resmi
`v5.1.5` x86_64 AppImage GitHub'dan indirilip `~/Applications/`'a kuruldu
(sisteme/sudo'ya dokunmadan), başlatıldı, PX4 SITL'e otomatik bağlandığı
doğrulandı.

**Üçüncü sorun:** Kullanıcı arm edip kalkış yaptığında rüzgarın hiç etki
etmediğini bildirdi. Kök neden bulundu ve `docs/optimizasyon_plani.md` →
"Bulunan ve düzeltilen ikinci bir gerçek sorun" bölümünde detaylandırıldı:
PX4'ün `windy.sdf` dünyası `WindEffects` sistemini yüklüyor ve rüzgar
verisi doğru ama **x500 araç modelinde `enable_wind` hiç yok**, bu yüzden
kuvvet hiçbir zaman drone'a uygulanmıyor.

**Çözüm:** `scripts/ruzgar_enjekte.py` eklendi — PX4-Autopilot'a
dokunmadan, zaten yüklü `ApplyLinkWrench` sistemine gz-transport
(`python3-gz-transport13`, `python3-gz-msgs10` paketleri zaten kuruluydu)
üzerinden doğrudan `/world/windy/wrench` topic'ine periyodik kuvvet
yayınlıyor (demo'daki aynı 1.3+3.7 Hz esinti modeli, hafif/orta/siddetli
şiddet seviyeleri).

**Uçtan uca doğrulama:** `pymavlink` (zaten kuruluydu) ile PX4 SITL'e
`udp:localhost:14550` üzerinden bağlanılıp ARM + `MAV_CMD_NAV_TAKEOFF`
(2m) komutu gönderildi, ikisi de `COMMAND_ACK result=0` (kabul edildi) ile
onaylandı. Kalkıştan sonra:
- Rüzgar enjeksiyonu YOKKEN (yerde): pozisyon `(0.016, 0.006)` civarında
  sabit kalıyordu (ölçüm gürültüsü seviyesinde).
- Rüzgar enjeksiyonu VARKEN (havada, orta şiddet, 4N): pozisyon saniyeler
  içinde `(0.43,-0.07)` → `(0.31,-0.04)` → `(0.26,0.06)` arasında belirgin
  şekilde geziniyor.
- Ekran görüntüsüyle görsel olarak da doğrulandı: QGC "Flying" durumunda,
  Gazebo görünümünde drone belirgin şekilde yatık duruyor.

Üç çalışan süreç kullanıcının ekranında açık bırakıldı: PX4 SITL + Gazebo
(windy dünyası), QGroundControl (Flying, arm'lı), `ruzgar_enjekte.py`
(orta şiddet, arka planda sürekli çalışıyor).

Henüz yapılmadı:
- `ruzgar_enjekte.py`'nin PX4/ROS2 node'una (gerçek köprü kurulunca)
  entegrasyonu — şu an bağımsız bir gözlem/test aracı.
- Gerçek `<enable_wind>` tabanlı (WindEffects) çözüm istenirse, PX4'ün
  model dosyalarının (ayrı repo) değiştirilmesi veya özel bir model
  kopyasının bu projeye eklenmesi — kullanıcı onayı gerektirir.

## 2026-10-05 — Tek komutla başlat/durdur scriptleri

Kullanıcı o ana kadar elle (ben Bash ile) tek tek çalıştırılan komutları
("çalıştırma kodlarını bir scripte yaz") bir script olarak istedi.
Eklenenler:

- `scripts/ortami_baslat.sh [siddet] [world]`: PX4 SITL+Gazebo
  (`run_sitl_gazebo.sh` üzerinden), QGroundControl
  (`~/Applications/QGroundControl-x86_64.AppImage`) ve
  `ruzgar_enjekte.py`'yi tek komutla başlatır. Her bileşen **idempotent**
  — `pgrep` deseniyle zaten çalışıp çalışmadığını kontrol eder (PID
  dosyasına değil, gerçek sürece bakar, çünkü bu oturumda bazı süreçler
  script olmadan elle başlatılmıştı); zaten çalışıyorsa ikinci bir
  kopya başlatmaz. Loglar `logs/`, PID'ler `.run/` altına yazılır
  (ikisi de `.gitignore`'a eklendi).
- `scripts/ortami_durdur.sh`: başlatılan tüm süreçleri PID dosyası +
  `pkill` deseniyle durdurur.
- **Doğrulama:** `./scripts/ortami_baslat.sh orta windy` çalıştırıldı;
  üç bileşenin de (PX4/Gazebo PID 26727, QGC PID 27487, ruzgar_enjekte
  PID 28957) zaten çalıştığı doğru tespit edildi, YENİ bir kopya
  başlatılmadı (çalışan süreç listesi öncesi/sonrası aynı kaldı).
  `ortami_durdur.sh` kullanıcının açık oturumunu bozmamak için bilerek
  gerçekten çalıştırılmadı (sadece `bash -n` ile sözdizimi kontrolü
  yapıldı).

## 2026-10-05 — "gazebo niye çalışmadı": `ortami_baslat.sh`'ta gerçek bir hata bulundu ve düzeltildi

Kullanıcı `ortami_baslat.sh`'ı kendisi çalıştırdığında Gazebo açılmadı.
`logs/px4_sitl_gazebo.log` incelendi:

```
INFO  [px4] PX4 server already running for instance 0
FAILED: ... ninja: build stopped: subcommand failed.
```

**Kök neden:** En baştan beri (ilk oturumdan) çalışan `px4` süreci bir
noktada Gazebo'nun kendisi (muhtemelen pencere kapatılınca ya da başka bir
nedenle) çökmüş/kapanmışken **yetim olarak çalışmaya devam etmiş** ve
"instance 0" kilidini tutmuştu. `ortami_baslat.sh`'ın eski hali sadece
`gz sim` sürecinin varlığına bakıyordu, px4'ün yetim kalmış olabileceğini
hesaba katmıyordu — bu yüzden yeni bir `make px4_sitl` denemesi anında
"already running" hatasıyla başarısız oldu ve script bunu **fark etmeden**
"Baslatildi" diyip geçti (hata log'a yazıldı ama ekrana/kullanıcıya
yansıtılmadı).

**Düzeltme (`scripts/ortami_baslat.sh`):**
1. PX4 SITL başlatmadan önce, Gazebo olmadan çalışan yetim bir `px4`
   süreci var mı kontrol edilir (`pgrep -f "px4_sitl_default/bin/px4"`);
   varsa önce `pkill` ile temizlenir.
2. Başlatma sonrası artık **sessizce "başladı" demiyor** — Gazebo'nun
   gerçekten açılıp açılmadığı 30 saniye boyunca `pgrep` ile aktif olarak
   kontrol edilir; açılmazsa HATA mesajı ve log'un son satırları ekrana
   basılır.
3. Bu sırada ayrı bir hata da bulundu: ilk yazdığım temizlik deseni
   yanlıştı (`bin/px4_sitl_default/bin/px4` — oysa gerçek yol
   `.../build/px4_sitl_default/bin/px4`), bu yüzden temizlik hiç
   tetiklenmiyordu. `px4_sitl_default/bin/px4` olarak düzeltildi
   (`ortami_durdur.sh`'taki aynı hatalı desen de düzeltildi).

**Doğrulama:** Gerçek hata senaryosu bilerek iki kez yeniden
üretildi (Gazebo öldürülüp px4 yetim bırakıldı):
- Düzeltme ÖNCESİ (yanlış desenle): script yine "Baslatildi" dedi ama
  Gazebo gerçekten açılmadı (HATA mesajı bu kez en azından doğru
  yakalandı, ama temizlik devreye girmedi).
- Düzeltme SONRASI: "Yetim kalmis eski bir PX4 sureci bulundu
  (Gazebo'suz) - temizleniyor..." mesajı basıldı, temizlik yapıldı,
  Gazebo ~4 saniyede başarıyla açıldı ("Gazebo acildi (PID ...)").
- Ayrıca normal (temiz) durumda da test edildi: her şey zaten
  çalışıyorken script hiçbir şeyi yeniden başlatmadı (idempotentlik
  korunuyor).

## 2026-10-06 — Kameralı drone + türbülans test ortamı

- **Topic adları:** `params.yaml` içindeki `/camera/image_raw` ve `/imu`
  doğru kaldı (değişmedi). Yeni `config/gz_bridge.yaml` Gazebo topic'lerini
  bu adlara köprüler (+ `/camera/camera_info`, `/clock`). Sadece yorumlar
  güncellendi.
- **Dünya:** `worlds/turbulans_test.sdf` (ruzgar_orta.sdf tabanlı). Kameranın
  önünde 72 renkli kutu/direk ve dama zemin var (optical flow için özellik).
- **Drone:** `gz_x500_mono_cam` (1280x960, 30 Hz kamera; IMU 250 Hz).
- **Başlatma yöntemi:** `scripts/test_ortami.sh` Gazebo'yu proje dünyasıyla
  kendisi açar; PX4 (`bin/px4 -d`) çalışan dünyayı bulur. PX4-Autopilot'a
  sembolik link gerekmez.
- **Türbülans:** `scripts/ruzgar_enjekte.py` yeniden yazıldı. Girdi:
  low/medium/high (3/8/14 m/s) veya sayı (m/s). Eski hafif/orta/siddetli
  adları da geçerli. Model: ortalama + Gauss-Markov türbülans + ani esinti +
  tork. Varsayılan dünya/model: turbulans_test / x500_mono_cam_0.
- **Otomatik kalkış:** `scripts/kalkis.py` (pymavlink, udp 14540). QGC
  kapalıyken GCS heartbeat gönderir; yoksa PX4 "No connection to the GCS"
  ile arm etmez veya havada RTL yapar (test sırasında görüldü, düzeltildi).
- **Doğrulama (5 m irtifa, 15 s ölçüm, MAVLink ATTITUDE):**

  | Rüzgar | roll std | roll max | roll hızı std |
  |---|---|---|---|
  | 0 | 0.09° | 0.2° | 0.2°/s |
  | low | 0.12° | 0.3° | 0.5°/s |
  | medium | 0.59° | 1.6° | 2.7°/s |
  | high | 2.40° | 9.1° | 9.3°/s |
  | 20 m/s | 6.41° | 18.0° | 18.1°/s |

  Kamera topic'i Gazebo'da yayında (1280x960 RGB) doğrulandı.
- Henüz yapılmadı: `ros-jazzy-ros-gz-bridge` kurulumu (sudo gerekli);
  ROS2 tarafında köprü testi. Sallanma seviyeleri kullanıcıyla ayarlanacak,
  sonra görüntü işleme kodu yazılacak.
