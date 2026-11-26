# YAPILACAKLAR: turbulence-stabilized-capture

Bu dosya yalnızca bu projeyle ilgili işleri içerir. Genel kariyer planı
`Desktop/yapılacaklar.txt` dosyasında. Ablasyonun ayrıntılı tasarımı
`docs/ablation_plan.md` dosyasında; ilk adımların komutları onun §9
bölümünde. Ne yapıldığı ve hangi hataların çıktığı `LOG.md`'de.

Son güncelleme: 13.11.2026 (ileri bakışlı stabilizatör + sentetik ön çalışma eklendi)

---

## 1. ŞİMDİ: Ubuntu'da ablasyon araçlarını ayağa kaldır

Araçlar Windows'ta yazıldı. C++ aracı derlenmedi, betiklerin hiçbiri
SITL'de çalışmadı. Sırayla:

- [ ] **Repoyu Ubuntu'ya getir.** Değişiklikler commit'lenmedi:
      önce Windows'ta commit + push yap ya da dosyaları kopyala.
      Yeni ve değişen dosyalar:
      `config/gz_bridge_ground_truth.yaml`, `docs/ablation_plan.md`,
      `scripts/ablation/`, `ros2_ws/src/turbulence_stabilization/tools/`,
      `include/.../lookahead_stabilizer.hpp`, `src/lookahead_stabilizer.cpp`,
      `test/test_lookahead_stabilizer.cpp`, `test/test_attitude_estimator.cpp`,
      değişen `rotation_stabilizer.*`
      ve `test_rotation_stabilizer.cpp`, `CMakeLists.txt`,
      `scripts/test_env.sh`, `LOG.md`. En kolayı: `git status` ile hepsini
      gör, commit + push.
- [ ] **Derle:**
      `cd ros2_ws && colcon build --symlink-install --packages-select turbulence_stabilization`
      Hata çıkarsa çıktıyı olduğu gibi Claude'a yapıştır.
- [ ] **Python testleri:** `python3 scripts/ablation/test_eis_metrics.py`
      (11 testin hepsi geçmeli).
- [ ] **gtest:** `colcon test --packages-select turbulence_stabilization`
      ve ardından `colcon test-result --verbose`. Toplam 22 gtest geçmeli:
      `test_rotation_stabilizer` (9) + `test_lookahead_stabilizer` (5) +
      `test_attitude_estimator` (8). Lint testleri (81 hata, LOG.md) ayrı:
      karar bekliyor, gtest sonucunu onlardan ayır.
      Bunlar Windows'ta Eigen + googletest + OpenCV yerine geçen küçük bir
      başlıkla derlenip geçti; gerçek OpenCV ile ilk derleme Ubuntu'da.
- [ ] **SITL'siz deneme:** `./scripts/ablation/run_all.sh synthetic ~/ablation_syn`
      ardından aynı klasörde `replay` ve `analyze` çalıştır. Sonuçlar
      `docs/ablation_plan.md` §11'deki tabloya yakın çıkmalı (bu, Ubuntu
      derlemesinin Windows'takiyle aynı davrandığını gösterir).
- [ ] **Betiklere çalıştırma izni ver:** `chmod +x scripts/ablation/*.sh`
- [ ] **20 saniyelik deneme kaydı al.** Başka bir SITL oturumu açık
      OLMASIN, betik her şeyi kendi başlatıp kapatıyor:
      `./scripts/ablation/record_run.sh medium 1 ~/ablation --images --duration 20`
- [ ] **Deneme kaydını kontrol et:**
  - [ ] `~/ablation/wmedium_s1/csv/` altında `imu.csv`, `frames.csv`,
        `gt.csv` ve `camera.csv` var ve boş değil.
  - [ ] **Gerçek oryantasyon hızı:** `export_bag.py` çıktısında "poses
        (… Hz)" değerine bak. 100 Hz'in altındaysa UYARI verir; sentetik
        testte 31 Hz ölçütü ciddi bozuyordu. Gazebo'nun scene broadcaster'ı
        varsayılan olarak 60 Hz yayınlıyor olabilir. Öyleyse grid'den ÖNCE
        hızı artır (`<dynamic_pose_hertz>` ya da modele pose publisher
        plugin'i).
  - [ ] `gt.csv` doluysa drone'un adı doğru demektir (`x500_mono_cam_0`).
        Boşsa `export_bag.py` hata mesajında gördüğü adları listeler;
        doğru adı `--model` ile ver.
  - [ ] Gerçek oryantasyon ile IMU aynı eksen sisteminde mi? Hızlı
        kontrol: `C4c_oracle` sonucu `C4_full`'dan KÖTÜ çıkmamalı. Kötü
        çıkıyorsa eksenler ya da kamera montaj açısı yanlış.
  - [ ] Görüntülü kaydın boyutu (`du -sh`). 75 saniyelik kayıt kaç GB
        tutar, hesapla. Çok büyükse kamera çözünürlüğünü düşür ya da
        `MAX_IMAGE_BAG_MB`'yi ayarla.
- [ ] **Deneme kaydında replay + analiz:**
      `./scripts/ablation/run_all.sh replay ~/ablation`
      `./scripts/ablation/run_all.sh analyze ~/ablation`
      Ardından `~/ablation/report.md` ve grafiklere bak.
- [ ] **Görüntü gecikmesini ölç** (`arrival_delay_s`, şu an 20 ms
      varsayılıyor). Canlı node'da görüntünün stamp'i ile geliş zamanı
      arasındaki farkı ölç; farklıysa `make_configs.py`'deki varsayılanı
      değiştir.

## 2. Asıl veri toplama (deneme kaydı tamamsa)

- [ ] Deneme kaydını sil (`rm -rf ~/ablation/wmedium_s1`). 20 saniye
      kısa; asıl kayıtlar 75 saniye.
- [ ] Bütün grid'i kaydet (40 uçuş, yaklaşık 2 saat, bilgisayar prizde
      olsun): `./scripts/ablation/run_all.sh record ~/ablation`
      Yarıda kesilirse aynı komutu tekrar çalıştır; biten kayıtlar
      atlanır.
- [ ] `run_all.sh replay` ve `run_all.sh analyze` çalıştır.
- [ ] Doğrulama kontrolleri (`report.md` → "Sanity checks"):
  - [ ] 0 m/s'de ham ve stabilize sarsıntı sıfıra yakın.
  - [ ] Oracle hiçbir çalıştırmada C4'ten %5'ten fazla kötü değil.
  - [ ] **M1 ile M5 karşılaştırması (elle):** görüntülü bir kaydı
        `ros2 bag play` ile oynat, `measure_jitter.py` ile ham görüntünün
        sarsıntısını ölç. Sonuç, C0_raw'ın M1 değeriyle uyumlu olmalı.
  - [ ] **Tekrarlanabilirlik:** replay'i iki kez çalıştır; sonuçlar
        birebir aynı olmalı.
- [ ] **C1 (eski roll_fusion yöntemi):** replay aracında yok. Görüntülü
      kayıtları node `stabilization_mode:=roll_fusion` ile çalışırken
      oynat ve `measure_jitter.py` ile ölç.
- [ ] **M4 (işlem süresi):** canlı node tek başına çalışırken her rüzgâr
      seviyesinde ölç (p50 ve p95). Aynı anda birden fazla node
      çalıştırma, kare düşürüyor.

## 3. Sonuçlar gelince

- [ ] Sonuçları yorumla: hangi parça ne kadar katkı veriyor, yüksek
      rüzgârda nerede bozuluyor, oracle ile C4 arasındaki fark ne kadar
      (kestirim hatası mı, yumuşatma mı?).
- [ ] **Kod incelemesinden çıkan 6 hipotezi tek tek doğrula ya da çürüt**
      (`docs/ablation_plan.md` §10):
  - [ ] H1: orta/yüksek rüzgârda pencere çoğunlukla takip bandında
        ("in band %" sütunu yüksekse ve iyileşme düşükse doğrulanır)
  - [ ] H2: nedensel (causal) filtrenin yapısal sınırı; doğrulamak için
        ileri bakışlı (lookahead) yumuşatma kodu gerekiyor (aşağıda)
  - [ ] H3: yaw gyro bias'ı gözlenemiyor, kırpma payını yiyor
        (`R_bias*` sonuçları ve oracle farkı)
  - [ ] H4: yatay rüzgâr ivmesi roll/pitch kestirimine sızıyor
        (`C4a`, `S_tc*` sonuçları)
  - [ ] H5: kare hızına bağlı parametreler (`R_15hz` sonucu)
  - [ ] H6: rolling shutter; SITL'de test edilemez, gerçek veri gerekiyor
  - [ ] H7: IMU-kamera zaman hizası. `R_offset` grafiğinde (F3) en düşük
        sarsıntı 0 ms'de mi? Değilse kayıtlardaki zaman damgaları kaymış
        demektir; sentetik testte ±5 ms sarsıntıyı neredeyse ikiye
        katlıyordu.
- [ ] **İleri bakışlı yumuşatmayı (H2) gerçek veride değerlendir.** Kod
      hazır: `LookaheadStabilizer` + replay'de `lookahead` ve
      `lookahead_crop_aware` modları (C5, C6, `L_delay*`, `L_cadelay*`).
      Sentetik ön çalışmada hibrit mod (crop_aware'i yumuşatılmış yol
      üzerinde çalıştırmak) hiçbir rüzgârda kötüleşmedi; yüksek rüzgârda
      yalnız 67 ms gecikmeyle +12 puan getirdi. F5 grafiği "eklenen
      gecikmeye karşı sarsıntı" eğrisi: faz 2 (gecikme) ile doğrudan
      bağlantılı, tez için güçlü bir sonuç.
- [ ] **Gerçek veride de iyiyse hibriti node'a ekle.** Node'un
      `lookahead_frames` kadar görüntüyü tamponlaması gerekiyor (çıktı o
      kadar gecikir). Bu node değişikliği henüz yapılmadı; rclcpp
      Windows'ta derlenemiyor, Ubuntu'da birlikte yazılmalı.
- [ ] README'nin en üstüne sonuç tablosu ve 1-2 grafik ekle.
- [ ] `docs/optimization_plan.md` içindeki "Next steps" listesini
      güncelle (gtest artık var, "ölçülemedi" maddesi eskidi).
- [ ] Yüksek rüzgârı iyileştirmeyi dene (daha geniş kırpma payı, ileri
      bakış/lookahead). Her değişikliği AYNI ablasyonla ölç.

## 4. Repo temizliği

- [ ] `LOG.md` commit'lenmiş durumda; log dosyalarını commit'lememe
      kuralına aykırı. Repodan çıkar (`git rm --cached LOG.md` +
      `.git/info/exclude`) ya da bilerek tut; karar ver. README de
      ona link veriyor.
- [ ] `landing/weights/red_square.pt` (21 MB) git'te duruyor. Git LFS'e
      ya da bir Release'e taşı.
- [ ] README'deki "Older" bölümlerini ve eski betikleri
      (`start_env.sh`, `run_sitl_gazebo.sh`) ayıkla ya da arşivle.
- [ ] README'ye ham | stabilize karşılaştırmalı bir GIF ya da video ekle.

## 5. Sonraki aşama (5-8. hafta)

- [ ] **Rüzgâr kestirimli Kalman** (tezin özgün kısmı). Rüzgâr durum
      vektöründe olacak. Gazebo'daki bilinen rüzgârla gözlenebilirliği
      doğrula; NEES/NIS tutarlılık testi ve Q/R duyarlılığı. Sonucu
      aynı ablasyonla ölç (yeni bir konfigürasyon satırı).
- [ ] **DroneControlSuite entegrasyonu:** stabilize görüntüyü
      (ROS2 → MJPEG köprüsü) yer istasyonunun kamera görünümüne bağla.
- [ ] **2-3 dakikalık demo videosu:** ham | stabilize görüntü, ekranda
      bir sonuç sayısı. CV ve YouTube için.
- [ ] Mümkünse gerçek veriyle offline test: Teknofest drone'undan ya da
      telefondan alınmış gyro + video kaydı.

## Dikkat

- Açık bir SITL oturumu varken `record_run.sh` ya da
  `run_all.sh record` çalıştırma; ikisi de `test_env.sh --stop` ile her
  şeyi kapatıyor.
- `tools/ablation_replay.cpp` içindeki `attitude_at()`, node'dakinin
  kopyası. Birini değiştirirsen ötekini de güncelle.
- Seed rüzgârı tekrar üretiyor ama uçuşun tamamını değil (PX4'ün sensör
  gürültüsü her seferinde farklı). 10 seed birebir tekrar değil,
  istatistiksel bir örneklem.
- `--no-node`, `--landing` ile birlikte kullanılırsa iniş modülünü de
  başlatmaz.
- Sentetik testte görülen sayılar (%96 vb.) uydurmaydı. Gerçek sonuç
  için grid'in koşması gerekiyor.
- CV'de ya da videoda yalnızca ölçülmüş sayıları kullan.
