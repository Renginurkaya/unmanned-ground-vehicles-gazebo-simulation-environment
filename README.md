# ika_sim: İKA simülasyonu (Gazebo Harmonic + ROS 2 Jazzy)

Teknofest İnsansız Kara Aracı (İKA) için simülasyon paketi. Amaç: yazılım ekibi gerçek araç hazır olmadan
kodunu simülasyonda çalıştırabilsin. Simülasyon, gerçek araçla **aynı topic isimlerini ve mesaj tiplerini**
vermeyi hedefler (bkz. "Henüz doğrulanmayanlar").

> **Önemli:** Araç ölçülerinin ve sensör özelliklerinin **hepsi TAHMİNİDİR**. Gerçek değerler makine ekibinden
> gelince yalnızca `config/vehicle_params.yaml` güncellenir. Ölçüler 2026 şartnamesinin (madde 7.1) sınırları
> içinde seçilmiştir: boy 1.44 m, genişlik 0.88 m, yükseklik 0.57 m. LiDAR tarama düzlemi yerden 0.55 m'dedir,
> bundan alçak nesneler (15 cm dik engel, tümsek) `/scan` içinde görünmez.

## Çalıştırma

Gereken: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, `ros-jazzy-ros-gz`, `ros-jazzy-xacro`, `ros-jazzy-rviz2`.

```bash
cd ~/Desktop/ika_ws                      # workspace (colcon çalışma klasörü)
colcon build --symlink-install --packages-select ika_sim
source install/setup.bash
ros2 launch ika_sim sim.launch.py        # Gazebo penceresi + RViz2
```

| Launch argümanı | Varsayılan | Anlamı |
|---|---|---|
| `rviz` | `true` | `false` yazılırsa RViz2 açılmaz |
| `parkur` | `true` | `false` yazılırsa parkur yerine boş dünya + 4 m önde test bloğu açılır |
| `gz_flags` | `-r` | Gazebo bayrakları. Pencere olmadan: `gz_flags:="-s -r"` (kamera/LiDAR için `-s -r --headless-rendering`) |

### Aracı sürmek

```bash
# ileri 0.5 m/s, sola dön 0.3 rad/s:
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}, angular: {z: 0.3}}"
# DURDURMAK İÇİN (Ctrl+C aracı durdurmaz, son komut tutulur):
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
# Klavyeyle sürmek için. "turn:=0.1" ŞART: varsayılan dönüş (1.0) çok sert, araç 3 m'lik yolda 4 sn içinde
# bariyere sürtüp takılıyor. Tuşlar: i düz ileri, u ileri-sol, o ileri-sağ, k dur, , geri, q/z hızı artır/azalt.
# Araç komutu tutar: u'ya bir kez basınca durmadan dönmeye devam eder; i ile düzelt. j / l araçta işe yaramaz
# (Ackermann araç yerinde dönemez). Komutlar, terminal penceresi seçiliyken tuşa basınca gider.
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p turn:=0.1
```

Aynı bilgisayarda birden fazla simülasyon çalıştırılacaksa `GZ_PARTITION` ve `ROS_DOMAIN_ID` farklı verilmeli;
aksi halde süreçler birbirini görür ve çakışır.

## ROS arayüzü

Hız sütunu simülasyonda ölçülen gerçek yayın hızıdır.

| Topic | Mesaj tipi | Yön | Çerçeve (`frame_id`) | Hız | Not |
|---|---|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | ROS → sim | – | – | `linear.x` ileri hız (m/s), `angular.z` dönüş hızı (rad/s). Ackermann: araç yerinde dönemez. |
| `/odom` | `nav_msgs/msg/Odometry` | sim → ROS | `odom` → `base_link` | – | Tekerlek dönüşünden hesaplanan **tahmin**, gerçek konum değil |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | sim → ROS | bkz. aşağıdaki ağaç | – | |
| `/clock` | `rosgraph_msgs/msg/Clock` | sim → ROS | – | – | Düğümler `use_sim_time:=true` ile bunu kullanır |
| `/joint_states` | `sensor_msgs/msg/JointState` | sim → ROS | – | ~1000 Hz | Tekerlek ve direksiyon eklemleri |
| `/robot_description` | `std_msgs/msg/String` | sim → ROS | – | – | URDF (aracın tanımı) |
| `/imu/data` | `sensor_msgs/msg/Imu` | sim → ROS | `imu_link` | 100 Hz | Gürültüsüz |
| `/gps/fix` | `sensor_msgs/msg/NavSatFix` | sim → ROS | `gps_link` | 10 Hz | Dünya başlangıcı `worlds/ika_world.sdf` içinde |
| `/scan` | `sensor_msgs/msg/LaserScan` | sim → ROS | `lidar_link` | 10 Hz | 2D, 360 ışın, 0.15–12 m |
| `/camera/front/image_raw` | `sensor_msgs/msg/Image` | sim → ROS | `camera_front_link` | 30 Hz | **Ön (sürüş) kamera**, 640x480, `rgb8`, görüş açısı 60° |
| `/camera/rear/image_raw` | `sensor_msgs/msg/Image` | sim → ROS | `camera_rear_link` | 15 Hz | **Arka (geri sürüş) kamera**, 640x480, `rgb8`, geriye bakar |
| `/camera/aim/image_raw` | `sensor_msgs/msg/Image` | sim → ROS | `camera_aim_link` | 15 Hz | **Nişan kamerası**, 1280x720, `rgb8`, görüş açısı 20°, şimdilik sabit (taret yok) |
| `/camera/<front\|rear\|aim>/camera_info` | `sensor_msgs/msg/CameraInfo` | sim → ROS | yukarıdakiyle aynı | 30/15/15 Hz | Lens bilgisi (odak uzaklığı vb.) |
| `/parkur/kayar_engel/komut` | `std_msgs/msg/Float64` | ROS → sim | – | 50 Hz | **Yalnız simülasyonda** (parkur açıkken). Kayar engelin hedef konumu; takım kodu bunu KULLANMAMALI, engeli LiDAR/kamera ile bulmalı |

Topic eşleştirmeleri `config/ros_gz_bridge.yaml` dosyasındadır. Gerçek aracın topic adları farklıysa
`ros_topic_name` satırları değiştirilir, başka bir yere dokunmak gerekmez.

### TF ağacı (ölçüldü)

```
odom ── base_link ─┬─ front_left_steering_link ── front_left_wheel
                   ├─ front_right_steering_link ─ front_right_wheel
                   ├─ rear_left_wheel
                   ├─ rear_right_wheel
                   ├─ chassis_link
                   ├─ imu_link
                   ├─ gps_link
                   ├─ lidar_link
                   ├─ camera_front_link
                   ├─ camera_rear_link
                   └─ camera_aim_link
```

`base_link` = iki dingilin ortası, tekerlek merkezi yüksekliğinde. Eksenler: x ileri, y sol, z yukarı.

## Dosyalar

| Yol | İçerik |
|---|---|
| `launch/sim.launch.py` | Her şeyi başlatır: Gazebo, araç, köprü, RViz2 |
| `config/vehicle_params.yaml` | **Araç ölçüleri ve sensör ayarları** (tek doğruluk kaynağı) |
| `urdf/ika.urdf.xacro` | Araç modeli; ölçüleri yaml'dan okur |
| `config/ros_gz_bridge.yaml` | Gazebo ↔ ROS topic köprüsü |
| `config/ika.rviz` | RViz2 yapılandırması |
| `config/parkour_params.yaml` | **Parkur ölçüleri** (yol genişliği, düzlük boyu, viraj yarıçapı, bariyer). Şartname / TAHMİNİ ayrımı dosyada yazılı |
| `scripts/parkour_generator.py` | Parkur ölçülerinden bariyerleri, engelleri, eğimleri, tabelaları ve hedefi üretir; `sim.launch.py` her açılışta çalıştırır |
| `scripts/yuzey_araclari.py` | Rampa, blok, tümsek ve yan eğim için 3B yüzey (OBJ) üreten yardımcı modül |
| `scripts/kayar_engel.py` | Kayar engeli 20 cm/s ile gidip getiren ROS düğümü |
| `scripts/gorsel_uret.py` | Aşama tabelası ve atış hedefi görsellerini üretir (yalnız görseli değiştirmek istenirse çalıştırılır) |
| `media/` | Tabela (1–11) ve hedef görselleri ile yüzey dosyaları; görüntü işleme eğitimi için de kullanılabilir |
| `worlds/ika_world.sdf` | Temel dünya: zemin, güneş, fizik, sensör eklentileri, test bloğu (parkur bunun üstüne eklenir) |

## Henüz doğrulanmayanlar / eksikler

- **Tüm ölçüler tahmini.** Süspansiyon (bağımsız, gerçek araçta var) modellenmedi, yay/sönümleme verisi gerekli.
- **Komut arayüzü Twist.** Gerçek aracın `ackermann_msgs` veya başka bir mesaj kullanıp kullanmadığı takımla netleşmedi.
- **Topic adları** (`/imu/data`, `/gps/fix`, `/scan`...) ROS'ta yaygın adlardır, gerçek araç sürücüleriyle karşılaştırılmadı.
- **Komut zaman aşımı yok:** komut kesilince araç son hızda gider. Gerçek araçta güvenlik zaman aşımı olup olmadığı sorulmalı.
- Sensörler gürültüsüz. Kamera çerçeveleri `camera_*_link` (x ileri); görüntü işleme için "optik çerçeve" (z ileri) gerekebilir.
- **Kamera topic adı değişti:** eski `/camera/image_raw` yok, yerine `/camera/front/image_raw` (ve arka/nişan) var.
  Üç kameranın konumu, çözünürlüğü ve görüş açısı TAHMİNİ (`config/vehicle_params.yaml`, `sensors.cameras`).
  Nişan kamerası sabit; pan/tilt taret ve lazer işaretleyici henüz modellenmedi.
- `/joint_states` ~1000 Hz yayınlanıyor, hafif bir bilgisayarda yük oluşturabilir.
- Parkurda olanlar: yol ve bariyerler (3 düzlük, 2 U dönüşü), 2. düzlükte **8 koni** ve **kayar engel**,
  **1–10 numaralı aşama tabelaları** (60 cm, yolun sağında) ve bitişin ötesinde **atış hedefi** (A3).
  **6.4:** 1. düzlükte %20 yan eğim, 2. düzlükte 15 cm dik blok, 3. düzlükte 8 şaşırtmalı tümsek (5 cm), %45 rampa çıkışı,
  1.0 m yüksek atış platformu, %45 rampa inişi ve rampalarda sarı "STOP" şeritleri. Yükseltilmiş bölgelerde bariyer zeminin
  eğimini kesintisiz izler (basamak yok): her kırmızı/beyaz parça, alt ve üst kenarı eğimli bir paralelkenar prizmadır (OBJ).
  Şartname yan eğim için yalnız "%20" der (6.5); yan eğimin boyu ve giriş/çıkış geçişi şartnamede yok, TAHMİNİ.
  Yan eğimde yüksek kenar gidiş yönünün SAĞI (yüzey sola alçalır); `parkour_params.yaml` içinde `side_slope.high_side` ile değişir.
  Henüz yok: su ve çakıl (6.5), hızlanma pisti ve bitiş çizgisi (6.6; 11 numaralı tabela onunla gelecek).
- Yükseklik/uzunluklar şartnamede yok, TAHMİNİ: platform 1.0 m (kullanıcı seçti) ve 3 m uzunlukta, yan eğimin giriş/çıkış uzunluğu 1.5 m,
  blok 1.5 m uzunlukta, tümsek dizilimi, "STOP" şeridinin rengi ve yeri. Hepsi `config/parkour_params.yaml` içinde.
- 2D LiDAR 15 cm bloğu ve 5 cm tümsekleri görmez; rampaları ve yükselen bariyeri görür. Rampada araç 24° yukarı baktığı için ön kamera
  yalnız gökyüzünü görür; "STOP" işareti rampaya girmeden önce görülmelidir.
- Nişan kamerası artık düz bakar (platformdan atış için); yerden bakınca hedef kadraj dışında kalır.
- Tabela yazı tipi şartnamede Arial Black; kurulu olmadığı için benzeri (DejaVu Sans Bold, kalınlaştırılmış) kullanıldı.
  Tabela ve hedefin yeri/yüksekliği TAHMİNİ (`config/parkour_params.yaml`).
- Ön kamera (640x480, 60°) hedefi atış bölgesinden yalnız ≈8 piksel genişlikte görür: nişan için ayrı, dar açılı kamera gerekir.
- Koni dizilimi yarış günü hakemlerce belirlenir; buradaki, parkur çiziminden TAHMİNİ (`config/parkour_params.yaml` listesi).
  Viraj yarıçapı (5 m), kayar engelin yeri/yüksekliği ve bariyerdeki geçiş aralığı da TAHMİNİ.
- Kayar engelin alt kenarı 0.1 m kabul edildi; gerçekte 0.55 m'den yukarıdaysa 2D LiDAR onu göremez.
- Şartname en az 3 kamera (ön, arka, nişan) ister; simülasyonda şu an yalnız ön kamera var.
- Tekerleklere tork sınırı tanımlı değil: motorların %45 rampayı çıkıp çıkamayacağı bu simülasyonla ölçülemez.
