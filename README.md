# MediNav: ROS Tabanlı Otonom Hasta Taşıma Sistemi

> **ROS Noetic · Gazebo 11 · TurtleBot3 Waffle · Ubuntu 20.04**

MediNav, hastane içinde hastaları birimler arasında (hasta odası → radyoloji, acil triyaj → hasta odası vb.)
**otonom ve konforlu** biçimde taşıyan **iki robotlu bir filonun** simülasyon ortamıdır. Proje; gerçekçi bir
hastane katı, hasta taşıma platformu monte edilmiş iki TurtleBot3 Waffle, ortak harita üzerinde robot başına
otonom navigasyon ve robotların birbiriyle haberleşip çarpışma/kilitlenme önlediği bir filo koordinatöründen oluşur.

**Final raporu:** [`docs/rapor/MediNav_Final_Raporu.pdf`](docs/rapor/MediNav_Final_Raporu.pdf)
(LaTeX kaynağı: [`docs/rapor/latex/`](docs/rapor/latex/), IEEE konferans şablonu; Overleaf'te derlenebilir)

---

## İçindekiler
1. [Proje Hakkında](#1-proje-hakkında)
2. [Ekip Üyeleri ve İş Bölümü](#2-ekip-üyeleri-ve-iş-bölümü)
3. [Gereksinimler ve Bağımlılık Kurulumu](#3-gereksinimler-ve-bağımlılık-kurulumu)
4. [Kurulum ve Derleme](#4-kurulum-ve-derleme)
5. [Çalıştırma Senaryoları](#5-çalıştırma-senaryoları)
6. [Depo Yapısı](#6-depo-yapısı)
7. [Katkı ve Geliştirme Akışı (Git Workflow)](#7-katkı-ve-geliştirme-akışı-git-workflow)
8. [Kaynakça ve Teşekkür](#8-kaynakça-ve-teşekkür)

---

## 1. Proje Hakkında

### 1.1 Amaç
Hastanelerde hasta transferi; personel zamanı, iş gücü ve enfeksiyon riski açısından maliyetli bir süreçtir.
MediNav'ın amacı, hasta taşıma görevini **önceden tanımlı hastane birimleri arasında** güvenli, öngörülebilir
ve hasta konforunu gözeten bir otonom robota devretmenin simülasyon ortamında tasarlanması ve doğrulanmasıdır.

### 1.2 Sistem Mimarisi

```
┌──────────────────────────────────────────────────────────────────────┐
│  Görev Katmanı: hastane_gorev.py (robot seçerek) · /fleet/task_request│
│   hedef seçimi: config/hospital_locations.yaml  (18 adlandırılmış    │
│   poz: hasta odaları, hemşire istasyonu, radyoloji, acil, eczane…)  │
└──────────────────────────────┬───────────────────────────────────────┘
                               │ görev (sıralı hedefler)
┌──────────────────────────────▼───────────────────────────────────────┐
│  Filo Katmanı: fleet_coordinator.py                                  │
│  /fleet/status · yavaşla / bekle (WAITING) · kilitlenmede yol açma   │
│  görev dağıtıcı · diğer robotun ayak izini costmap'e işleme          │
└───────────────┬──────────────────────────────────────┬───────────────┘
                │ /robot1/move_base                    │ /robot2/move_base
┌───────────────▼──────────────────┐  ┌────────────────▼───────────────┐
│ robot1: AMCL + move_base         │  │ robot2: AMCL + move_base       │
│ NavFn · DWA · costmap            │  │ NavFn · DWA · costmap          │
└───────────────┬──────────────────┘  └────────────────┬───────────────┘
                └──────── ortak harita: /map ──────────┘
                               │ /cmd_vel           ▲ /scan, /odom, /tf
┌──────────────────────────────▼────────────────────┴──────────────────┐
│  Robot: medinav_description                                          │
│  TurtleBot3 Waffle (diff-drive, 360° LDS LiDAR, IMU, kamera)          │
│  + hasta taşıma platformu (plaka, oturak, sırtlık, kolçaklar, kol)   │
└──────────────────────────────┬───────────────────────────────────────┘
                               │ spawn_model
┌──────────────────────────────▼───────────────────────────────────────┐
│  Ortam: medinav_gazebo                                               │
│  H tipi 35 m × 25 m hastane katı (Gazebo 11)                          │
│  3.2 m ana arter + 2 kanat koridoru, 4 hasta odası, hemşire          │
│  istasyonu, bekleme salonu, radyoloji, acil triyaj, eczane, FTR       │
└──────────────────────────────────────────────────────────────────────┘
```

| Paket | Görev |
|---|---|
| `medinav_gazebo` | Hastane dünyası (`worlds/`), birim/hedef konumları (`config/hospital_locations.yaml`), dünya üreteci (`scripts/build_hospital_world.py`), ana başlatma dosyası (`launch/hospital_world.launch`), namespace'li robot doğurma (`launch/spawn_robot.launch`) |
| `medinav_description` | Waffle + taşıma platformu URDF/Xacro modeli (`urdf/medinav_carrier.urdf.xacro`), RViz'de model inceleme |
| `medinav_navigation` | Ortak hastane haritası (`maps/`), robot başına AMCL + move_base (`launch/robot_navigation.launch`, `config/`), `navigation.launch`, tek komutla tüm sistem `medinav.launch`, filo koordinatörü `fleet_coordinator.py`, kontrol paneli `kontrol_paneli.py`, görev betiği `hastane_gorev.py`, deney betiği `benchmark.py`, ortak modül `src/medinav_navigation/fleet.py`, harita üreteci `build_map.py` |
| `turtlebot3_*` | TurtleBot3 açıklama, mesaj, bringup ve klavye teleop paketleri (depo içinde, ek kurulum gerektirmez) |
| `models/` | Hastane ve insan modelleri: `Nurse`, `FemaleVisitorSit`, `MalePatientBed`, `BPCart`, `BedsideTable`, `Chair`, yürüyen siviller `Civilian_1` / `Civilian_2`, şarj istasyonu `ChargingStation` |

### 1.3 Hasta Konforu Yaklaşımı
Taşıma görevinde "hedefe en kısa sürede varmak" tek ölçüt değildir; tasarım şu ilkelere dayanır:

- **Fiziksel güvenlik:** Platformda yanlara kaymayı önleyen kolçaklar ve sırtlık bulunur. Yüklü robotun
  Gazebo'da kaymaması için sürtünme parametreleri ayarlanmıştır.
- **Ölçülebilir konfor:** Oturak merkezine `patient_seat_frame` referans çerçevesi yerleştirilmiştir. Bu çerçeve
  üzerinden hastanın maruz kaldığı **ivme ve sarsıntı (jerk)** değerleri ölçülerek hız/ivme limitleri belirlenecektir.
- **Yumuşak hareket:** Yerel planlayıcı (DWA), TurtleBot3 varsayılanlarından çok daha düşük ivme limitleriyle
  çalışır: 0.4 m/s² doğrusal ve 1.0 rad/s² açısal ivme. Hız simülasyonda koridorda 0.40 m/s, odada 0.20 m/s,
  dönüşte 1.2 rad/s ile sınırlıdır (bkz. 1.5, oda / koridor mantığı). Geri vites yalnızca
  dar yerlerde hizalanmak için ve en fazla 0.05 m/s ile kullanılır.
  Duvar ve mobilyalara 0.6 m'lik şişirme (inflation) bölgesiyle mesafe korunur.
- **Algılama sürekliliği:** Platform dikmelerinin çarpışma (collision) modeli yoktur, böylece LiDAR görüşü kapanmaz.
- **Geniş koridorlar:** Kat planındaki 3.2 m koridorlar ve 2.0 m kapılar, taşıma platformlu robotun güvenli
  manevra yapabileceği şekilde seçilmiştir.

### 1.4 Proje Durumu

| Faz | İçerik | Durum |
|---|---|---|
| 1 | Hastane ortamı (Gazebo dünyası + hedef konumları) | ✅ Tamamlandı |
| 2 | Hasta taşıma platformlu robot modeli (URDF/Xacro) | ✅ Tamamlandı |
| 3 | Teleop ile manuel sürüş | ✅ Tamamlandı |
| 4 | Hastane haritası (dünya geometrisinden birebir üretilir; SLAM isteğe bağlı) | ✅ Tamamlandı |
| 5 | AMCL + move_base ile otonom navigasyon | ✅ Tamamlandı |
| 6 | Görev yöneticisi (sıralı görev, yeniden deneme, görev dağıtıcı) | ✅ Tamamlandı |
| 7 | İki robotlu filo: namespace izolasyonu, robotlar arası iletişim, çarpışma/kilitlenme önleme | ✅ Tamamlandı |
| 8 | Konfor metrikleri (ivme/sarsıntı ölçümü) | ✅ Tamamlandı |
| 9 | Kontrol paneli, zemindeki oda isimleri, kapı ortalama (oda/koridor mantığı), koridorda tahminli kaçış | 🧪 Simülasyonda test ediliyor |

### 1.5 Çoklu Robot Mimarisi

**Namespace ve TF izolasyonu.** Her robot kendi namespace'inde doğar (`spawn_robot.launch`); tek ortak frame `map`'tir.

```
map ─┬─ robot1/odom ── robot1/base_footprint ── robot1/base_link ── robot1/base_scan, ...
     └─ robot2/odom ── robot2/base_footprint ── robot2/base_link ── robot2/base_scan, ...
```

- **Gazebo eklentileri** (diff_drive, lidar), `spawn_model -robot_namespace` ile topic ve frame adlarına
  önek ekler: `/robot1/scan`, `/robot1/cmd_vel`, `robot1/odom`.
- **robot_state_publisher**, `tf_prefix` parametresiyle URDF frame'lerine önek ekler.
- **AMCL ve move_base**, robot başına `robot_navigation.launch` ile açılır. YAML dosyalarındaki `$(arg robot)`
  ifadeleri robot adıyla doldurulur.
- **Harita:** Tek bir `map_server`, `/map` topic'ini yayınlar ve iki robot da aynı haritayı kullanır.

**Robotlar arası iletişim** (`fleet_coordinator.py`; mesajlar `std_msgs/String` içinde JSON):

| Topic | Yön | İçerik |
|---|---|---|
| `/fleet/status` | koordinatör → | İki robotun konumu, durumu (`IDLE`/`MOVING`/`WAITING`/`ARRIVED`/`FAILED`), aktif hedefi (2 Hz) |
| `/<robot>/fleet/status` | koordinatör → | Aynı bilgi, robot bazında |
| `/<robot>/fleet/task` | görev yürütücü → | Görev durumu ve aktif hedef |
| `/<robot>/fleet/hold` | → robot | `true`: dur ve bekle, `false`: devam et |
| `/<robot>/fleet/yield` | → robot | Kilitlenmede çekilme noktası |
| `/fleet/task_request` | kullanıcı → | Yeni görev: `"hasta_odasi_3 radyoloji"` |
| `/fleet/task_events` | koordinatör → | Görev sıraya alındı / atandı / tamamlandı / başarısız / iptal |
| `/fleet/cancel` | kullanıcı → | `"robot1"`, `"robot2"` veya `"all"`: aktif görevi ve sıradaki görevlerini iptal et |
| `/<robot>/fleet/cancel` | koordinatör → robot | Başka süreçte (`hastane_gorev.py`) çalışan görevi iptal et |
| `/fleet/speed_limits` | kullanıcı → | `{"koridor": 0.40, "oda": 0.20}`: hız sınırları (m/s), anında uygulanır |

**Oda / koridor mantığı** (`fleet.py`, `Hospital.route`): Odalar ve kapıları `hospital_locations.yaml` içindeki
`rooms` bölümündedir (dünya üreteci yazar). Robot ile hedef farklı bölgelerdeyse görev ara noktalara bölünür:
- **Odadan çıkış:** Robot önce kapının 1 m içinde durur ve yüzünü kapıya döner (ortalanma). Sonra kapıdan düz geçip
  koridorun orta eksenine çıkar.
- **Odaya giriş:** Robot kapının önünde, koridor ekseninde durup kapıya döner. Sonra içeri girip hedefe gider.
- **Hız:** Koridorda 0.40 m/s, oda ve kapı bölgesinde (kapıya 1.3 m) 0.20 m/s. `navigation.launch` argümanlarıyla
  değiştirilebilir: `koridor_hizi:=0.26 oda_hizi:=0.15` (gerçek TurtleBot3 Waffle en fazla 0.26 m/s gider).
- Hemşire istasyonu (4 m) ve bekleme salonu (5 m) geniş ağızlı olduğu için ortalanma yapılmaz, yalnızca oda hızı uygulanır.

**Koridorda tahminli kaçış:** İki robot da görevdeyken koordinatör, ikisinin global yolunu (navfn) aynı hızla
(0.35 m/s) gidiyormuş gibi 15 s ileriye simüle eder. Robotlar 0.9 m'den fazla yaklaşacaksa ve karşı karşıya
geliyorlarsa karşılaşma erkenden başlar:
- **Hedefine (kalan yol) daha uzak olan robot** koridordaysa kenara çekilir. Kaçış noktası, öncelikli robotun
  sonraki 10 m'lik yolundan en az 0.9 m uzakta, duvara 0.45 m pay bırakan ve düz gidilebilen en yakın noktadır.
  Eşit durumda robotun sağ tarafı tercih edilir.
- Öncelikli robot yanından geçince kaçan robot yoluna devam eder (en fazla 60 s bekler).
- Kaçış noktası bulunamazsa veya robot oda/kapı bölgesindeyse aşağıdaki bekleme kuralları geçerlidir.
  Aynı yönde giden veya dik kesişen robotlar için de bu kurallar kullanılır.

**Çarpışma ve kilitlenme önleme kuralları:**
- **Öncelik:** İki robot görevdeyken aralarındaki mesafe 2.5 m'nin altına düşerse karşılaşma başlar. Öncelik o
  anda hedefine (kalan yol) daha yakın olan robota verilir (eşitlikte robot1) ve karşılaşma bitene kadar değişmez.
- **Yavaşlama:** Düşük öncelikli robot 2.5 m içinde yavaşlar (0.10 m/s).
- **Bekleme:** Düşük öncelikli robot 1.5 m içinde durur (`WAITING`). Mesafe 2.0 m'yi aşınca yoluna devam eder.
- **Kilitlenme:** Düşük öncelikli robot beklerken öncelikli robot 15 s boyunca ilerleyemezse, düşük öncelikli robot
  öncelikli robotun yolundan uzak bir noktaya çekilir. Bu da işe yaramazsa roller değişir.
- **Aynı hedef:** Hedefe daha yakın olan robot önce girer, diğeri hedefe 3 m kala bekler.
- **Birbirini görme:** Lidar 13 cm yükseklikte tarar ve diğer robottan yalnızca ~11 cm'lik lidar başlığını görür;
  gövde bu düzlemin altında, taşıma plakası üstünde kalır. Bu yüzden koordinatör, diğer robotun gerçek
  0.50 × 0.42 m ayak izini her robotun costmap'indeki ayrı bir katmana (`fleet_layer`) 10 Hz'te işler.

---

## 2. Ekip Üyeleri ve İş Bölümü

| Ad Soyad | Öğrenci No | GitHub |
|---|---|---|
| Keziban Gül Karabaş | 232201028 | `@ggulll` |
| Zeynep Eylül Eroğlu | 232201032 | `@eylleroglu` |
| Muhammed Yıldız | 232201042 | `@Muhammed122134` |
| Yağmur Çekinmez | 232201056 | `@Yagmurcknmz` |
| Kadir Can Yılmaz | 232201049 | `@zKadir12` |

Projenin tüm aşamaları (hastane ortamı, robot modeli, haritalama, navigasyon, filo koordinatörü,
deneyler ve raporlama) ekip olarak birlikte çalışılarak gerçekleştirilmiştir.

**Danışman:** Dr. Huzeyfe Muhammed KOCABAŞ

---

## 3. Gereksinimler ve Bağımlılık Kurulumu

| Bileşen | Sürüm |
|---|---|
| İşletim sistemi | Ubuntu 20.04 LTS (Focal) |
| ROS | ROS Noetic (`ros-noetic-desktop-full` önerilir) |
| Simülatör | Gazebo 11 (desktop-full ile gelir) |
| Python | 3.8 |

ROS Noetic kurulu değilse önce resmî kılavuzu izleyin: <http://wiki.ros.org/noetic/Installation/Ubuntu>

**Tek komutla tüm bağımlılıklar** (simülasyon + RViz + SLAM/navigasyon fazları):

```bash
sudo apt update && sudo apt install -y git python3-catkin-tools ros-noetic-gazebo-ros-pkgs ros-noetic-xacro ros-noetic-robot-state-publisher ros-noetic-joint-state-publisher ros-noetic-joint-state-publisher-gui ros-noetic-rviz ros-noetic-diagnostic-msgs ros-noetic-slam-gmapping ros-noetic-navigation ros-noetic-dwa-local-planner python3-pil
```

> **Not:** `rosdep install` kullanmayın. Depodaki `turtlebot3_bringup` paketi gerçek robot sürücülerini
> (`realsense_camera`, `raspicam_node` vb.) bağımlılık olarak listeler. Bu sürücüler simülasyon için gerekmez
> ve bazıları Noetic deposunda bulunmaz. Yukarıdaki `apt` komutu simülasyon için yeterlidir.

---

## 4. Kurulum ve Derleme

```bash
# 1) Çalışma alanını oluştur
mkdir -p ~/medinav_ws/src
cd ~/medinav_ws/src

# 2) Depoyu klonla
git clone https://github.com/Muhammed122134/medinav.git
# 3) Derle
cd ~/medinav_ws
source /opt/ros/noetic/setup.bash
catkin_make

# 4) Ortamı yükle (her yeni terminalde gerekir)
source ~/medinav_ws/devel/setup.bash
```

Her terminalde tekrar yazmamak için ortamı `~/.bashrc` dosyasına ekleyin:

```bash
echo "source /opt/ros/noetic/setup.bash" >> ~/.bashrc
echo "source ~/medinav_ws/devel/setup.bash" >> ~/.bashrc
echo "export TURTLEBOT3_MODEL=waffle" >> ~/.bashrc
source ~/.bashrc
```

> Gazebo modelleri (`models/`) `hospital_world.launch` içindeki `GAZEBO_MODEL_PATH` tanımıyla otomatik
> yüklenir. `~/.gazebo/models` altına **elle kopyalama yapmanıza gerek yoktur**.

---

## 5. Çalıştırma Senaryoları

### 5.0 Tek komutla tüm sistem
Simülasyon, navigasyon, filo koordinatörü, kontrol paneli ve RViz tek komutla açılır:
```bash
roslaunch medinav_navigation medinav.launch
```
| Argüman | Varsayılan | Açıklama |
|---|---|---|
| `robot2` | `true` | `false`: yalnızca robot1 |
| `humans` | `true` | Yürüyen hemşire ve ziyaretçiler |
| `gui` | `true` | Gazebo arayüzü |
| `rviz` / `panel` | `true` | RViz ve kontrol paneli |
| `coordinator` | `true` | Filo koordinatörü ve görev dağıtıcı |
| `koridor_hizi` / `oda_hizi` | `0.40` / `0.20` | Bölgeye göre en yüksek hız (m/s) |

Örnek: `roslaunch medinav_navigation medinav.launch robot2:=false humans:=false`

Aşağıdaki bölümler aynı sistemi parçalar hâlinde, ayrı terminallerde başlatmayı anlatır.

### 5.1 Hastane simülasyonunu başlatma
```bash
roslaunch medinav_gazebo hospital_world.launch
```

Kullanışlı argümanlar:

| Argüman | Varsayılan | Açıklama |
|---|---|---|
| `carrier` | `true` | `false`: taşıma platformu olmadan düz TurtleBot3 |
| `with_patient` | `true` | Platform üzerinde temsili hasta modeli |
| `model` | `waffle` | `carrier:=false` iken `burger` / `waffle` / `waffle_pi` |
| `robot2` | `true` | `false`: yalnızca robot1 |
| `robot1_x`, `robot1_y`, `robot1_yaw` | `-11.45`, `-11.4`, `1.5708` | robot1 başlangıcı (`sarj_yuvasi_1`, şarj istasyonu) |
| `robot2_x`, `robot2_y`, `robot2_yaw` | `-9.75`, `-11.4`, `1.5708` | robot2 başlangıcı (`sarj_yuvasi_2`, şarj istasyonu) |
| `humans` | `true` | 2 hemşire + 2 sivilin yürümesi (`human_walker.py`); `false`: başlangıç noktalarında dururlar |
| `gui` | `true` | Gazebo arayüzü (`false` ile daha hafif çalışır) |
| `rviz` | `false` | `true` ile RViz de açılır |

Örnekler:
```bash
roslaunch medinav_gazebo hospital_world.launch rviz:=true
roslaunch medinav_gazebo hospital_world.launch with_patient:=false gui:=false
```

### 5.2 Teleop ile sürüş (ikinci terminal)
Hangi robotun sürüleceği `ROS_NAMESPACE` ile seçilir:
```bash
export TURTLEBOT3_MODEL=waffle
ROS_NAMESPACE=robot1 roslaunch turtlebot3_teleop turtlebot3_teleop_key.launch
```
`w/x` doğrusal hızı, `a/d` açısal hızı değiştirir, `s` / boşluk tuşu durdurur.

### 5.3 Robot modelini RViz'de inceleme (Gazebo olmadan)
```bash
roslaunch medinav_description view_carrier.launch
```

### 5.4 Hastane dünyasını yeniden üretme
Kat planı ve hedef konumları tek bir kaynaktan, `scripts/build_hospital_world.py` betiğinden üretilir.
Betik `worlds/hospital_medinav.world` ve `config/hospital_locations.yaml` dosyalarını yeniden yazar:
```bash
rosrun medinav_gazebo build_hospital_world.py
```

### 5.5 Otonom navigasyon
Haritayı SLAM ile çıkarmak gerekmez. `maps/hospital.pgm`, Gazebo dünyasındaki tüm çarpışma geometrisinden
birebir üretilmiştir: duvarlar, bankolar, yataklar, sandalyeler, arabalar, oturan / duran insan modelleri ve
şarj istasyonunun arka ünitesi. Yürüyen insanlar statik olmadığı için haritada yoktur; robotlar onları LiDAR
ile görür ve costmap'te engel olarak kaçınır (bkz. 5.10).

```bash
# T1: simülasyon
roslaunch medinav_gazebo hospital_world.launch
# T2: harita + AMCL + move_base + filo koordinatörü + kontrol paneli + RViz
roslaunch medinav_navigation navigation.launch
# RViz istemiyorsanız:  roslaunch medinav_navigation navigation.launch rviz:=false
```
Robotlara görev vermenin en kolay yolu **kontrol paneli**dir (5.5.1). RViz de kullanılabilir: RViz'in üst araç çubuğunda her robot için ayrı **2D Nav Goal** ve **2D Pose Estimate** araçları vardır:
soldaki çift robot1'e, sağdaki çift robot2'ye aittir. Sol paneldeki `robot1` ve `robot2` grupları,
her robotun lidarını, yolunu ve costmap'ini ayrı renklerle gösterir.

> Simülasyonda AMCL başlangıç pozları açılışta Gazebo'daki gerçek pozdan otomatik alınır
> (`sim_initial_pose.py`). Bu sayede `navigation.launch` Gazebo kapatılmadan yeniden açılsa bile robotlar
> doğru yerde başlar. Konum yine de kayarsa RViz'deki **2D Pose Estimate** aracını kullanın.
> Tek robotla çalışmak için iki launch dosyasına da `robot2:=false` verin.

#### 5.5.1 Kontrol paneli
`navigation.launch` ile **MediNav Kontrol Paneli** penceresi de açılır (`panel:=false` ile kapatılır; elle açmak için
`rosrun medinav_navigation kontrol_paneli.py`).
- **Robot** (robot1 / robot2 / boştaki en yakın robot) ve **hedef** seçip **Gönder**'e basın. Hedefe çift tıklamak da
  gönderir. Seçilen robot görevdeyse panel sorar: mevcut görevi iptal edip hemen gitsin mi, yoksa yeni görev sıraya mı
  eklensin?
- Her robotun durumu canlı görünür: Boşta / Gidiyor / Bekliyor / Vardı, bulunduğu oda, hedefi, o anki adımı
  (ör. "Hasta Odası 1 kapısı (ortalanma)"), bekleme nedeni ve hız sınırı.
- Robot satırındaki **İptal** düğmesi o robotun görevini, **Hepsini durdur** ise tüm görevleri iptal eder.
- **Hız ayarı:** Koridor hızı ve oda / kapı hızı ayrı ayrı seçilip **Uygula**'ya basılır (0.05–0.80 m/s).
  Robotlar giderken de anında uygulanır. Açılış değerleri `koridor_hizi` ve `oda_hizi` launch argümanlarıdır.
- "Pencereyi Gazebo'nun üstünde tut" seçeneğiyle panel Gazebo penceresinin önünde kalır.

Gazebo'da her odanın zemininde ismi yazar (`models/medinav_labels`, collision'sız). Böylece panelden seçilen
hedefin yeri Gazebo'da kolayca bulunur. Mavi tabelalar gidilebilen birimler ve koridorlardır. Gri tabelalar
(Merdiven / Asansör, Personel / Teknik, WC / Teknik) girişi olmayan kapalı alanlardır; yalnızca isimdir ve
panelde hedef olarak yer almaz.

### 5.6 Görev betiği: hastane birimleri arasında taşıma
`hastane_gorev.py`, hedefleri `medinav_gazebo/config/hospital_locations.yaml` dosyasındaki 19 adlandırılmış noktadan
okur ve seçilen robotun `move_base`'ine (`/robot1/move_base` veya `/robot2/move_base`) sırayla gönderir.
Robot adı verilmezse `robot1` kullanılır.

- **Yeniden deneme:** Hedef `ABORTED` olursa costmap'ler temizlenip 2 kez daha denenir; her deneme loglanır.
- **Koordinatöre uyum:** Koordinatör robotu bekletirse görev bekler, yol açılınca kaldığı yerden devam eder.

```bash
# T3: robot1 için A -> B görevi
rosrun medinav_navigation hastane_gorev.py robot1 hasta_odasi_3 radyoloji
# T4: aynı anda robot2 için ayrı bir A -> B görevi
rosrun medinav_navigation hastane_gorev.py robot2 eczane_depo acil_triyaj
# Koordinatla: x y yaw (map çerçevesi, metre / radyan)
rosrun medinav_navigation hastane_gorev.py robot2 3.5 -2.0 1.57
# Argümansız çalıştırınca kullanım ve tüm nokta adları listelenir
rosrun medinav_navigation hastane_gorev.py
```

Tanımlı noktalar: `sarj_yuvasi_1`, `sarj_yuvasi_2`, `hasta_odasi_1`…`hasta_odasi_4`, `hemsire_istasyonu`, `bekleme_salonu`,
`radyoloji`, `acil_triyaj`, `eczane_depo`, `fizik_tedavi`, `koridor_merkez`, `kavsak_bati`, `kavsak_dogu`,
`bati_kanat_kuzey`, `bati_kanat_guney`, `dogu_kanat_kuzey`, `dogu_kanat_guney`.

### 5.7 Görev dağıtıcı: görevi boştaki en yakın robota ver
Görevi robot seçmeden gönderin. Koordinatör görevi, boşta (`IDLE`) olan ve görevin ilk noktasına en yakın
robota atar. Boşta robot yoksa görev kuyrukta bekler. Kontrol paneli de bu topic'leri kullanır.
```bash
rostopic pub -1 /fleet/task_request std_msgs/String "data: hasta_odasi_3 radyoloji"
rostopic pub -1 /fleet/task_request std_msgs/String "data: robot2 radyoloji"           # belirli robot
rostopic pub -1 /fleet/task_request std_msgs/String "data: robot2 --simdi eczane_depo" # mevcut görevi iptal et
rostopic pub -1 /fleet/cancel std_msgs/String "data: robot1"                            # iptal (all: hepsi)
rostopic echo /fleet/task_events      # hangi robota atandı, tamamlandı mı
```

### 5.8 İki robotun haberleştiğini doğrulama
```bash
rostopic echo /fleet/status                      # iki robotun konum / durum / hedefi (2 Hz)
rostopic echo /robot1/fleet/hold                 # true iken robot1 bekliyor
rostopic hz /robot1/fleet/others                 # diğer robotun ayak izi (10 Hz)
rosrun tf tf_echo map robot1/base_footprint      # robot1 konumu
rosrun tf tf_echo robot1/base_footprint robot2/base_footprint   # iki robot arası
rosrun rqt_tf_tree rqt_tf_tree                   # TF ağacı: map altında iki ayrı dal
```
Koordinatörün kararları, `navigation.launch` terminalinde anlık görünür. Örnek akış:
- `Karsilasma robot1-robot2 (2.49 m): oncelik robot2, robot1 yol verecek`
- `robot1: hiz siniri 0.10 m/s (yavasla)`
- `robot1: BEKLE - robot2 gecene kadar bekliyor (1.5 m)`
- `robot1: DEVAM`

### 5.9 Dünya değişirse haritayı yeniden üretme
```bash
rosrun medinav_gazebo build_hospital_world.py     # dünya + hedef noktaları + odalar + zemin tabelaları
rosrun medinav_navigation build_map.py            # maps/hospital.pgm + hospital.yaml
```

### 5.10 Yürüyen insanlar ve şarj istasyonu
- **Şarj istasyonu** (`models/ChargingStation`): batı kanat koridorunun güney çıkmaz ucunda, tüm kapıların
  ötesinde; koridor trafiğini kapatmaz. İki yuva: `sarj_yuvasi_1` (-11.45, -11.40) robot1, `sarj_yuvasi_2`
  (-9.75, -11.40) robot2; robotlar kuzeye bakarak park eder ve simülasyon buradan başlar. Yalnızca arka ünite
  engeldir; zemin plakası ve işaretler collision'sızdır.
- **Yürüyen insanlar:** 2 hemşire (`Nurse` mesh'i) ve 2 sivil (`Civilian_1`, `Civilian_2`) rotalarında git-gel
  yapar. Rotalar `build_hospital_world.py` içindeki `HUMANS` listesindedir ve `hospital_locations.yaml` →
  `humans` altına yazılır. Gazebo `<actor>`'lerinin collision'ı olmadığı ve LDS LiDAR'ı onları göremediği için
  insanlar kinematik modellerdir; `human_walker.py` pozlarını `/gazebo/set_model_state` ile günceller.
  İnsanlar robota yol verir: yürüyüş şeritlerinde (±0.75 m) önlerindeki robottan 1.1 m, diğer insandan 0.9 m
  mesafede durur; yandan veya arkadan 0.8 m içine yaklaşan robotta da durur. Rotalarındaki bir kapının 1.5 m
  yakınında robot varsa kapıdan 2.6 m önce, kendi şeritlerinde beklerler. Yol 20 s açılmazsa geri dönerler.
- **Bilinen sınır:** Robotun global costmap'i bir insanı son gördüğü yerde, insan lidar menzilinden (3.5 m)
  çıktıktan sonra da engel olarak tutabilir. Robot o bölgeye 3.5 m yaklaşınca iz kendiliğinden silinir; hedef
  ABORTED olursa görev katmanı costmap'i temizleyip yeniden dener. Elle temizlemek için:
  `rosservice call /robot1/move_base/clear_costmaps`

### 5.11 Deney betiği: navigasyon başarımını ölçme

`benchmark.py`, robota hastane birimleri arasında otomatik görevler verir ve her hedef için şunları ölçer:
başarı, süre, alınan yol, hedefteki konum/yön hatası, AMCL konum hatası (Gazebo'daki gerçek konuma göre),
ivme/sarsıntı (konfor) ve global planlama süresi. Her tur başlamadan önce robot başlangıç noktasına taşınır
ve AMCL bu konuma ayarlanır. Bu sayede testler tekrarlanabilir.

**Tek robot birim turu** (robot1 sırasıyla 10 birimi dolaşır, tur 3 kez tekrarlanır):
```bash
# T1: simülasyon (arayüzsüz, daha hızlı)
roslaunch medinav_gazebo hospital_world.launch robot2:=false humans:=false gui:=false
# T2: navigasyon
roslaunch medinav_navigation navigation.launch robot2:=false rviz:=false panel:=false
# T3: deney
rosrun medinav_navigation benchmark.py --senaryo tek --tekrar 3 --etiket tek
```

**İki robotlu karşılaşma senaryoları** (karşı karşıya, kesişen, kapı). Koordinatörün etkisini görmek için
`coordinator:=false` ile de çalıştırılıp sonuçlar karşılaştırılabilir:
```bash
roslaunch medinav_gazebo hospital_world.launch gui:=false
roslaunch medinav_navigation navigation.launch rviz:=false panel:=false
rosrun medinav_navigation benchmark.py --senaryo filo --tekrar 5 --etiket koordinatorlu
```

| Argüman | Varsayılan | Açıklama |
|---|---|---|
| `--senaryo` | `tek` | `tek`, `filo` veya `hepsi` |
| `--tekrar` | `3` | Her senaryonun tekrar sayısı |
| `--etiket` | `deney` | Sonuç klasörünün adı |
| `--zaman-asimi` | `240` | Bir hedef için en uzun süre (s) |
| `--cikti` | `~/medinav_sonuclar` | Sonuçların yazılacağı klasör |

Sonuçlar `~/medinav_sonuclar/<etiket>_<tarih>/` klasörüne yazılır:
- `bacaklar.csv`: her hedef için tüm ölçümler
- `yorunge.csv`: 20 Hz gerçek konum, AMCL tahmini ve hız kayıtları
- `karsilasmalar.csv`: iki robotlu senaryolarda robotlar arası mesafe, temas, bekleme sayısı
- `ozet.txt`: ortalama, standart sapma, en küçük ve en büyük değerler

> Betik gerçek zamanlı simülasyonda robotu sürdüğü için bir tur yaklaşık 13–15 dakika sürer.
> Gazebo'nun **Real Time Factor** değeri düşükse süre uzar. `gui:=false` ve `rviz:=false` ile
> çalıştırmak işlemci yükünü azaltır.

**Örnek sonuç** (tek robot, 3 tur, 30 hedef, toplam 562 m; şarj istasyonu ve yürüyen insanlar eklenmeden önce ölçüldü):

| Metrik | Değer |
|---|---|
| Başarı oranı | 30/30 (%100) |
| Bacak süresi | 81.1 ± 23.1 s |
| Hedefte konum hatası | 11.6 ± 5.4 cm |
| AMCL ortalama / en büyük hata | 5.6 / 14.5 cm |
| Global planlama süresi | 22.3 ± 9.8 ms |
| RMS ivme | 0.08 m/s² |

---

## 6. Depo Yapısı

```
medinav/
├── docs/
│   └── rapor/                   # final raporu (PDF) ve LaTeX kaynağı
├── models/                      # Gazebo modelleri (GAZEBO_MODEL_PATH ile otomatik yüklenir)
│   ├── BedsideTable/  BPCart/  Chair/
│   ├── FemaleVisitorSit/  MalePatientBed/  Nurse/
│   ├── Civilian_1/  Civilian_2/  ChargingStation/
│   ├── medinav_labels/          # zemindeki oda isim tabelaları (build_hospital_world.py üretir)
└── src/
    ├── medinav_gazebo/          # dünya, launch, hedef konumları, dünya üreteci
    │   ├── config/hospital_locations.yaml
    │   ├── launch/hospital_world.launch
    │   ├── rviz/  scripts/  worlds/
    ├── medinav_description/     # taşıma platformlu robot modeli
    │   ├── launch/  rviz/  urdf/
    ├── medinav_navigation/      # harita, AMCL, move_base, filo koordinatörü, görev betiği
    │   ├── config/  launch/  maps/  rviz/  scripts/
    │   │   (scripts/benchmark.py: deney betiği, bkz. 5.11)
    │   └── src/medinav_navigation/fleet.py   # ortak modül: RobotAgent, hedef noktaları
    ├── turtlebot3_description/  turtlebot3_msgs/
    └── turtlebot3_bringup/      turtlebot3_teleop/
```

---

## 7. Katkı ve Geliştirme Akışı (Git Workflow)

`main` dalı **her zaman derlenebilir ve çalışır** durumda tutulur. Doğrudan `main`'e push yapılmaz. Her iş
kendi dalında geliştirilir ve Pull Request (PR) ile birleştirilir.

**Dal isimlendirme:** `feature/<konu>` (yeni özellik), `fix/<konu>` (hata düzeltme), `docs/<konu>` (doküman).
Örnek: `feature/slam-gmapping`, `fix/carrier-friction`.

```bash
# 1) main'i güncelle
cd ~/medinav_ws/src/medinav
git checkout main
git pull origin main

# 2) Yeni dal aç
git checkout -b feature/slam-gmapping

# 3) Geliştir, derle, test et
cd ~/medinav_ws && catkin_make && source devel/setup.bash

# 4) Commit
cd ~/medinav_ws/src/medinav
git add <değişen dosyalar>
git commit -m "SLAM: gmapping launch dosyası eklendi"

# 5) Dalı GitHub'a gönder ve PR aç
git push -u origin feature/slam-gmapping
```

GitHub'da **Compare & pull request** ile PR açın ve en az bir ekip arkadaşından onay isteyin.

**Çakışmaları önlemek için kurallar:**
- İşe başlamadan önce ve PR açmadan önce `git pull origin main` (veya `git rebase main`) ile dalınızı güncelleyin.
- Aynı anda farklı işler yapılırken çakışmayı önlemek için mümkünse ayrı paketlerde çalışın.
  Yeni bir faz için yeni paket açın (örn. `medinav_slam`, `medinav_comfort`).
- `worlds/hospital_medinav.world`, `config/hospital_locations.yaml` ve `maps/hospital.*` **otomatik üretilir**.
  Bunları elle düzenlemeyin; üretici betikleri değiştirip yeniden üretin (bkz. 5.9).
- `build/`, `devel/`, `*.bag` gibi çıktılar `.gitignore` ile dışarıda tutulur. Bunları commit etmeyin.
- Yeni bir Python düğümü eklerken `chmod +x` uygulayın ve paketin `CMakeLists.txt` dosyasındaki
  `catkin_install_python(...)` listesine ekleyin.

---

## 8. Kaynakça ve Teşekkür

- Bu proje, [silakeskin/hospital-service-robot-simulation-_human-robot-interactions](https://github.com/silakeskin/hospital-service-robot-simulation-_human-robot-interactions)
  açık kaynak çalışmasını başlangıç noktası olarak kullanmıştır. Ölçeklendirilmiş TurtleBot3, ilk hastane odası
  ve bazı Gazebo modelleri bu çalışmadan gelmektedir. Orijinal commit geçmişi depoda korunmuştur.
- TurtleBot3 paketleri: [ROBOTIS-GIT/turtlebot3](https://github.com/ROBOTIS-GIT/turtlebot3) (Apache 2.0)
- ROS Noetic: <http://wiki.ros.org/noetic> · Gazebo: <https://gazebosim.org>
