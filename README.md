# MediNav: ROS Tabanlı Otonom Hasta Taşıma Sistemi

> **ROS Noetic · Gazebo 11 · TurtleBot3 Waffle · Ubuntu 20.04**

MediNav, hastane içinde hastaları birimler arasında (hasta odası → radyoloji, acil triyaj → hasta odası vb.)
**otonom ve konforlu** biçimde taşıyan bir mobil robotun simülasyon ortamıdır. Proje; gerçekçi bir hastane katı,
hasta taşıma platformu monte edilmiş bir TurtleBot3 Waffle modeli ve bunların üzerine inşa edilecek
haritalama (SLAM) ile otonom navigasyon katmanlarından oluşur.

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
│                         Görev Katmanı (planlanan)                    │
│   hedef seçimi: config/hospital_locations.yaml  (18 adlandırılmış    │
│   poz: hasta odaları, hemşire istasyonu, radyoloji, acil, eczane…)  │
└──────────────────────────────┬───────────────────────────────────────┘
                               │ hedef poz (map çerçevesi)
┌──────────────────────────────▼───────────────────────────────────────┐
│          Navigasyon Katmanı (planlanan): move_base + AMCL            │
│          global planlayıcı · DWA yerel planlayıcı · costmap         │
└──────────────────────────────┬───────────────────────────────────────┘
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
| `medinav_gazebo` | Hastane dünyası (`worlds/`), birim/hedef konumları (`config/hospital_locations.yaml`), dünya üreteci (`scripts/build_hospital_world.py`), ana başlatma dosyası (`launch/hospital_world.launch`) |
| `medinav_description` | Waffle + taşıma platformu URDF/Xacro modeli (`urdf/medinav_carrier.urdf.xacro`), RViz'de model inceleme |
| `turtlebot3_*` | TurtleBot3 açıklama, mesaj, bringup ve klavye teleop paketleri (depo içinde, ek kurulum gerektirmez) |
| `models/` | Hastane ve insan modelleri: `Nurse`, `FemaleVisitorSit`, `MalePatientBed`, `BPCart`, `BedsideTable`, `Chair` |

### 1.3 Hasta Konforu Yaklaşımı
Taşıma görevinde "hedefe en kısa sürede varmak" tek ölçüt değildir; tasarım şu ilkelere dayanır:

- **Fiziksel güvenlik:** Platformda yanlara kaymayı önleyen kolçaklar ve sırtlık bulunur. Yüklü robotun
  Gazebo'da kaymaması için sürtünme parametreleri ayarlanmıştır.
- **Ölçülebilir konfor:** Oturak merkezine `patient_seat_frame` referans çerçevesi yerleştirilmiştir. Bu çerçeve
  üzerinden hastanın maruz kaldığı **ivme ve sarsıntı (jerk)** değerleri ölçülerek hız/ivme limitleri belirlenecektir.
- **Yumuşak hareket:** Navigasyon fazında doğrusal/açısal ivme limitleri düşük tutulacak, ani duruş ve keskin
  dönüşlerden kaçınılacaktır.
- **Algılama sürekliliği:** Platform dikmelerinin çarpışma (collision) modeli yoktur, böylece LiDAR görüşü kapanmaz.
- **Geniş koridorlar:** Kat planındaki 3.2 m koridorlar ve 2.0 m kapılar, taşıma platformlu robotun güvenli
  manevra yapabileceği şekilde seçilmiştir.

### 1.4 Proje Durumu

| Faz | İçerik | Durum |
|---|---|---|
| 1 | Hastane ortamı (Gazebo dünyası + hedef konumları) | ✅ Tamamlandı |
| 2 | Hasta taşıma platformlu robot modeli (URDF/Xacro) | ✅ Tamamlandı |
| 3 | Teleop ile manuel sürüş | ✅ Tamamlandı |
| 4 | SLAM ile hastane haritasının çıkarılması (gmapping) | ⏳ Planlandı |
| 5 | AMCL + move_base ile otonom navigasyon | ⏳ Planlandı |
| 6 | Görev yöneticisi + konfor metrikleri | ⏳ Planlandı |

---

## 2. Ekip Üyeleri ve İş Bölümü

| Ad Soyad | Öğrenci No | GitHub | Sorumluluk Alanı |
|---|---|---|---|
| _Ad Soyad_ | _No_ | `@kullanici` | Hastane ortamı ve Gazebo dünyası |
| _Ad Soyad_ | _No_ | `@kullanici` | Robot modeli (URDF/Xacro), taşıma platformu |
| _Ad Soyad_ | _No_ | `@kullanici` | SLAM ve haritalama |
| _Ad Soyad_ | _No_ | `@kullanici` | Otonom navigasyon ve görev yönetimi |

**Danışman:** _Unvan Ad Soyad_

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
sudo apt update && sudo apt install -y git python3-catkin-tools ros-noetic-gazebo-ros-pkgs ros-noetic-xacro ros-noetic-robot-state-publisher ros-noetic-joint-state-publisher ros-noetic-joint-state-publisher-gui ros-noetic-rviz ros-noetic-diagnostic-msgs ros-noetic-slam-gmapping ros-noetic-navigation ros-noetic-dwa-local-planner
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
git clone https://github.com/<KULLANICI_ADI>/medinav.git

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
| `x`, `y`, `yaw` | `-13.4`, `8.0`, `0.0` | Başlangıç pozu (Hasta Odası 1 kapısı) |
| `gui` | `true` | Gazebo arayüzü (`false` ile daha hafif çalışır) |
| `rviz` | `false` | `true` ile RViz de açılır |

Örnekler:
```bash
roslaunch medinav_gazebo hospital_world.launch rviz:=true
roslaunch medinav_gazebo hospital_world.launch with_patient:=false gui:=false
```

### 5.2 Teleop ile sürüş (ikinci terminal)
```bash
export TURTLEBOT3_MODEL=waffle
roslaunch turtlebot3_teleop turtlebot3_teleop_key.launch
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

### 5.5 SLAM ile haritalama (Faz 4, planlandı)
Faz tamamlandığında aşağıdaki akış kullanılacaktır:
```bash
# T1: simülasyon
roslaunch medinav_gazebo hospital_world.launch
# T2: gmapping
rosrun gmapping slam_gmapping scan:=scan _base_frame:=base_footprint _odom_frame:=odom
# T3: teleop ile katı gez
roslaunch turtlebot3_teleop turtlebot3_teleop_key.launch
# T4: haritayı kaydet
rosrun map_server map_saver -f ~/hospital_map
```

### 5.6 Otonom navigasyon (Faz 5, planlandı)
AMCL + `move_base` yapılandırması bu fazda `medinav_navigation` paketi olarak eklenecektir.
Hedef pozlar `config/hospital_locations.yaml` dosyasından okunacaktır.

---

## 6. Depo Yapısı

```
medinav/
├── models/                      # Gazebo modelleri (GAZEBO_MODEL_PATH ile otomatik yüklenir)
│   ├── BedsideTable/  BPCart/  Chair/
│   ├── FemaleVisitorSit/  MalePatientBed/  Nurse/
└── src/
    ├── medinav_gazebo/          # dünya, launch, hedef konumları, dünya üreteci
    │   ├── config/hospital_locations.yaml
    │   ├── launch/hospital_world.launch
    │   ├── rviz/  scripts/  worlds/
    ├── medinav_description/     # taşıma platformlu robot modeli
    │   ├── launch/  rviz/  urdf/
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
- Herkes kendi sorumluluk alanındaki pakette çalışır (bkz. [Ekip tablosu](#2-ekip-üyeleri-ve-iş-bölümü)).
  Yeni bir faz için yeni paket açın (örn. `medinav_navigation`, `medinav_slam`).
- `worlds/hospital_medinav.world` ve `config/hospital_locations.yaml` **otomatik üretilir**. Bunları elle
  düzenlemeyin; `scripts/build_hospital_world.py` betiğini değiştirip yeniden üretin.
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
