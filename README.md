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
│               Görev Katmanı: medinav_navigation/hastane_gorev.py     │
│   hedef seçimi: config/hospital_locations.yaml  (18 adlandırılmış    │
│   poz: hasta odaları, hemşire istasyonu, radyoloji, acil, eczane…)  │
└──────────────────────────────┬───────────────────────────────────────┘
                               │ hedef poz (map çerçevesi)
┌──────────────────────────────▼───────────────────────────────────────┐
│          Navigasyon Katmanı: medinav_navigation (move_base + AMCL)   │
│          NavFn global · DWA yerel planlayıcı · costmap · harita     │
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
| `medinav_navigation` | Hastane haritası (`maps/`), AMCL + move_base ayarları (`config/`), `navigation.launch`, görev betiği `hastane_gorev.py`, harita üreteci `build_map.py` |
| `turtlebot3_*` | TurtleBot3 açıklama, mesaj, bringup ve klavye teleop paketleri (depo içinde, ek kurulum gerektirmez) |
| `models/` | Hastane ve insan modelleri: `Nurse`, `FemaleVisitorSit`, `MalePatientBed`, `BPCart`, `BedsideTable`, `Chair` |

### 1.3 Hasta Konforu Yaklaşımı
Taşıma görevinde "hedefe en kısa sürede varmak" tek ölçüt değildir; tasarım şu ilkelere dayanır:

- **Fiziksel güvenlik:** Platformda yanlara kaymayı önleyen kolçaklar ve sırtlık bulunur. Yüklü robotun
  Gazebo'da kaymaması için sürtünme parametreleri ayarlanmıştır.
- **Ölçülebilir konfor:** Oturak merkezine `patient_seat_frame` referans çerçevesi yerleştirilmiştir. Bu çerçeve
  üzerinden hastanın maruz kaldığı **ivme ve sarsıntı (jerk)** değerleri ölçülerek hız/ivme limitleri belirlenecektir.
- **Yumuşak hareket:** Yerel planlayıcı (DWA), TurtleBot3 varsayılanlarından çok daha düşük limitlerle çalışır:
  en fazla 0.22 m/s ve 0.8 rad/s hız, 0.4 m/s² doğrusal ve 1.0 rad/s² açısal ivme. Geri vites kullanılmaz.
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
| 6 | Görev yöneticisi (`hastane_gorev.py`: adlandırılmış noktalar arası sıralı görev) | 🟡 Temel sürüm hazır |
| 7 | Konfor metrikleri (ivme/sarsıntı ölçümü) | ⏳ Planlandı |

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

### 5.5 Otonom navigasyon
Haritayı SLAM ile çıkarmak gerekmez. `maps/hospital.pgm`, Gazebo dünyasındaki tüm çarpışma geometrisinden
birebir üretilmiştir: duvarlar, bankolar, yataklar, sandalyeler, arabalar ve insan modelleri.

```bash
# T1: simülasyon
roslaunch medinav_gazebo hospital_world.launch
# T2: harita + AMCL + move_base + RViz
roslaunch medinav_navigation navigation.launch
```
RViz'de **2D Nav Goal** aracıyla haritada bir noktaya tıklayarak robotu gönderebilirsiniz.

> Robotu farklı bir başlangıç pozunda başlatırsanız aynı `x`, `y`, `yaw` değerlerini `navigation.launch` dosyasına
> da verin. Örnek: `navigation.launch x:=0 y:=0 yaw:=0`. Ya da RViz'deki **2D Pose Estimate** aracını kullanın.

### 5.6 Görev betiği: hastane birimleri arasında taşıma
`hastane_gorev.py`, hedefleri `medinav_gazebo/config/hospital_locations.yaml` dosyasındaki 18 adlandırılmış noktadan
okur ve sırayla `move_base`'e gönderir:

```bash
# T3: tek hedef
rosrun medinav_navigation hastane_gorev.py radyoloji
# Sıralı görev: Hasta Odası 3 → Radyoloji → Başlangıç
rosrun medinav_navigation hastane_gorev.py hasta_odasi_3 radyoloji baslangic
# Koordinatla: x y yaw (map çerçevesi, metre / radyan)
rosrun medinav_navigation hastane_gorev.py 3.5 -2.0 1.57
# Argümansız çalıştırınca kullanım ve tüm nokta adları listelenir
rosrun medinav_navigation hastane_gorev.py
```

Tanımlı noktalar: `baslangic`, `hasta_odasi_1`…`hasta_odasi_4`, `hemsire_istasyonu`, `bekleme_salonu`,
`radyoloji`, `acil_triyaj`, `eczane_depo`, `fizik_tedavi`, `koridor_merkez`, `kavsak_bati`, `kavsak_dogu`,
`bati_kanat_kuzey`, `bati_kanat_guney`, `dogu_kanat_kuzey`, `dogu_kanat_guney`.

### 5.7 Dünya değişirse haritayı yeniden üretme
```bash
rosrun medinav_gazebo build_hospital_world.py     # dünya + hedef noktaları
rosrun medinav_navigation build_map.py            # maps/hospital.pgm + hospital.yaml
```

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
    ├── medinav_navigation/      # harita, AMCL, move_base, görev betiği
    │   ├── config/  launch/  maps/  rviz/  scripts/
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
  Yeni bir faz için yeni paket açın (örn. `medinav_slam`, `medinav_comfort`).
- `worlds/hospital_medinav.world`, `config/hospital_locations.yaml` ve `maps/hospital.*` **otomatik üretilir**.
  Bunları elle düzenlemeyin; üretici betikleri değiştirip yeniden üretin (bkz. 5.7).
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
