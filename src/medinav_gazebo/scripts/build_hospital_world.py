#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
MediNav hastane kat plani ureticisi - H tipi kat, 35 m x 25 m.

Uretilen dosyalar (tek kaynak = bu script):
  worlds/hospital_medinav.world      Gazebo dunyasi
  config/hospital_locations.yaml     Birim merkezleri + gorev hedef pozlari + odalar/kapilar
  ../../models/medinav_labels/       Zemindeki oda isim tabelalari (model.sdf + mesh + doku)
                                     Dokular (PNG) icin Pillow gerekir; yoksa mevcut PNG'ler kullanilir.

Kullanim:
  rosrun medinav_gazebo build_hospital_world.py

Kat plani (metre, dunya cercevesi = harita cercevesi), H tipi:

 y=12.5 +---------+---+----------------------------------+---+---------+
        | HASTA   |   |      PERSONEL / TEKNIK (kapali)  |   | ACIL    |
        | ODASI 1 D   +----------+----------+------------+   D MUDAHALE|
 y= 6.5 +---------+ B | HASTA    | ANA      | HASTA      | D | TRIYAJ  |
        | HASTA   | A | ODASI 3  | HEMSIRE  | ODASI 4    | O D (2 kapi)
        | ODASI 2 D T |          | ISTASYONU|            | G +---------+ y=4.5
 y= 1   +---------+ I +----D-----+---[4m]---+-----D------+ U |         |
        | MERDIVEN| K      ANA ARTER KORIDORU (3.2 m)        K D RADYO-  |
 y=-3   | ASANSOR | A +--------+------[5m]------+--------+ A | LOJI    |
        +---------+ N | WC /   |   BEKLEME      | WC /   | N |  MR/RTG |
        | FIZIK   D A | TEKNIK |   SALONU /     | TEKNIK | A +---------+ y=-4.5
        | TEDAVI /| T |        |   POLIKLINIK   |        | T | ECZANE /|
        | REHAB.  |   |        +----------------+        |   D TIBBI   |
        |         |   |                                  |   | DEPO    |
 y=-12.5+---------+---+----------------------------------+---+---------+
      x=-17.5  -12.2  -9      -6      -4  4    6         9  12.2    17.5
 D = 2.0 m kapi. Kanat koridorlari x in [-12.2,-9] ve [9,12.2]; arter y in [-1.6,1.6].

Performans (VM / Gazebo 11):
  * Tum duvarlar TEK statik model + TEK link icinde (her parca bir collision+visual).
  * Duvar collision'lari z=0..2.5 m tam yukseklik (LiDAR z~0.13 m dahil).
  * Golge kapali, tek yonlu isik, sadece duz renk malzeme, tum mobilyalar statik.
  * Yeni dis model yok; sadece models/ dizinindeki modeller tekrar kullaniliyor
    (medinav_labels bu script tarafindan uretilir: collision'siz zemin tabelalari).
  * Baslangic / sarj istasyonu (models/ChargingStation): bati kanat koridorunun guney
    cikmaz ucu (kapilarin otesi, koridor trafigini kapatmaz), iki yuva: robot1, robot2.
  * Yuruyen insanlar (HUMANS): 2 hemsire (models/Nurse mesh'i) + 2 sivil
    (models/Civilian_1, Civilian_2). Statik olmayan, kinematik modeller; pozlarini
    scripts/human_walker.py gunceller. build_map.py statik olmayan modelleri haritaya
    islemez; LiDAR ise silindir collision'lari gorur (costmap obstacle_layer).
"""
import io
import math
import os
import sys
import xml.etree.ElementTree as ET

PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORLD_OUT = os.path.join(PKG_DIR, 'worlds', 'hospital_medinav.world')
LOC_OUT = os.path.join(PKG_DIR, 'config', 'hospital_locations.yaml')
LABELS_DIR = os.path.normpath(os.path.join(PKG_DIR, '..', '..', 'models', 'medinav_labels'))

PI = math.pi
WALL_T = 0.15        # duvar kalinligi
WALL_H = 2.5         # duvar yuksekligi
DOOR = 2.0           # oda kapisi net genisligi

X_MIN, X_MAX = -17.5, 17.5
Y_MIN, Y_MAX = -12.5, 12.5
WING_OUT, WING_IN = 12.2, 9.0   # kanat koridorlari: |x| in [9.0, 12.2] -> 3.2 m
ART = 1.6                       # ana arter: y in [-1.6, 1.6] -> 3.2 m
CORRIDOR_W = 2 * ART

# ---------------------------------------------------------------------------
# DUVARLAR: (eksen, sabit koordinat, baslangic, bitis, [(kapi_merkezi, genislik), ...])
#   'x' -> duvar x boyunca uzanir (y sabit) | 'y' -> y boyunca uzanir (x sabit)
# ---------------------------------------------------------------------------
WALLS = [
    # --- Dis kabuk ---
    ('x', Y_MAX, X_MIN, X_MAX, []),
    ('x', Y_MIN, X_MIN, X_MAX, []),
    ('y', X_MIN, Y_MIN, Y_MAX, []),
    ('y', X_MAX, Y_MIN, Y_MAX, []),
    # --- Bati kanat koridoru ---
    ('y', -WING_OUT, Y_MIN, Y_MAX, [(9.5, DOOR), (3.75, DOOR), (-7.0, DOOR)]),   # HO1, HO2, Fizik T.
    ('y', -WING_IN, Y_MIN, Y_MAX, [(0.0, CORRIDOR_W)]),                         # arter baglantisi
    # --- Dogu kanat koridoru ---
    ('y', WING_IN, Y_MIN, Y_MAX, [(0.0, CORRIDOR_W)]),
    ('y', WING_OUT, Y_MIN, Y_MAX, [(10.5, DOOR), (6.5, DOOR), (0.0, DOOR), (-8.5, DOOR)]),  # Acil x2, Radyoloji, Depo
    # --- Bati dis blok bolmeleri ---
    ('x', 6.5, X_MIN, -WING_OUT, []),     # HO1 | HO2
    ('x', 1.0, X_MIN, -WING_OUT, []),     # HO2 | merdiven/asansor
    ('x', -3.0, X_MIN, -WING_OUT, []),    # merdiven | fizik tedavi
    # --- Dogu dis blok bolmeleri ---
    ('x', 4.5, WING_OUT, X_MAX, []),      # acil | radyoloji
    ('x', -4.5, WING_OUT, X_MAX, []),     # radyoloji | eczane-depo
    # --- Ana arter ---
    ('x', ART, -WING_IN, WING_IN, [(-6.5, DOOR), (0.0, 4.0), (6.5, DOOR)]),     # HO3, hemsire ist., HO4
    ('x', -ART, -WING_IN, WING_IN, [(0.0, 5.0)]),                               # bekleme salonu
    # --- Orta kuzey blok ---
    ('y', -4.0, ART, 8.5, []),
    ('y', 4.0, ART, 8.5, []),
    ('x', 8.5, -WING_IN, WING_IN, []),    # personel/teknik seridi
    # --- Orta guney blok (bekleme salonu) ---
    ('y', -6.0, -9.6, -ART, []),
    ('y', 6.0, -9.6, -ART, []),
    ('x', -9.6, -6.0, 6.0, []),
]

# ---------------------------------------------------------------------------
# STATIK KUTULAR: (ad, cx, cy, sx, sy, sz, yaw, malzeme)
# ---------------------------------------------------------------------------
BOXES = [
    # Ana hemsire istasyonu: U bankosu + arka dolap
    ('nurse_counter_front',  0.00,  4.60, 4.00, 0.60, 1.05, 0.0, 'Gazebo/SkyBlue'),
    ('nurse_counter_left',  -2.30,  5.60, 0.60, 2.60, 1.05, 0.0, 'Gazebo/SkyBlue'),
    ('nurse_counter_right',  2.30,  5.60, 0.60, 2.60, 1.05, 0.0, 'Gazebo/SkyBlue'),
    ('nurse_cabinet',        0.00,  8.10, 3.00, 0.50, 1.80, 0.0, 'Gazebo/Grey'),
    # Bekleme salonu / poliklinik kayit bankosu
    ('reception_desk',      -3.50, -3.20, 2.50, 0.60, 1.05, 0.0, 'Gazebo/SkyBlue'),
    # Radyoloji: MR gantry + hasta masasi, rontgen standi, kontrol masasi
    ('mr_gantry',           15.60,  2.80, 2.40, 1.00, 2.00, 0.0, 'Gazebo/White'),
    ('mr_table',            15.60,  1.00, 0.70, 2.60, 0.80, 0.0, 'Gazebo/Grey'),
    ('xray_stand',          16.80, -3.00, 0.60, 0.60, 1.90, 0.0, 'Gazebo/Grey'),
    ('radiology_desk',      13.20, -3.30, 1.40, 0.60, 0.75, 0.0, 'Gazebo/Wood'),
    # Eczane / tibbi depo raflari ve ekipman
    ('pharmacy_shelf_east', 17.20, -8.50, 0.45, 6.00, 1.90, 0.0, 'Gazebo/White'),
    ('pharmacy_shelf_south', 14.80, -12.20, 4.00, 0.45, 1.90, 0.0, 'Gazebo/White'),
    ('medical_equipment',   15.50, -9.50, 1.20, 0.80, 1.00, 0.0, 'Gazebo/Grey'),
    # Fizik tedavi: tedavi masalari ve sabit bisiklet
    ('therapy_table_1',    -16.80, -5.00, 0.80, 2.00, 0.70, 0.0, 'Gazebo/Blue'),
    ('therapy_table_2',    -16.80, -8.00, 0.80, 2.00, 0.70, 0.0, 'Gazebo/Blue'),
    ('exercise_bike',      -13.20, -11.60, 0.50, 1.20, 1.00, 0.0, 'Gazebo/DarkGrey'),
]

# ---------------------------------------------------------------------------
# COK PARCALI STATIK OBJELER: (ad, x, y, yaw, [(dx, dy, dz, sx, sy, sz, collision, malzeme)])
# ---------------------------------------------------------------------------
COMPOSITES = [
    # Fizik tedavi paralel bar: zemin platformu + 4 dikme (LiDAR gorur) + 2 tutamak (gorsel)
    ('parallel_bars', -14.80, -10.40, 0.0, [
        (0.0, 0.0, 0.04, 1.00, 3.00, 0.08, True, 'Gazebo/Wood'),
        (-0.40, -1.40, 0.45, 0.06, 0.06, 0.90, True, 'Gazebo/Grey'),
        (0.40, -1.40, 0.45, 0.06, 0.06, 0.90, True, 'Gazebo/Grey'),
        (-0.40, 1.40, 0.45, 0.06, 0.06, 0.90, True, 'Gazebo/Grey'),
        (0.40, 1.40, 0.45, 0.06, 0.06, 0.90, True, 'Gazebo/Grey'),
        (-0.40, 0.0, 0.92, 0.04, 2.86, 0.04, False, 'Gazebo/Grey'),
        (0.40, 0.0, 0.92, 0.04, 2.86, 0.04, False, 'Gazebo/Grey'),
    ]),
]


# ---------------------------------------------------------------------------
# HASTA ODASI SABLONU
#   head: yatak basinin dayandigi duvar ic yuzeyindeki nokta; d: yatak basinin baktigi
#   birim yon (duvara dogru). Yatak, komodin, ziyaretci sandalyesi ve yatak ucundaki
#   gorev hedefi bu iki degerden turetilir.
# ---------------------------------------------------------------------------
BED_HEAD, BED_FOOT, BED_HALF_W = 0.99, 1.15, 0.54   # MalePatientBed mesh olculeri
GOAL_GAP = 0.83                                     # yatak ucu ile robot merkezi arasi


def patient_room(tag, head, d):
    hx, hy = head
    dx, dy = d
    sx, sy = -dy, dx                       # yatagin sol yani
    yaw_d = math.atan2(dy, dx)
    bx, by = hx - dx * (BED_HEAD + 0.05), hy - dy * (BED_HEAD + 0.05)
    models = [
        ('bed_' + tag, 'MalePatientBed', bx, by, 0.0, yaw_d + PI),
        ('bedside_' + tag, 'BedsideTable', hx - dx * 0.33 + sx * 0.95, hy - dy * 0.33 + sy * 0.95, 0.0, yaw_d),
        ('chair_' + tag, 'Chair', hx - dx * 1.6 - sx * 1.1, hy - dy * 1.6 - sy * 1.1, 0.0, math.atan2(sy, sx)),
    ]
    reach = BED_HEAD + 0.05 + BED_FOOT + GOAL_GAP
    goal = (hx - dx * reach, hy - dy * reach, yaw_d)
    return models, goal


IW = WALL_T / 2   # duvar yari kalinligi (ic yuzey hesabi icin)
HO1_M, HO1_G = patient_room('room1', (X_MIN + IW, 9.5), (-1, 0))
HO2_M, HO2_G = patient_room('room2', (X_MIN + IW, 3.75), (-1, 0))
HO3_M, HO3_G = patient_room('room3', (-6.5, 8.5 - IW), (0, 1))
HO4_M, HO4_G = patient_room('room4', (6.5, 8.5 - IW), (0, 1))


def chair_row(prefix, x0, y, n, step, visitors):
    """Yuzu -y'ye bakan sandalye sirasi; 'visitors' indekslerine oturan ziyaretci koyar.
    (Ziyaretci-sandalye goreli konumu orijinal oda4 sahnesinden alinmistir.)"""
    out = []
    for i in range(n):
        x = x0 + i * step
        out.append(('%s_chair_%d' % (prefix, i), 'Chair', x, y, 0.0, -1.5752))
        if i in visitors:
            out.append(('%s_visitor_%d' % (prefix, i), 'FemaleVisitorSit', x + 0.28, y - 0.02, 0.103, 0.0))
    return out


# ---------------------------------------------------------------------------
# MEVCUT MODELLER (models/): (ad, model, x, y, z, yaw)
# ---------------------------------------------------------------------------
MODELS = (
    HO1_M + HO2_M + HO3_M + HO4_M
    + [('bpcart_room1', 'BPCart', -16.90, 11.80, 0.0, 0.0)]
    # Ana hemsire istasyonu (U bankosunun icinde)
    + [('nurse_station_1', 'Nurse', -0.80, 5.80, 0.0, -PI / 2),
       ('nurse_station_2', 'Nurse', 1.00, 6.00, 0.0, -PI / 2),
       ('chair_station_1', 'Chair', -1.40, 6.60, 0.0, -1.5752),
       ('chair_station_2', 'Chair', 0.40, 6.80, 0.0, -1.5752)]
    # Bekleme salonu: 2 sira x 5 sandalye, 3 ziyaretci
    + chair_row('waiting_a', -1.70, -6.00, 5, 0.85, {0, 3})
    + chair_row('waiting_b', -1.70, -7.60, 5, 0.85, {2})
    + [('side_table_waiting', 'BedsideTable', 3.20, -6.00, 0.0, 0.0)]
    # Acil mudahale / triyaj: 2 sedye + 2 tansiyon arabasi
    + [('triage_bed_1', 'MalePatientBed', X_MAX - IW - BED_HEAD - 0.05, 7.00, 0.0, PI),
       ('triage_bed_2', 'MalePatientBed', X_MAX - IW - BED_HEAD - 0.05, 10.00, 0.0, PI),
       ('bpcart_triage_1', 'BPCart', 17.00, 8.50, 0.0, PI / 2),
       ('bpcart_triage_2', 'BPCart', 17.00, 11.70, 0.0, PI / 2)]
    # Radyoloji kontrol masasi sandalyesi
    + [('chair_radiology', 'Chair', 13.20, -4.00, 0.0, PI / 2)]
    # Eczane / tibbi ekipman deposu: 3 tansiyon arabasi
    + [('bpcart_depot_1', 'BPCart', 13.00, -5.30, 0.0, 0.0),
       ('bpcart_depot_2', 'BPCart', 13.80, -5.30, 0.0, 0.0),
       ('bpcart_depot_3', 'BPCart', 14.60, -5.30, 0.0, 0.0)]
    # Baslangic / sarj istasyonu: bati kanat guney cikmaz ucu (arka unite guney duvarina dayali)
    + [('charging_station', 'ChargingStation', -10.60, -11.60, 0.0, 0.0)]
)

# ---------------------------------------------------------------------------
# SARJ ISTASYONU YUVALARI (models/ChargingStation ile ayni olculer):
#   istasyon merkezi (-10.6, -11.6); yuvalar x = merkez -+ 0.85, y = merkez + 0.2.
#   Robot yuvada kuzeye (+y, koridora) bakar: kalkista donmeden cikar.
#   Yuvalar arasi 1.7 m > koordinatorun stop_dist'i (1.5 m): iki robot ayni anda
#   gorev alinca birbirini 'karsilasma' sanip beklemez. Duvara / arka uniteye mesafe
#   > inflation_radius (0.6 m): yuva hedefi maliyetsiz.
# ---------------------------------------------------------------------------
DOCK_CENTER = (-10.60, -11.60)
DOCK_BAYS = [(-11.45, -11.40, PI / 2),    # robot1
             (-9.75, -11.40, PI / 2)]     # robot2

# ---------------------------------------------------------------------------
# BIRIMLER ve GOREV HEDEFLERI: (anahtar, etiket, merkez(x, y), hedef(x, y, yaw))
# ---------------------------------------------------------------------------
UNITS = [
    ('sarj_yuvasi_1',      'Baslangic / Sarj Istasyonu - Yuva 1 (robot1)', DOCK_CENTER,  DOCK_BAYS[0]),
    ('sarj_yuvasi_2',      'Baslangic / Sarj Istasyonu - Yuva 2 (robot2)', DOCK_CENTER,  DOCK_BAYS[1]),
    ('hasta_odasi_1',     'Hasta Odasi 1 - Yatak Ucu',                 (-14.85, 9.5),   HO1_G),
    ('hasta_odasi_2',      'Hasta Odasi 2 - Yatak Ucu',                 (-14.85, 3.75),  HO2_G),
    ('hasta_odasi_3',      'Hasta Odasi 3 - Yatak Ucu',                 (-6.5, 5.05),    HO3_G),
    ('hasta_odasi_4',      'Hasta Odasi 4 - Yatak Ucu',                 (6.5, 5.05),     HO4_G),
    ('hemsire_istasyonu',  'Ana Hemsire Istasyonu - Banko Onu',         (0.0, 5.05),     (0.0, 3.3, PI / 2)),
    ('bekleme_salonu',     'Bekleme Salonu / Poliklinik Girisi',        (0.0, -5.6),     (0.0, -3.5, -PI / 2)),
    ('radyoloji',          'Radyoloji ve Goruntuleme (MR / Rontgen)',   (14.85, 0.0),    (14.3, 1.0, 0.0)),
    ('acil_triyaj',        'Acil Mudahale / Triyaj',                    (14.85, 8.5),    (14.4, 8.5, 0.0)),
    ('eczane_depo',        'Eczane ve Tibbi Ekipman Deposu',            (14.85, -8.5),   (14.0, -8.5, 0.0)),
    ('fizik_tedavi',       'Fizik Tedavi / Rehabilitasyon',             (-14.85, -7.75), (-14.6, -6.5, PI)),
    ('koridor_merkez',     'Ana Arter Koridoru - Merkez',               (0.0, 0.0),      (0.0, 0.0, 0.0)),
    ('kavsak_bati',        'Bati Kanat / Arter Kavsagi',                (-10.6, 0.0),    (-10.6, 0.0, 0.0)),
    ('kavsak_dogu',        'Dogu Kanat / Arter Kavsagi',                (10.6, 0.0),     (10.6, 0.0, 0.0)),
    ('bati_kanat_kuzey',   'Bati Kanat Koridoru - Kuzey',               (-10.6, 9.0),    (-10.6, 9.0, -PI / 2)),
    ('bati_kanat_guney',   'Bati Kanat Koridoru - Guney',               (-10.6, -9.0),   (-10.6, -9.0, PI / 2)),
    ('dogu_kanat_kuzey',   'Dogu Kanat Koridoru - Kuzey',               (10.6, 9.0),     (10.6, 9.0, -PI / 2)),
    ('dogu_kanat_guney',   'Dogu Kanat Koridoru - Guney',               (10.6, -9.0),    (10.6, -9.0, PI / 2)),
]

# Kontrol panelinde gorunen Turkce adlar (UNITS anahtarlariyla ayni)
DISPLAY = {
    'sarj_yuvasi_1': 'Şarj İstasyonu - Yuva 1',
    'sarj_yuvasi_2': 'Şarj İstasyonu - Yuva 2',
    'hasta_odasi_1': 'Hasta Odası 1',
    'hasta_odasi_2': 'Hasta Odası 2',
    'hasta_odasi_3': 'Hasta Odası 3',
    'hasta_odasi_4': 'Hasta Odası 4',
    'hemsire_istasyonu': 'Hemşire İstasyonu',
    'bekleme_salonu': 'Bekleme Salonu',
    'radyoloji': 'Radyoloji',
    'acil_triyaj': 'Acil / Triyaj',
    'eczane_depo': 'Eczane / Depo',
    'fizik_tedavi': 'Fizik Tedavi',
    'koridor_merkez': 'Ana Koridor - Merkez',
    'kavsak_bati': 'Batı Kavşak',
    'kavsak_dogu': 'Doğu Kavşak',
    'bati_kanat_kuzey': 'Batı Kanat - Kuzey',
    'bati_kanat_guney': 'Batı Kanat - Güney',
    'dogu_kanat_kuzey': 'Doğu Kanat - Kuzey',
    'dogu_kanat_guney': 'Doğu Kanat - Güney',
}

# ---------------------------------------------------------------------------
# ODALAR (oda / koridor mantigi icin): (anahtar, (x0, x1, y0, y1), [(kapi_x, kapi_y, ic_nx, ic_ny)])
#   Dikdortgen = duvar eksenleri. Bu dikdortgenlerin disindaki her yer koridor sayilir.
#   Kapi listesi bos olan odalarin (hemsire istasyonu 4 m, bekleme salonu 5 m) agzi
#   genistir: kapi ortalama manevrasi yapilmaz, yalnizca oda hiz siniri uygulanir.
#   (ic_nx, ic_ny): kapidan odanin icine dogru birim yon.
# ---------------------------------------------------------------------------
WING_C = (WING_IN + WING_OUT) / 2      # kanat koridoru orta ekseni |x| = 10.6
DOOR_IN = 1.0                          # kapi ortalama noktasi: kapinin 1 m icerisi
ROOMS = [
    ('hasta_odasi_1',     (X_MIN, -WING_OUT, 6.5, Y_MAX),   [(-WING_OUT, 9.5, -1, 0)]),
    ('hasta_odasi_2',     (X_MIN, -WING_OUT, 1.0, 6.5),     [(-WING_OUT, 3.75, -1, 0)]),
    ('fizik_tedavi',      (X_MIN, -WING_OUT, Y_MIN, -3.0),  [(-WING_OUT, -7.0, -1, 0)]),
    ('hasta_odasi_3',     (-WING_IN, -4.0, ART, 8.5),       [(-6.5, ART, 0, 1)]),
    ('hemsire_istasyonu', (-4.0, 4.0, ART, 8.5),            []),
    ('hasta_odasi_4',     (4.0, WING_IN, ART, 8.5),         [(6.5, ART, 0, 1)]),
    ('bekleme_salonu',    (-6.0, 6.0, -9.6, -ART),          []),
    ('acil_triyaj',       (WING_OUT, X_MAX, 4.5, Y_MAX),    [(WING_OUT, 10.5, 1, 0), (WING_OUT, 6.5, 1, 0)]),
    ('radyoloji',         (WING_OUT, X_MAX, -4.5, 4.5),     [(WING_OUT, 0.0, 1, 0)]),
    ('eczane_depo',       (WING_OUT, X_MAX, Y_MIN, -4.5),   [(WING_OUT, -8.5, 1, 0)]),
]


def door_points(cx, cy, nx, ny):
    """Kapi icin (ic nokta, dis nokta). Ic nokta kapinin DOOR_IN icerisi; dis nokta
    kapinin onundeki koridorun orta ekseni (kanat: |x| = 10.6, ana arter: y = 0)."""
    inside = (cx + nx * DOOR_IN, cy + ny * DOOR_IN)
    outside = (WING_C if cx > 0 else -WING_C, cy) if nx != 0 else (cx, 0.0)
    return inside, outside


# ---------------------------------------------------------------------------
# YURUYEN INSANLAR: (model adi, model, gorunen ad, hiz m/s, [(x, y, bekleme_s), ...])
#   model 'Nurse': models/Nurse mesh'i (gorsel) + silindir collision, dunyaya gomulu
#   model 'Civilian_N': models/Civilian_N dizini (include)
#   human_walker.py noktalari sirayla gezer, sonda ters yonde geri doner (git-gel).
#   Rota kurallari:
#     * Koridorda robotlarin kullandigi orta eksenden (arter y = 0, kanat |x| = 10.6)
#       0.8-0.9 m kenarda yurunur (arter: kuzey seridi y = +0.9 hemsire, guney seridi
#       y = -0.9 sivil; kanatlar: ic duvar tarafi |x| = 9.8). Duvara en az ~0.45 m.
#     * Odalarda yatak / komodin / sandalye / masa kenarlarina en az ~0.3 m; robotun
#       gorev hedef noktasinin (UNITS) uzerinde durulmaz.
#     * Dort rota birbirinden ayri bolgelerde: hemsire 1 bati, hemsire 2 dogu (kuzey
#       seridi), sivil 1 dogu, sivil 2 bati (guney seridi); kesisen parca yok.
# ---------------------------------------------------------------------------
HUMANS = [
    ('nurse_walk_1', 'Nurse', 'Hemşire 1 (İstasyon - Oda 3 - Oda 1)', 0.45, [
        (-1.30, 3.00, 6.0),      # hemsire istasyonu, robot hedefinin (0, 3.3) solu
        (-1.30, 0.90, 0.0),      # ana arter kuzey seridi
        (-6.50, 0.90, 0.0),      # Hasta Odasi 3 kapisi onu
        (-6.50, 2.60, 0.0),      # kapinin 1 m icerisi
        (-7.70, 4.00, 0.0),
        (-7.70, 6.00, 8.0),      # Oda 3: yatagin bati yani (yatak x [-7.04, -5.96])
        (-7.70, 4.00, 0.0),
        (-6.50, 2.60, 0.0),
        (-6.50, 0.90, 0.0),
        (-9.80, 0.90, 0.0),      # bati kavsak (kanadin ic duvar tarafi)
        (-9.80, 9.50, 0.0),      # bati kanat, Hasta Odasi 1 kapisi hizasi
        (-13.20, 9.50, 0.0),     # kapinin 1 m icerisi
        (-14.20, 8.20, 0.0),
        (-15.60, 8.20, 8.0),     # Oda 1: yatagin guney yani (yatak y [8.96, 10.04])
    ]),
    ('nurse_walk_2', 'Nurse', 'Hemşire 2 (İstasyon - Oda 4 - Acil)', 0.40, [
        (1.30, 3.00, 6.0),       # hemsire istasyonu, robot hedefinin sagi
        (1.30, 0.90, 0.0),
        (6.50, 0.90, 0.0),       # Hasta Odasi 4 kapisi onu
        (6.50, 2.60, 0.0),
        (5.30, 4.00, 0.0),
        (5.30, 6.00, 8.0),       # Oda 4: yatagin bati yani (yatak x [5.96, 7.04])
        (5.30, 4.00, 0.0),
        (6.50, 2.60, 0.0),
        (6.50, 0.90, 0.0),
        (9.80, 0.90, 0.0),       # dogu kavsak
        (9.80, 6.50, 0.0),       # dogu kanat, acil alt kapisi hizasi
        (13.20, 6.50, 0.0),      # kapinin 1 m icerisi
        (14.60, 5.70, 8.0),      # Acil: sedye 1'in guneyi (sedye y [6.46, 7.54])
    ]),
    ('civilian_walk_1', 'Civilian_1', 'Ziyaretçi 1 (Bekleme - Radyoloji)', 0.50, [
        (2.60, -4.60, 10.0),     # bekleme salonu, sandalye sirasinin (y -6.0) kuzeyi
        (1.80, -2.40, 0.0),
        (1.80, -0.90, 0.0),      # ana arter guney seridi
        (11.60, -0.90, 0.0),     # dogu kavsak; kavsak_dogu hedefinden (10.6, 0) 0.9 m uzakta
        (11.70, -0.30, 0.0),
        (13.30, -0.30, 0.0),     # radyoloji kapisinin (y [-1, 1]) icerisi
        (14.20, -1.60, 8.0),     # radyoloji: MR masasi (x >= 15.25) ile konsol (y <= -3.0) arasi
    ]),
    ('civilian_walk_2', 'Civilian_2', 'Ziyaretçi 2 (Bekleme - Fizik Tedavi)', 0.45, [
        (-1.60, -4.40, 10.0),    # bekleme salonu, kayit bankosunun (x <= -2.25) dogusu
        (-1.60, -2.40, 0.0),
        (-1.60, -0.90, 0.0),     # ana arter guney seridi
        (-9.80, -0.90, 0.0),     # bati kavsak
        (-9.80, -6.60, 0.0),     # bati kanat, fizik tedavi kapisi (y [-8, -6]) hizasi
        (-13.30, -6.60, 0.0),    # kapinin icerisi
        (-15.40, -4.60, 8.0),    # fizik tedavi: tedavi masasi (x <= -16.4) ile robot hedefi arasi
    ]),
]
# Nurse.obj ayaklarin altindaki noktaya gore x [-0.10, 0.47], y [-0.24, 0.19]: gorsel bu
# kadar kaydirilir, boylece model cercevesi = govde merkezi (rota noktasi). Yuz +x.
NURSE_MESH_OFFSET = (-0.185, 0.025)
NURSE_RADIUS, NURSE_HEIGHT = 0.28, 1.62


def human_start(waypoints):
    """Ilk rota noktasi ve ikinci noktaya bakan yaw."""
    (x0, y0, _), (x1, y1, _) = waypoints[0], waypoints[1]
    return x0, y0, math.atan2(y1 - y0, x1 - x0)


def human_xml(name, model, waypoints):
    x, y, yaw = human_start(waypoints)
    pose = '<pose>%.4f %.4f 0 0 0 %.4f</pose>' % (x, y, yaw)
    if model != 'Nurse':
        return ('<include><uri>model://%s</uri><name>%s</name><static>0</static>%s</include>'
                % (model, name, pose))
    return ('<model name="%s"><static>0</static>%s<link name="body">'
            '<kinematic>1</kinematic><gravity>0</gravity>'
            '<visual name="visual"><pose>%.3f %.3f 0 0 0 0</pose><cast_shadows>0</cast_shadows>'
            '<geometry><mesh><uri>model://Nurse/meshes/Nurse.obj</uri></mesh></geometry></visual>'
            '<collision name="collision"><pose>0 0 %.3f 0 0 0</pose><geometry><cylinder>'
            '<radius>%.3f</radius><length>%.3f</length></cylinder></geometry></collision>'
            '</link></model>' % (name, pose, NURSE_MESH_OFFSET[0], NURSE_MESH_OFFSET[1],
                                 NURSE_HEIGHT / 2, NURSE_RADIUS, NURSE_HEIGHT))


# ---------------------------------------------------------------------------
# ZEMIN TABELALARI: (anahtar, yazi, x, y, genislik, yukseklik, yaw)
#   Yukaridan bakista (+x saga, +y yukari) okunacak sekilde zemine yatirilmis levhalar.
#   Collision yok: robotlar ve lidar etkilenmez, harita (build_map.py) degismez.
# ---------------------------------------------------------------------------
LABELS = [
    ('hasta_odasi_1',  'HASTA ODASI 1',      -14.85,  7.30, 3.0, 0.75, 0.0),
    ('hasta_odasi_2',  'HASTA ODASI 2',      -14.85,  1.90, 3.0, 0.75, 0.0),
    ('merdiven',       'MERDİVEN / ASANSÖR', -14.85, -1.00, 4.0, 0.75, 0.0),
    ('fizik_tedavi',   'FİZİK TEDAVİ',       -14.40, -4.10, 3.0, 0.75, 0.0),
    ('hasta_odasi_3',  'HASTA ODASI 3',       -6.50,  3.00, 3.0, 0.75, 0.0),
    ('hemsire',        'HEMŞİRE İSTASYONU',    0.00,  2.90, 3.8, 0.75, 0.0),
    ('hasta_odasi_4',  'HASTA ODASI 4',        6.50,  3.00, 3.0, 0.75, 0.0),
    ('personel',       'PERSONEL / TEKNİK',    0.00, 10.50, 4.0, 0.75, 0.0),
    ('bekleme',        'BEKLEME SALONU',       1.20, -4.40, 3.4, 0.75, 0.0),
    ('wc_bati',        'WC / TEKNİK',         -7.50, -5.50, 2.4, 0.60, 0.0),
    ('wc_dogu',        'WC / TEKNİK',          7.50, -5.50, 2.4, 0.60, 0.0),
    ('radyoloji',      'RADYOLOJİ',           14.85, -1.60, 3.0, 0.75, 0.0),
    ('acil',           'ACİL / TRİYAJ',       14.30,  5.40, 3.0, 0.75, 0.0),
    ('eczane',         'ECZANE / DEPO',       14.60, -6.80, 3.0, 0.75, 0.0),
    ('ana_koridor',    'ANA KORİDOR',         -3.50,  0.00, 3.0, 0.75, 0.0),
    ('bati_kanat',     'BATI KANAT',         -10.60, -4.50, 3.0, 0.75, PI / 2),
    ('dogu_kanat',     'DOĞU KANAT',          10.60,  4.50, 3.0, 0.75, PI / 2),
    # Sarj istasyonu plakasinin (on kenari y = -10.4) hemen onunde. Kendine ozgu yukseklik
    # (0.65): ayni yukseklikteki tabelalar ortak puntoyla yazildigi icin digerlerini etkilemez.
    ('sarj',           'ŞARJ İSTASYONU',     -10.60, -9.95, 2.8, 0.65, 0.0),
]
# Girisi olmayan (kapali) alanlar: yalnizca isim; gri tabela, kontrol panelinde hedef degil
CLOSED_LABELS = {'merdiven', 'personel', 'wc_bati', 'wc_dogu'}
LABEL_PX = 160            # doku cozunurlugu: piksel / metre
LABEL_Z = 0.004           # zeminin (ve koridor seritlerinin) hemen ustu

# ===========================================================================


def material_xml(name):
    return ('<material><script><uri>file://media/materials/scripts/gazebo.material</uri>'
            '<name>%s</name></script></material>' % name)


def box_elems(idx, x, y, z, sx, sy, sz, yaw=0.0, material=None, collision=True):
    """Bir link icine konacak collision + visual elemanlari (link pozuna goreli)."""
    pose = '<pose>%.4f %.4f %.4f 0 0 %.4f</pose>' % (x, y, z, yaw)
    geom = '<geometry><box><size>%.4f %.4f %.4f</size></box></geometry>' % (sx, sy, sz)
    col = '<collision name="c%d">%s%s</collision>' % (idx, pose, geom) if collision else ''
    vis = '<visual name="v%d">%s<cast_shadows>0</cast_shadows>%s%s</visual>' % (
        idx, pose, geom, material_xml(material) if material else '')
    return col + vis


def static_model(name, x, y, yaw, elems):
    return ET.fromstring('<model name="%s"><static>1</static><pose>%.4f %.4f 0 0 0 %.4f</pose>'
                         '<link name="link">%s</link></model>' % (name, x, y, yaw, ''.join(elems)))


def wall_segments():
    """Kapi bosluklari cikarilmis duvar parcalari: (cx, cy, sx, sy).
    Yalnizca duvarin DIS uclari T/2 uzatilir (koseler kapanir); kapi kenarlari
    uzatilmaz, boylece kapi net genisligi tam olarak verilen deger olur."""
    segs = []
    for axis, fixed, a, b, doors in WALLS:
        cuts = sorted((c - w / 2.0, c + w / 2.0) for c, w in doors)
        pieces, cur = [], a
        for d0, d1 in cuts:
            pieces.append((cur, d0, cur == a, False))
            cur = d1
        pieces.append((cur, b, cur == a, True))
        for s, e, ext_s, ext_e in pieces:
            s2 = s - WALL_T / 2 if ext_s else s
            e2 = e + WALL_T / 2 if ext_e else e
            if e2 - s2 <= 1e-3:
                continue
            mid, length = (s2 + e2) / 2.0, e2 - s2
            segs.append((mid, fixed, length, WALL_T) if axis == 'x' else (fixed, mid, WALL_T, length))
    return segs


def build_world():
    sdf = ET.Element('sdf', version='1.7')
    world = ET.SubElement(sdf, 'world', name='medinav_hospital')
    for xml in (
        '<light name="sun" type="directional"><cast_shadows>0</cast_shadows>'
        '<pose>0 0 15 0 0 0</pose><diffuse>0.85 0.85 0.85 1</diffuse>'
        '<specular>0.1 0.1 0.1 1</specular><direction>-0.4 0.2 -0.9</direction></light>',
        '<scene><ambient>0.55 0.55 0.55 1</ambient><background>0.75 0.8 0.85 1</background>'
        '<shadows>0</shadows><grid>0</grid></scene>',
        '<physics type="ode"><max_step_size>0.001</max_step_size><real_time_factor>1</real_time_factor>'
        '<real_time_update_rate>1000</real_time_update_rate></physics>',
        '<gravity>0 0 -9.8</gravity>',
    ):
        world.append(ET.fromstring(xml))

    # Zemin: tek collision kutusu + koridorlar icin gorsel (collision'siz) seritler
    world.append(static_model('floor', 0, 0, 0, [
        box_elems(0, (X_MIN + X_MAX) / 2, (Y_MIN + Y_MAX) / 2, -0.005,
                  X_MAX - X_MIN + 1.0, Y_MAX - Y_MIN + 1.0, 0.01, material='Gazebo/Grey'),
        box_elems(1, 0, 0, 0.0005, 2 * WING_IN, CORRIDOR_W, 0.001, material='Gazebo/White', collision=False),
        box_elems(2, -(WING_IN + WING_OUT) / 2, 0, 0.0005, WING_OUT - WING_IN, Y_MAX - Y_MIN, 0.001,
                  material='Gazebo/White', collision=False),
        box_elems(3, (WING_IN + WING_OUT) / 2, 0, 0.0005, WING_OUT - WING_IN, Y_MAX - Y_MIN, 0.001,
                  material='Gazebo/White', collision=False),
    ]))

    # Tum duvarlar: tek model, tek link
    world.append(static_model('medinav_walls', 0, 0, 0, [
        box_elems(i, cx, cy, WALL_H / 2, sx, sy, WALL_H, material='Gazebo/White')
        for i, (cx, cy, sx, sy) in enumerate(wall_segments())]))

    for name, cx, cy, sx, sy, sz, yaw, mat in BOXES:
        world.append(static_model(name, cx, cy, yaw, [box_elems(0, 0, 0, sz / 2, sx, sy, sz, material=mat)]))

    for name, x, y, yaw, parts in COMPOSITES:
        world.append(static_model(name, x, y, yaw, [
            box_elems(i, dx, dy, dz, sx, sy, sz, material=mat, collision=col)
            for i, (dx, dy, dz, sx, sy, sz, col, mat) in enumerate(parts)]))

    for name, model, x, y, z, yaw in MODELS:
        world.append(ET.fromstring(
            '<include><uri>model://%s</uri><name>%s</name><static>1</static>'
            '<pose>%.4f %.4f %.4f 0 0 %.4f</pose></include>' % (model, name, x, y, z, yaw)))

    # Yuruyen insanlar (statik degil, kinematik; pozu human_walker.py gunceller)
    for name, model, label, speed, waypoints in HUMANS:
        world.append(ET.fromstring(human_xml(name, model, waypoints)))

    # Zemin tabelalari (oda isimleri): tek statik model, collision yok
    world.append(ET.fromstring(
        '<include><uri>model://medinav_labels</uri><name>medinav_labels</name>'
        '<static>1</static><pose>0 0 0 0 0 0</pose></include>'))
    return ET.ElementTree(sdf)


# ===========================================================================
# ZEMIN TABELALARI: PNG doku + COLLADA levha + model.sdf
# ===========================================================================
DAE_TEMPLATE = '''<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>
  <library_images><image id="img" name="img"><init_from>{png}</init_from></image></library_images>
  <library_effects>
    <effect id="fx"><profile_COMMON>
      <newparam sid="surf"><surface type="2D"><init_from>img</init_from></surface></newparam>
      <newparam sid="samp"><sampler2D><source>surf</source></sampler2D></newparam>
      <technique sid="common"><lambert>
        <emission><color>0.3 0.3 0.3 1</color></emission>
        <ambient><color>1 1 1 1</color></ambient>
        <diffuse><texture texture="samp" texcoord="UVMap"/></diffuse>
      </lambert></technique>
    </profile_COMMON></effect>
  </library_effects>
  <library_materials><material id="mat" name="mat"><instance_effect url="#fx"/></material></library_materials>
  <library_geometries>
    <geometry id="geo" name="label"><mesh>
      <source id="pos">
        <float_array id="pos-a" count="12">{pos}</float_array>
        <technique_common><accessor source="#pos-a" count="4" stride="3">
          <param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>
        </accessor></technique_common>
      </source>
      <source id="nrm">
        <float_array id="nrm-a" count="3">0 0 1</float_array>
        <technique_common><accessor source="#nrm-a" count="1" stride="3">
          <param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>
        </accessor></technique_common>
      </source>
      <source id="uv">
        <float_array id="uv-a" count="8">0 0 1 0 1 1 0 1</float_array>
        <technique_common><accessor source="#uv-a" count="4" stride="2">
          <param name="S" type="float"/><param name="T" type="float"/>
        </accessor></technique_common>
      </source>
      <vertices id="vtx"><input semantic="POSITION" source="#pos"/></vertices>
      <triangles material="mat" count="2">
        <input semantic="VERTEX" source="#vtx" offset="0"/>
        <input semantic="NORMAL" source="#nrm" offset="1"/>
        <input semantic="TEXCOORD" source="#uv" offset="2" set="0"/>
        <p>0 0 0 1 0 1 2 0 2 0 0 0 2 0 2 3 0 3</p>
      </triangles>
    </mesh></geometry>
  </library_geometries>
  <library_visual_scenes><visual_scene id="scene" name="scene">
    <node id="label" name="label">
      <instance_geometry url="#geo"><bind_material><technique_common>
        <instance_material symbol="mat" target="#mat">
          <bind_vertex_input semantic="UVMap" input_semantic="TEXCOORD" input_set="0"/>
        </instance_material>
      </technique_common></bind_material></instance_geometry>
    </node>
  </visual_scene></library_visual_scenes>
  <scene><instance_visual_scene url="#scene"/></scene>
</COLLADA>
'''

LABEL_BG, LABEL_FG = (232, 240, 250), (24, 52, 110)          # gidilebilen birim / koridor
CLOSED_BG, CLOSED_FG = (214, 214, 214), (105, 105, 105)       # girisi olmayan alan
FONT_CANDIDATES = [
    '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf',
    '/usr/share/fonts/truetype/ubuntu/Ubuntu-B.ttf',
    'C:/Windows/Fonts/arialbd.ttf',
]


def label_png(path, text, w, h, max_size=None, colors=(LABEL_BG, LABEL_FG)):
    """Yazili tabela dokusu. Pillow yoksa False doner (mevcut PNG korunur).
    Yazi tabelaya sigan en buyuk punto ile, max_size verilirse en fazla onunla yazilir.
    Donus: kullanilan punto (Pillow yoksa None)."""
    try:
        from PIL import Image, ImageDraw, ImageFont
    except ImportError:
        return None
    W, H = int(round(w * LABEL_PX)), int(round(h * LABEL_PX))
    bg, fg = colors
    img = Image.new('RGB', (W, H), bg)
    d = ImageDraw.Draw(img)
    b = max(3, H // 24)
    d.rectangle([b, b, W - 1 - b, H - 1 - b], outline=fg, width=b)
    font_path = next((f for f in FONT_CANDIDATES if os.path.exists(f)), None)
    size = min(int(H * 0.62), max_size or 10 ** 6)
    while True:
        font = ImageFont.truetype(font_path, size) if font_path else ImageFont.load_default()
        try:
            x0, y0, x1, y1 = d.textbbox((0, 0), text, font=font)
        except AttributeError:      # Pillow < 8 (Ubuntu 20.04: 7.0)
            (tw, th), (ox, oy) = d.textsize(text, font=font), font.getoffset(text)
            x0, y0, x1, y1 = ox, oy, tw, th
        if (x1 - x0 <= W - 8 * b and y1 - y0 <= H - 6 * b) or size <= 10 or not font_path:
            break
        size -= 2
    d.text(((W - (x1 - x0)) / 2 - x0, (H - (y1 - y0)) / 2 - y0), text, font=font, fill=fg)
    img.save(path)
    return size


def write_labels():
    """models/medinav_labels: her tabela icin <anahtar>.png + <anahtar>.dae, model.sdf, model.config"""
    mesh_dir = os.path.join(LABELS_DIR, 'meshes')
    if not os.path.isdir(mesh_dir):
        os.makedirs(mesh_dir)
    # Ayni yukseklikteki tabelalar ayni puntoyla yazilir: once her biri icin sigan punto bulunur
    tmp = os.path.join(mesh_dir, '_olcum.png')
    sizes = {}
    for key, text, x, y, w, h, yaw in LABELS:
        s = label_png(tmp, text, w, h)
        if s is not None:
            sizes[h] = min(sizes.get(h, s), s)
    if os.path.exists(tmp):
        os.remove(tmp)
    visuals, png_ok = [], True
    for key, text, x, y, w, h, yaw in LABELS:
        png = os.path.join(mesh_dir, key + '.png')
        colors = (CLOSED_BG, CLOSED_FG) if key in CLOSED_LABELS else (LABEL_BG, LABEL_FG)
        if label_png(png, text, w, h, sizes.get(h), colors) is None:
            png_ok = png_ok and os.path.exists(png)
        hw, hh = w / 2.0, h / 2.0
        pos = '%g %g 0 %g %g 0 %g %g 0 %g %g 0' % (-hw, -hh, hw, -hh, hw, hh, -hw, hh)
        with io.open(os.path.join(mesh_dir, key + '.dae'), 'w', encoding='utf-8', newline='\n') as f:
            f.write(DAE_TEMPLATE.format(png=key + '.png', pos=pos))
        visuals.append(
            '      <visual name="%s"><pose>%.3f %.3f %.3f 0 0 %.4f</pose><cast_shadows>0</cast_shadows>\n'
            '        <geometry><mesh><uri>model://medinav_labels/meshes/%s.dae</uri></mesh></geometry>\n'
            '      </visual>\n' % (key, x, y, LABEL_Z, yaw, key))
    sdf = ('<?xml version="1.0"?>\n'
           '<!-- OTOMATIK URETILDI: medinav_gazebo/scripts/build_hospital_world.py (LABELS) -->\n'
           '<sdf version="1.7">\n  <model name="medinav_labels">\n    <static>true</static>\n'
           '    <link name="link">\n' + ''.join(visuals) + '    </link>\n  </model>\n</sdf>\n')
    with io.open(os.path.join(LABELS_DIR, 'model.sdf'), 'w', encoding='utf-8', newline='\n') as f:
        f.write(sdf)
    with io.open(os.path.join(LABELS_DIR, 'model.config'), 'w', encoding='utf-8', newline='\n') as f:
        f.write('<?xml version="1.0"?>\n<model>\n  <name>medinav_labels</name>\n  <version>1.0</version>\n'
                '  <sdf version="1.7">model.sdf</sdf>\n  <description>MediNav zemin oda isim tabelalari '
                '(collision yok)</description>\n</model>\n')
    return png_ok


def write_locations(path):
    lines = [
        '# OTOMATIK URETILDI: scripts/build_hospital_world.py - elle duzenlemeyin;',
        '# script icindeki UNITS listesini degistirip yeniden calistirin.',
        '# Cerceve: map (= Gazebo dunya cercevesi). x, y: metre | yaw: radyan (0 = +x)',
        '# center: birimin geometrik merkezi | x/y/yaw: robotun gidecegi hedef poz',
        'frame_id: map',
        'locations:',
    ]
    for key, label, (cx, cy), (gx, gy, gyaw) in UNITS:
        lines += ['  %s:' % key, '    label: "%s"' % label,
                  '    name: "%s"' % DISPLAY.get(key, label),
                  '    center: [%.2f, %.2f]' % (cx, cy),
                  '    x: %.2f' % gx, '    y: %.2f' % gy, '    yaw: %.4f' % gyaw]
    lines += [
        '# rooms: oda / koridor mantigi. rect: [x0, x1, y0, y1] (bunlarin disi koridor).',
        '# doors: center = kapi ortasi, inside = kapinin %.1f m icerisi (cikista ortalanma noktasi),' % DOOR_IN,
        '#        outside = kapi onundeki koridor ekseni (giriste ortalanma noktasi)',
        'rooms:',
    ]
    for key, (x0, x1, y0, y1), doors in ROOMS:
        lines += ['  %s:' % key, '    rect: [%.2f, %.2f, %.2f, %.2f]' % (x0, x1, y0, y1)]
        if not doors:
            lines.append('    doors: []')
            continue
        lines.append('    doors:')
        for cx, cy, nx, ny in doors:
            (ix, iy), (ox, oy) = door_points(cx, cy, nx, ny)
            lines += ['      - center: [%.2f, %.2f]' % (cx, cy),
                      '        inside: [%.2f, %.2f]' % (ix, iy),
                      '        outside: [%.2f, %.2f]' % (ox, oy)]
    lines += [
        '# humans: yuruyen insanlar (scripts/human_walker.py). waypoints: [x, y, bekleme_s];',
        '#         noktalar sirayla gezilir, sonda ters yonde geri donulur (git-gel).',
        'humans:',
    ]
    for name, model, label, speed, waypoints in HUMANS:
        lines += ['  %s:' % name, '    name: "%s"' % label, '    model: %s' % model,
                  '    speed: %.2f' % speed, '    waypoints:']
        lines += ['      - [%.2f, %.2f, %.1f]' % wp for wp in waypoints]
    with io.open(path, 'w', encoding='utf-8', newline='\n') as f:
        f.write('\n'.join(lines) + '\n')


def main():
    world_out = sys.argv[1] if len(sys.argv) > 1 else WORLD_OUT
    data = io.BytesIO()     # bayt olarak yaz: Windows'ta da satir sonlari '\n' kalir
    build_world().write(data, xml_declaration=True, encoding='utf-8')
    with open(world_out, 'wb') as f:
        f.write(data.getvalue().replace(b'\r\n', b'\n'))
    print('Dunya yazildi : %s  (%d duvar parcasi, %d kutu, %d model, %d yuruyen insan)'
          % (world_out, len(wall_segments()), len(BOXES), len(MODELS), len(HUMANS)))
    if len(sys.argv) <= 1:
        write_locations(LOC_OUT)
        print('Hedefler      : %s  (%d nokta, %d oda)' % (LOC_OUT, len(UNITS), len(ROOMS)))
        if write_labels():
            print('Tabelalar     : %s  (%d tabela)' % (LABELS_DIR, len(LABELS)))
        else:
            print('UYARI: Pillow (python3-pil) yok ve bazi tabela dokulari eksik: '
                  'sudo apt install python3-pil')


if __name__ == '__main__':
    main()
