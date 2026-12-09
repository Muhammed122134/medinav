#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
MediNav hastane kat plani ureticisi - H tipi kat, 35 m x 25 m.

Uretilen dosyalar (tek kaynak = bu script):
  worlds/hospital_medinav.world      Gazebo dunyasi
  config/hospital_locations.yaml     Birim merkezleri + gorev hedef pozlari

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
  * Yeni dis model yok; sadece models/ dizinindeki modeller tekrar kullaniliyor.
"""
import math
import os
import sys
import xml.etree.ElementTree as ET

PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORLD_OUT = os.path.join(PKG_DIR, 'worlds', 'hospital_medinav.world')
LOC_OUT = os.path.join(PKG_DIR, 'config', 'hospital_locations.yaml')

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
)

# ---------------------------------------------------------------------------
# BIRIMLER ve GOREV HEDEFLERI: (anahtar, etiket, merkez(x, y), hedef(x, y, yaw))
# ---------------------------------------------------------------------------
UNITS = [
    ('baslangic',          'Baslangic / Sarj Noktasi (Hasta Odasi 1)',  (-14.85, 9.5),   (-13.4, 8.0, 0.0)),
    ('hasta_odasi_1',      'Hasta Odasi 1 - Yatak Ucu',                 (-14.85, 9.5),   HO1_G),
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
    return ET.ElementTree(sdf)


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
                  '    center: [%.2f, %.2f]' % (cx, cy),
                  '    x: %.2f' % gx, '    y: %.2f' % gy, '    yaw: %.4f' % gyaw]
    with open(path, 'w') as f:
        f.write('\n'.join(lines) + '\n')


def main():
    world_out = sys.argv[1] if len(sys.argv) > 1 else WORLD_OUT
    build_world().write(world_out, xml_declaration=True, encoding='utf-8')
    print('Dunya yazildi : %s  (%d duvar parcasi, %d kutu, %d model)'
          % (world_out, len(wall_segments()), len(BOXES), len(MODELS)))
    if len(sys.argv) <= 1:
        write_locations(LOC_OUT)
        print('Hedefler      : %s  (%d nokta)' % (LOC_OUT, len(UNITS)))


if __name__ == '__main__':
    main()
