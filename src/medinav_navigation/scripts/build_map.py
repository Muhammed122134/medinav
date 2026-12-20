#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
MediNav: Gazebo dunya dosyasindan 2B doluluk haritasi (map_server formati) uretir.

SLAM ile gezmeye gerek kalmadan, dunyadaki TUM collision geometrisi (duvarlar,
kutular, models/ altindaki mobilya ve insan mesh'leri) yukaridan izdusumu alinarak
haritaya islenir. Boylece harita, Gazebo dunyasiyla birebir ortusur.

Kullanim:
  rosrun medinav_navigation build_map.py
  (dunya: medinav_gazebo/worlds/hospital_medinav.world -> maps/hospital.pgm + .yaml)

Dunya degistiginde (build_hospital_world.py calistirildiktan sonra) bu betigi
yeniden calistirin.
"""
import math
import os
import xml.etree.ElementTree as ET

import numpy as np
import rospkg

RES = 0.05                    # m/piksel
X_RANGE = (-18.0, 18.0)       # harita siniri (dunya: x in [-17.5, 17.5])
Y_RANGE = (-13.0, 13.0)       # (dunya: y in [-12.5, 12.5])
Z_MIN, Z_MAX = 0.02, 1.50     # bu yukseklik bandina giren geometri engel sayilir
                              # (zemin haric; robot+hasta yuksekligine kadar)
FREE, OCC = 254, 0

RP = rospkg.RosPack()
GAZEBO_PKG = RP.get_path('medinav_gazebo')
NAV_PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORLD = os.path.join(GAZEBO_PKG, 'worlds', 'hospital_medinav.world')
MODELS_DIR = os.path.normpath(os.path.join(GAZEBO_PKG, '..', '..', 'models'))
OUT_PGM = os.path.join(NAV_PKG, 'maps', 'hospital.pgm')
OUT_YAML = os.path.join(NAV_PKG, 'maps', 'hospital.yaml')


def pose_matrix(text):
    """SDF '<pose>x y z r p y</pose>' -> 4x4 homojen donusum."""
    v = [float(a) for a in (text or '').split()] + [0.0] * 6
    x, y, z, r, p, w = v[:6]
    cr, sr, cp, sp, cw, sw = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(w), math.sin(w)
    m = np.eye(4)
    m[:3, :3] = [[cw * cp, cw * sp * sr - sw * cr, cw * sp * cr + sw * sr],
                 [sw * cp, sw * sp * sr + cw * cr, sw * sp * cr - cw * sr],
                 [-sp, cp * sr, cp * cr]]
    m[:3, 3] = [x, y, z]
    return m


def child_pose(elem):
    p = elem.find('pose')
    return pose_matrix(p.text if p is not None else None)


def load_obj(path):
    verts, tris = [], []
    with open(path) as f:
        for line in f:
            if line.startswith('v '):
                verts.append([float(a) for a in line.split()[1:4]])
            elif line.startswith('f '):
                idx = [int(tok.split('/')[0]) for tok in line.split()[1:]]
                idx = [i - 1 if i > 0 else len(verts) + i for i in idx]
                for k in range(1, len(idx) - 1):           # poligon -> ucgen yelpazesi
                    tris.append((idx[0], idx[k], idx[k + 1]))
    return np.array(verts), np.array(tris, dtype=int)


def box_vertices(size):
    sx, sy, sz = [float(a) / 2 for a in size.split()]
    return np.array([[x, y, z] for x in (-sx, sx) for y in (-sy, sy) for z in (-sz, sz)])


def resolve_uri(uri):
    assert uri.startswith('model://'), uri
    return os.path.join(MODELS_DIR, uri[len('model://'):])


def collisions(model_elem, model_tf):
    """Bir <model> icindeki her collision icin, yukseklik bandina giren noktalarin
    dunya cercevesindeki (x, y) kumesini dondurur."""
    out = []
    for link in model_elem.findall('link'):
        link_tf = model_tf @ child_pose(link)
        for col in link.findall('collision'):
            tf = link_tf @ child_pose(col)
            geom = col.find('geometry')
            box, mesh = geom.find('box'), geom.find('mesh')
            if box is not None:
                v = box_vertices(box.find('size').text)
            elif mesh is not None:
                v, t = load_obj(resolve_uri(mesh.find('uri').text.strip()))
                sc = mesh.find('scale')
                if sc is not None:
                    v = v * np.array([float(a) for a in sc.text.split()])
            else:
                continue
            vw = (tf[:3, :3] @ v.T).T + tf[:3, 3]
            if box is not None:
                keep = vw if vw[:, 2].max() >= Z_MIN and vw[:, 2].min() <= Z_MAX else vw[:0]
            else:   # mesh: bandla kesisen ucgenlerin kose noktalari
                z = vw[t][:, :, 2]
                hit = (z.max(axis=1) >= Z_MIN) & (z.min(axis=1) <= Z_MAX)
                keep = vw[np.unique(t[hit])]
            if len(keep) >= 3:
                out.append(keep[:, :2])
    return out


def is_static(*elems):
    """Ilk <static> etiketi bulunan elemana gore (include'unki modelinkinden once gelir).
    Statik olmayan modeller (yuruyen insanlar) haritaya islenmez: costmap'te LiDAR ile gorulur."""
    for e in elems:
        s = e.find('static')
        if s is not None:
            return s.text.strip().lower() in ('1', 'true')
    return False


def world_geometry():
    world = ET.parse(WORLD).getroot().find('world')
    geoms = []
    for model in world.findall('model'):
        if is_static(model):
            geoms += collisions(model, child_pose(model))
    for inc in world.findall('include'):
        sdf = ET.parse(os.path.join(resolve_uri(inc.find('uri').text.strip()), 'model.sdf'))
        model = sdf.getroot().find('model')
        if is_static(inc, model):
            geoms += collisions(model, child_pose(inc) @ child_pose(model))
    return geoms


def convex_hull(pts):
    """Andrew monotone chain; saat yonunun tersine kose listesi."""
    pts = sorted(set(map(tuple, np.round(pts, 4))))
    if len(pts) < 3:
        return pts

    def half(seq):
        h = []
        for p in seq:
            while len(h) >= 2 and ((h[-1][0] - h[-2][0]) * (p[1] - h[-2][1])
                                   - (h[-1][1] - h[-2][1]) * (p[0] - h[-2][0])) <= 0:
                h.pop()
            h.append(p)
        return h[:-1]
    return half(pts) + half(reversed(pts))


def rasterize(grid, geoms):
    """Her collision parcasinin yukaridan dolu izdusumunu (dis bukey zarf) isaretler."""
    h, w = grid.shape
    for pts in geoms:
        hull = np.array(convex_hull(pts))
        if len(hull) < 3:
            continue
        px = (hull[:, 0] - X_RANGE[0]) / RES        # dunya -> piksel
        py = (hull[:, 1] - Y_RANGE[0]) / RES
        c0, c1 = max(int(math.floor(px.min())), 0), min(int(math.ceil(px.max())), w - 1)
        r0, r1 = max(int(math.floor(py.min())), 0), min(int(math.ceil(py.max())), h - 1)
        if c0 > c1 or r0 > r1:
            continue
        cx, cy = np.meshgrid(np.arange(c0, c1 + 1) + 0.5, np.arange(r0, r1 + 1) + 0.5)
        inside = np.ones_like(cx, dtype=bool)
        for i in range(len(hull)):                  # her kenarin sol tarafi
            ax, ay, bx, by = px[i], py[i], px[(i + 1) % len(hull)], py[(i + 1) % len(hull)]
            edge = math.hypot(bx - ax, by - ay)
            # 0.5 piksel tolerans: ince duvarlar (0.15 m = 3 px) kesintisiz kalir
            inside &= ((bx - ax) * (cy - ay) - (by - ay) * (cx - ax)) >= -0.5 * edge
        grid[r0:r1 + 1, c0:c1 + 1][inside] = OCC


def main():
    w = int(round((X_RANGE[1] - X_RANGE[0]) / RES))
    h = int(round((Y_RANGE[1] - Y_RANGE[0]) / RES))
    grid = np.full((h, w), FREE, dtype=np.uint8)
    geoms = world_geometry()
    rasterize(grid, geoms)
    img = np.flipud(grid)                              # PGM: ilk satir = harita ustu

    os.makedirs(os.path.dirname(OUT_PGM), exist_ok=True)
    with open(OUT_PGM, 'wb') as f:
        f.write(b'P5\n# MediNav build_map.py\n%d %d\n255\n' % (w, h))
        f.write(img.tobytes())
    with open(OUT_YAML, 'w') as f:
        f.write('# OTOMATIK URETILDI: scripts/build_map.py (kaynak: %s)\n' % os.path.basename(WORLD))
        f.write('image: hospital.pgm\nresolution: %.3f\norigin: [%.3f, %.3f, 0.0]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n' % (RES, X_RANGE[0], Y_RANGE[0]))
    print('Harita yazildi: %s (%dx%d piksel, %d collision parcasi, %%%.1f dolu)'
          % (OUT_PGM, w, h, len(geoms), 100.0 * (grid == OCC).mean()))


if __name__ == '__main__':
    main()
