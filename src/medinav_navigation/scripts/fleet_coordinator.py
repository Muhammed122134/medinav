#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""MediNav filo koordinatoru: robotlar arasi iletisim, carpisma/kilitlenme onleme, gorev dagitimi.

Yayinlar:
  /fleet/status            (String, JSON)  tum robotlarin konum/durum/hedef bilgisi (2 Hz)
  /<r>/fleet/status        (String, JSON)  robot bazli ayni bilgi (2 Hz)
  /<r>/fleet/hold          (Bool)          True: dur ve bekle (WAITING)
  /<r>/fleet/yield         (PoseStamped)   kilitlenmede cekilme noktasi
  /<r>/fleet/others        (PointCloud2)   diger robotlarin ayak izi -> costmap fleet_layer
  /<r>/fleet/clear         (PointCloud2)   fleet_layer temizleme halkasi
  /fleet/task_events       (String, JSON)  gorev atama / sonuc olaylari
  /<r>/fleet/cancel        (Bool)          RobotAgent'a gorev iptali
Dinler:
  /<r>/fleet/task          (String, JSON)  RobotAgent gorev durumu (hastane_gorev.py veya dagitici)
  /<r>/move_base/NavfnROS/plan (Path)      robotun global yolu (koridorda kacis tahmini icin)
  /map                     (OccupancyGrid) kacis noktasinin bos alanda olmasi icin
  /fleet/task_request      (String)        yeni gorev: "[robot [--simdi]] nokta1 [nokta2 ...]"
                                           robot verilmezse bostaki en yakin robota atanir;
                                           --simdi: robotun mevcut gorevini iptal edip hemen basla
  /fleet/cancel            (String)        "robot1" | "robot2" | "all": aktif gorevi ve
                                           kuyruktaki gorevlerini iptal et
  /fleet/speed_limits      (String, JSON)  {"koridor": 0.40, "oda": 0.20} hiz sinirlari (m/s),
                                           robotlar giderken de aninda uygulanir (kontrol paneli)

Bolge hiz siniri: koridorda normal_speed (0.40 m/s), oda ve kapi bolgesinde
  room_speed (0.20 m/s); karsilasmada yavaslama (0.10 m/s) bunlardan onceliklidir.
  (navigation.launch: koridor_hizi, oda_hizi)

Koridorda tahminli kacis (ikisi de gorevdeyken):
  * Iki robotun global yollari, ikisi de ayni hizla (predict_speed, 0.35 m/s) gidiyormus gibi
    predict_time (15 s) ileriye simule edilir. Ayni anda conflict_dist'ten (0.9 m) fazla
    yaklasacaklarsa ve karsi karsiya geliyorlarsa (yon farki > ~110 derece) karsilasma
    erkenden baslar.
  * Hedefine (yol uzunlugu) daha uzak olan robot, koridordaysa, oncelikli robotun gelecek
    yolundan en az dodge_clear (0.9 m) uzaktaki en yakin bos noktaya kenara cekilir ve
    oncelikli robot onu gecene kadar orada bekler; sonra yoluna devam eder.
  * Kacis noktasi bulunamazsa veya robot oda/kapi bolgesindeyse asagidaki kurallar gecerlidir.

Kurallar (robot cifti icin):
  * Mesafe < slow_dist (2.5 m) ve ikisi de gorevdeyse karsilasma baslar; oncelik o anda
    hedefine (kalan yol) daha yakin olan robota verilir (esitlikte robot1) ve karsilasma
    bitene kadar degismez.
  * Dusuk oncelikli robot: slow_dist icinde yavaslar (max_vel_x -> slow_speed, 0.10 m/s),
    stop_dist (1.5 m) icinde durur (WAITING); mesafe release_dist'i (2.0 m) asinca devam eder.
  * Kilitlenme: dusuk oncelikli beklerken oncelikli robot deadlock_time (15 s) boyunca
    0.3 m ilerleyemezse, dusuk oncelikli robot oncelikli robotun yolundan uzak bir noktaya
    cekilir (yield). Yine cozulmezse roller degistirilir.
  * Hedef dolu: bir robotun hedefinde gorevdeki diger robot duruyorsa hedef bosalana kadar bekler.
  * Ayni hedef: iki robotun hedefleri 1.0 m'den yakinsa, hedefe uzak olan robot hedefe
    3 m kala bekler; diger robot hedefi bosaltinca devam eder.
"""
import collections
import json
import math
import threading

import dynamic_reconfigure.client
import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Header, String
from tf.transformations import euler_from_quaternion, quaternion_from_euler

from medinav_navigation.fleet import (IDLE, MOVING, WAITING, Hospital, RobotAgent,
                                      wait_for_clock)

# Robot ayak izi (base_footprint cercevesi) + konum belirsizligi icin pay
FOOTPRINT = (-0.30, 0.20, -0.21, 0.21)   # x_min, x_max, y_min, y_max
FOOTPRINT_MARGIN = 0.05
MARK_RANGE = 8.0       # diger robotlarin bu mesafedeki ayak izi noktalari costmap'e islenir
CLEAR_RADIUS = 8.05    # temizleme halkasi (MARK_RANGE'den buyuk: eski izler kalmaz)
HEAD_ON_COS = math.cos(math.radians(110))   # bundan kucuk yon kosinusu = karsi karsiya


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def seg_dist(p, a, b):
    """p noktasinin a-b dogru parcasina uzakligi"""
    ax, ay, bx, by = a[0], a[1], b[0], b[1]
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)


def footprint_grid(step=0.05):
    """Ayak izi icini dolduran nokta izgarasi, (N, 2) dizi."""
    x0, x1, y0, y1 = FOOTPRINT
    m = FOOTPRINT_MARGIN
    xs = np.arange(x0 - m, x1 + m + 1e-9, step)
    ys = np.arange(y0 - m, y1 + m + 1e-9, step)
    gx, gy = np.meshgrid(xs, ys)
    return np.c_[gx.ravel(), gy.ravel()]


class Track(object):
    """Bir yol (polyline) uzerinde yay uzunluguna gore konum: at(s) -> (N, 2)."""

    def __init__(self, pts):
        p = [tuple(pts[0])]
        for q in pts[1:]:
            if dist(q, p[-1]) > 1e-3:
                p.append(tuple(q))
        self.p = np.asarray(p, dtype=float)
        seg = np.hypot(*np.diff(self.p, axis=0).T) if len(self.p) > 1 else np.zeros(0)
        self.cum = np.r_[0.0, np.cumsum(seg)]
        self.length = float(self.cum[-1])

    @classmethod
    def from_pose(cls, path, pose):
        """path icinde pozun en yakin noktasindan sonrasi, pozla baslayarak."""
        if not path:
            return cls([pose[:2]])
        d2 = [(x - pose[0]) ** 2 + (y - pose[1]) ** 2 for x, y in path]
        i = int(np.argmin(d2))
        return cls([pose[:2]] + list(path[i + 1:]))

    def at(self, s):
        s = np.clip(np.atleast_1d(np.asarray(s, dtype=float)), 0.0, self.length)
        if len(self.p) == 1:
            return np.repeat(self.p, len(s), axis=0)
        return np.c_[np.interp(s, self.cum, self.p[:, 0]), np.interp(s, self.cum, self.p[:, 1])]

    def direction(self, s, ahead=0.3):
        """s noktasindaki hareket yonu (birim vektor); yolun sonundaysa None."""
        a, b = self.at([s, s + ahead])
        v = b - a
        n = math.hypot(v[0], v[1])
        return v / n if n > 1e-3 else None


class RobotView(object):
    """Koordinatorun bir robot hakkinda bildikleri."""

    PATH_FRESH = 3.0    # s: navfn 1 Hz planlar; daha eski yol (robot bekliyorsa) kullanilmaz

    def __init__(self, name):
        self.name = name
        self.pose = None          # (x, y, yaw) map cercevesinde
        self.stamp = None
        self.task = None          # RobotAgent'tan gelen son JSON
        self.task_time = None
        self.path = None          # [(x, y), ...] son global yol
        self.path_time = None
        self.zone = None
        self.hold = False
        self.slow = False
        self.speed = None         # DWA'ya en son yazilan hiz siniri (None: henuz yazilmadi)
        self.speed_retry = None   # hiz ayari basarisizsa bir sonraki deneme zamani
        self.reason = ""
        self.history = collections.deque(maxlen=400)
        self.dyn = None
        latch = dict(queue_size=1, latch=True)
        self.hold_pub = rospy.Publisher("/%s/fleet/hold" % name, Bool, **latch)
        self.yield_pub = rospy.Publisher("/%s/fleet/yield" % name, PoseStamped, queue_size=1)
        self.status_pub = rospy.Publisher("/%s/fleet/status" % name, String, queue_size=1)
        self.others_pub = rospy.Publisher("/%s/fleet/others" % name, PointCloud2, queue_size=1)
        self.clear_pub = rospy.Publisher("/%s/fleet/clear" % name, PointCloud2, queue_size=1)
        self.cancel_pub = rospy.Publisher("/%s/fleet/cancel" % name, Bool, queue_size=1)
        rospy.Subscriber("/%s/fleet/task" % name, String, self._task_cb)
        rospy.Subscriber("/%s/move_base/NavfnROS/plan" % name, Path, self._path_cb, queue_size=1)
        self.hold_pub.publish(Bool(False))

    def _task_cb(self, msg):
        self.task = json.loads(msg.data)
        self.task_time = rospy.Time.now()

    def _path_cb(self, msg):
        self.path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self.path_time = rospy.Time.now()

    @property
    def state(self):
        if self.task is None or (rospy.Time.now() - self.task_time).to_sec() > 2.0:
            return IDLE
        return self.task["state"]

    @property
    def active(self):
        return self.state in (MOVING, WAITING)

    @property
    def goal(self):
        if self.active and self.task.get("goal"):
            return tuple(self.task["goal"])
        return None

    def track(self):
        """Robotun guncel yolu (Track) veya None (gorev yok / bekliyor / yol eski)."""
        if not (self.active and self.path and self.pose) or self.hold:
            return None
        if (rospy.Time.now() - self.path_time).to_sec() > self.PATH_FRESH:
            return None
        return Track.from_pose(self.path, self.pose)

    def remaining(self):
        """Hedefe kalan yol: guncel yol uzunlugu + yol sonundan hedefe kus ucusu
        (yol bir kapi ara noktasina gidiyor olabilir). Yol yoksa kus ucusu."""
        g = self.goal
        if not (g and self.pose):
            return float("inf")
        t = self.track()
        if t is None:
            return dist(self.pose, g)
        return t.length + dist(t.p[-1], g)


class Encounter(object):
    def __init__(self, prio, low):
        self.prio, self.low = prio, low
        self.holding = False
        self.hold_since = None
        self.prio_ref = None
        self.yielded = False
        self.mode = None          # None | "dodge" (kenara cekildi) | "done" (kacis bitti)
        self.dodge_since = None
        self.low_path = None      # kacistan onceki yol (geri donunce izleyecegi)


class FleetCoordinator(object):
    def __init__(self):
        self.names = rospy.get_param("~robots", ["robot1", "robot2"])
        self.slow_dist = rospy.get_param("~slow_dist", 2.5)
        self.stop_dist = rospy.get_param("~stop_dist", 1.5)
        self.release_dist = rospy.get_param("~release_dist", 2.0)
        self.slow_speed = rospy.get_param("~slow_speed", 0.10)
        self.normal_speed = rospy.get_param("~normal_speed", 0.40)
        self.room_speed = rospy.get_param("~room_speed", 0.20)
        self.deadlock_time = rospy.get_param("~deadlock_time", 15.0)
        self.goal_conflict = rospy.get_param("~goal_conflict_dist", 1.0)
        # Koridorda tahminli kacis
        self.dodge = rospy.get_param("~dodge", True)
        self.predict_speed = rospy.get_param("~predict_speed", 0.875 * self.normal_speed)
        self.predict_time = rospy.get_param("~predict_time", 15.0)
        self.conflict_dist = rospy.get_param("~conflict_dist", 0.9)
        self.dodge_clear = rospy.get_param("~dodge_clear", 0.9)
        self.dodge_radius = rospy.get_param("~dodge_radius", 3.0)
        self.dodge_timeout = rospy.get_param("~dodge_timeout", 60.0)
        self.robot_clear = rospy.get_param("~robot_clear", 0.45)   # kacis noktasinda duvara pay

        self.hospital = Hospital()
        self.frame, self.points = self.hospital.frame, self.hospital.points
        self.robots = {n: RobotView(n) for n in self.names}
        self.encounters = {}
        self.dodge_retry = {}     # robot cifti -> kacis noktasi bulunamadiysa tekrar deneme zamani
        self.grid = None
        rospy.Subscriber("/map", OccupancyGrid, self._map_cb, queue_size=1)
        self.tf_buf = tf2_ros.Buffer(rospy.Duration(10.0))
        self.tf_lis = tf2_ros.TransformListener(self.tf_buf)
        self.fp = footprint_grid()
        n_ring = int(2 * math.pi * CLEAR_RADIUS / 0.04)
        ang = np.linspace(0.0, 2 * math.pi, n_ring, endpoint=False)
        ring = np.c_[CLEAR_RADIUS * np.cos(ang), CLEAR_RADIUS * np.sin(ang), np.full(n_ring, 0.1)]
        # Halka her robotun kendi cercevesinde ayni: bir kez paketlenir, yalnizca baslik degisir
        self.ring_msg = point_cloud2.create_cloud_xyz32(Header(), ring.astype(np.float32).tolist())

        self.status_pub = rospy.Publisher("/fleet/status", String, queue_size=1)
        self.events_pub = rospy.Publisher("/fleet/task_events", String, queue_size=10)
        self.agents = {n: RobotAgent(n, self.frame, tf_buffer=self.tf_buf, hospital=self.hospital)
                       for n in self.names}
        self.busy = set()
        self.queue = collections.deque()      # [(robot veya None, [nokta, ...]), ...]
        self.qlock = threading.Lock()
        rospy.Subscriber("/fleet/task_request", String, self._task_request_cb)
        rospy.Subscriber("/fleet/cancel", String, self._cancel_cb)
        rospy.Subscriber("/fleet/speed_limits", String, self._speed_cb)
        self.tick = 0
        rospy.loginfo("Filo koordinatoru basladi: %s", ", ".join(self.names))

    # ---------------------------------------------------------------- harita
    def _map_cb(self, msg):
        g = np.asarray(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
        self.grid_res = msg.info.resolution
        self.grid_origin = (msg.info.origin.position.x, msg.info.origin.position.y)
        self.grid = (g > 50) | (g < 0)          # dolu veya bilinmeyen

    def free(self, x, y, clear):
        """(x, y) cevresinde clear yaricapli dairede haritada engel yok mu?"""
        if self.grid is None:
            return True
        res, (ox, oy) = self.grid_res, self.grid_origin
        h, w = self.grid.shape
        c, r, k = int((x - ox) / res), int((y - oy) / res), int(math.ceil(clear / res))
        if not (k <= c < w - k and k <= r < h - k):
            return False
        win = self.grid[r - k:r + k + 1, c - k:c + k + 1]
        yy, xx = np.mgrid[-k:k + 1, -k:k + 1]
        return not win[(xx * xx + yy * yy) * res * res <= clear * clear].any()

    def line_free(self, a, b, clear):
        n = max(2, int(dist(a, b) / 0.1) + 1)
        return all(self.free(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, clear)
                   for t in np.linspace(0.0, 1.0, n))

    # ---------------------------------------------------------------- konum
    def update_poses(self):
        for r in self.robots.values():
            try:
                t = self.tf_buf.lookup_transform("map", "%s/base_footprint" % r.name, rospy.Time(0))
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                    tf2_ros.ExtrapolationException):
                continue
            q = t.transform.rotation
            yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
            r.pose = (t.transform.translation.x, t.transform.translation.y, yaw)
            r.stamp = t.header.stamp
            r.zone = self.hospital.zone(r.pose[0], r.pose[1])
            if not r.history or dist(r.history[-1], r.pose) > 0.1:
                r.history.append(r.pose)

    # ------------------------------------------------- diger robotlar -> costmap
    def publish_fleet_clouds(self):
        for r in self.robots.values():
            if r.pose is None:
                continue
            rx, ry, ryaw = r.pose
            c, s = math.cos(-ryaw), math.sin(-ryaw)
            pts = []
            for o in self.robots.values():
                if o is r or o.pose is None or dist(r.pose, o.pose) > MARK_RANGE + 1.0:
                    continue
                ox, oy, oyaw = o.pose
                oc, os_ = math.cos(oyaw), math.sin(oyaw)
                fx, fy = self.fp[:, 0], self.fp[:, 1]
                dx = ox + fx * oc - fy * os_ - rx          # dunya -> gozlemci robot
                dy = oy + fx * os_ + fy * oc - ry
                near = dx * dx + dy * dy <= MARK_RANGE * MARK_RANGE   # tum izler halkanin icinde
                lx, ly = dx[near] * c - dy[near] * s, dx[near] * s + dy[near] * c
                pts.append(np.c_[lx, ly, np.full(lx.size, 0.1)])
            h = Header(stamp=r.stamp, frame_id="%s/base_footprint" % r.name)
            self.ring_msg.header = h
            r.clear_pub.publish(self.ring_msg)
            pts = np.vstack(pts).astype(np.float32).tolist() if pts else []
            r.others_pub.publish(point_cloud2.create_cloud_xyz32(h, pts))

    # ---------------------------------------------------------- tahmin / kacis
    def predict_conflict(self, ta, tb):
        """Iki yol uzerinde ayni hizla (predict_speed) ilerleyen robotlar predict_time
        icinde conflict_dist'ten fazla yaklasiyor mu? Donus: (t, yon_kosinusu) veya None."""
        T = np.arange(0.0, self.predict_time + 1e-6, 0.25)
        s = self.predict_speed * T
        pa, pb = ta.at(s), tb.at(s)
        close = np.nonzero(np.hypot(*(pa - pb).T) < self.conflict_dist)[0]
        if not len(close):
            return None
        k = int(close[0])
        da, db = ta.direction(s[k]), tb.direction(s[k])
        if da is None or db is None:
            return (T[k], 1.0)            # biri yolunun sonunda duruyor: karsi karsiya degil
        return (T[k], float(np.dot(da, db)))

    def dodge_point(self, low, prio, ptrack):
        """Dusuk oncelikli robotun kenara cekilecegi nokta: oncelikli robotun gelecek
        10 m yolundan en az dodge_clear uzak, koridorda, duvara robot_clear payli ve
        dogrudan gidilebilir noktalardan en ucuzu. Maliyet: gidilecek mesafe + yola 1.2 m'den
        yakinsa eksik kalan pay (biraz daha kenara cekilmek tercih edilir) + sol tarafa kucuk
        bir ceza (trafik kurali gibi sag taraf tercih edilir)."""
        lx, ly, lyaw = low.pose
        fut = ptrack.at(np.arange(0.0, min(ptrack.length, 10.0) + 1e-6, 0.2))
        best, best_cost = None, float("inf")
        for r in np.arange(0.4, self.dodge_radius + 1e-6, 0.2):
            if best is not None and best_cost <= r:
                break           # daha uzak halkalarda daha ucuz nokta olamaz
            n = max(8, int(2 * math.pi * r / 0.2))
            for a in np.linspace(0.0, 2 * math.pi, n, endpoint=False):
                cx, cy = lx + r * math.cos(a), ly + r * math.sin(a)
                cost = r + (0.3 if math.sin(a - lyaw) > 0.2 else 0.0)
                if cost >= best_cost:
                    continue
                c = float(np.min(np.hypot(fut[:, 0] - cx, fut[:, 1] - cy)))
                cost += 1.5 * max(0.0, 1.2 - c)
                if cost >= best_cost or c < self.dodge_clear or self.hospital.room_of(cx, cy) \
                        or not self.free(cx, cy, self.robot_clear) \
                        or not self.line_free((lx, ly), (cx, cy), 0.3):
                    continue
                best, best_cost = (cx, cy, lyaw), cost
        return best

    def send_point(self, robot, p):
        msg = PoseStamped()
        msg.header = Header(stamp=rospy.Time.now(), frame_id="map")
        msg.pose.position.x, msg.pose.position.y = p[0], p[1]
        q = quaternion_from_euler(0, 0, p[2])
        o = msg.pose.orientation
        o.x, o.y, o.z, o.w = q
        robot.yield_pub.publish(msg)

    def try_dodge(self, key, a, b, d):
        """Koridorda karsi karsiya gelecek robotlar icin erken karsilasma + kacis.
        Mevcut (veya yeni baslatilan) Encounter'i dondurur."""
        enc = self.encounters.get(key)
        if not self.dodge or (enc is not None and enc.mode is not None):
            return enc
        if d > 2 * self.predict_speed * self.predict_time + 1.0:
            return enc
        retry = self.dodge_retry.get(key)
        if retry is not None and rospy.Time.now() < retry:
            return enc
        ta, tb = a.track(), b.track()
        if ta is None or tb is None:
            return enc
        pc = self.predict_conflict(ta, tb)
        if pc is None or pc[1] > HEAD_ON_COS or pc[0] < 2.0:
            return enc
        new = enc is None
        if new:
            enc = Encounter(*self.priority(a, b))
        prio, low = enc.prio, enc.low
        if low.zone != "koridor":
            return None if new else enc
        p = self.dodge_point(low, prio, ta if prio is a else tb)
        if p is None:
            rospy.logwarn_throttle(5, "%s icin kacis noktasi bulunamadi; bekleme kurallari gecerli"
                                   % low.name)
            self.dodge_retry[key] = rospy.Time.now() + rospy.Duration(2.0)
            return None if new else enc
        enc.mode, enc.dodge_since = "dodge", rospy.Time.now()
        enc.low_path = list(low.path)
        self.encounters[key] = enc
        self.send_point(low, p)
        rospy.loginfo("Tahmin: %s ile %s %.0f s sonra karsilasacak. %s hedefine daha uzak: "
                      "(%.2f, %.2f) noktasina kenara cekiliyor, %s gecene kadar bekleyecek",
                      a.name, b.name, pc[0], low.name, p[0], p[1], prio.name)
        return enc

    def dodge_done(self, enc, d):
        """Oncelikli robot kacan robotu gecti mi?"""
        prio, low = enc.prio, enc.low
        if not prio.active or (rospy.Time.now() - enc.dodge_since).to_sec() > self.dodge_timeout:
            return True
        # 1) Oncelikli robot, kendi hareket yonune gore kacan robotun ilerisine gecti
        heading = (math.cos(prio.pose[2]), math.sin(prio.pose[2]))
        ahead = (prio.pose[0] - low.pose[0]) * heading[0] + (prio.pose[1] - low.pose[1]) * heading[1]
        if ahead > 0.3 and d > 1.0:
            return True
        # 2) Kacan robotun eski yoluna donmesi artik karsi karsiya carpisma dogurmuyor
        pt = prio.track()
        if pt is not None and enc.low_path:
            pc = self.predict_conflict(pt, Track.from_pose(enc.low_path, low.pose))
            if pc is None or pc[1] > HEAD_ON_COS:
                return d > 1.0
        return False

    # ---------------------------------------------------------- guvenlik
    def priority(self, a, b):
        """(oncelikli, yol verecek): hedefine daha yakin olan onceliklidir."""
        ra, rb = a.remaining(), b.remaining()
        if abs(ra - rb) < 0.5:
            return (a, b) if a.name < b.name else (b, a)
        return (a, b) if ra < rb else (b, a)

    def yield_point(self, low, prio):
        """Dusuk oncelikli robot icin cekilme noktasi: kendi gectigi yol (1.5-4 m geri)
        ve 6 m icindeki adlandirilmis noktalar arasindan, oncelikli robota ve onun
        hedefe giden dogrusuna en uzak olani."""
        cands = []
        travelled, prev = 0.0, low.pose
        for p in reversed(low.history):
            travelled += dist(prev, p)
            prev = p
            if 1.5 <= travelled <= 4.0:
                cands.append(p)
        for x, y, yaw in self.points.values():
            if dist((x, y), low.pose) < 6.0:
                cands.append((x, y, yaw))
        pg = prio.goal or prio.pose

        def score(p):
            return min(dist(p, prio.pose), seg_dist(p, prio.pose, pg))
        return max(cands, key=score) if cands else None

    def send_yield(self, low, prio):
        p = self.yield_point(low, prio)
        if p is None:
            return False
        self.send_point(low, p)
        rospy.logwarn("Kilitlenme: %s, %s icin (%.2f, %.2f) noktasina cekiliyor",
                      low.name, prio.name, p[0], p[1])
        return True

    def safety(self):
        now = rospy.Time.now()
        hold = {n: "" for n in self.names}
        slow = {n: False for n in self.names}
        names = sorted(self.names)
        for i, an in enumerate(names):
            for bn in names[i + 1:]:
                a, b = self.robots[an], self.robots[bn]
                if a.pose is None or b.pose is None:
                    continue
                d = dist(a.pose, b.pose)
                self.check_goal_conflict(a, b, hold)
                key = (an, bn)
                if a.active and b.active:
                    enc = self.try_dodge(key, a, b, d)
                else:
                    enc = self.encounters.get(key)
                if enc is None and d < self.slow_dist and a.active and b.active:
                    prio, low = self.priority(a, b)
                    enc = self.encounters[key] = Encounter(prio, low)
                    rospy.loginfo("Karsilasma %s-%s (%.2f m): oncelik %s, %s yol verecek",
                                  an, bn, d, prio.name, low.name)
                if enc is None:
                    continue
                prio, low = enc.prio, enc.low
                if enc.mode == "dodge":
                    if self.dodge_done(enc, d):
                        enc.mode = "done"
                        rospy.loginfo("%s, %s robotunu gecti: %s yoluna devam ediyor",
                                      prio.name, low.name, low.name)
                    else:
                        hold[low.name] = "%s icin kenara cekildi (%.1f m)" % (prio.name, d)
                        continue
                if d > self.slow_dist + 0.3 or not (a.active and b.active):
                    rospy.loginfo("Karsilasma bitti %s-%s (%.2f m)", an, bn, d)
                    del self.encounters[key]
                    continue
                if enc.mode == "done":
                    # Kacis bitti, robotlar birbirini gecti: yakindayken yalnizca yavas gidilir
                    if d < self.slow_dist:
                        slow[low.name] = True
                    continue
                if d < self.stop_dist:
                    enc.holding = True
                elif d > self.release_dist:
                    enc.holding = False
                if enc.holding:
                    hold[low.name] = "%s gecene kadar bekliyor (%.1f m)" % (prio.name, d)
                    if enc.hold_since is None or dist(prio.pose, enc.prio_ref) > 0.3:
                        enc.hold_since, enc.prio_ref = now, prio.pose
                    elif (now - enc.hold_since).to_sec() > self.deadlock_time:
                        if not enc.yielded and self.send_yield(low, prio):
                            enc.yielded = True
                        else:
                            rospy.logwarn("Kilitlenme cozulemedi: roller degisiyor (%s oncelikli)",
                                          low.name)
                            enc.prio, enc.low = low, prio
                            enc.yielded = False
                        enc.hold_since = None
                elif d < self.slow_dist:
                    slow[low.name] = True
                    enc.hold_since = None

        # Guvenlik agi: iki robot ayni anda bekletilmez (karsilikli bekleme kilitlenmesi).
        # Ikisi de bekletiliyorsa oncelikli olanin (hedefe yakin olan) beklemesi kaldirilir.
        for i, an in enumerate(names):
            for bn in names[i + 1:]:
                a, b = self.robots[an], self.robots[bn]
                if hold[an] and hold[bn] and a.pose and b.pose:
                    prio, _ = self.priority(a, b)
                    hold[prio.name] = ""

        for n, r in self.robots.items():
            new_hold = bool(hold[n])
            changed = new_hold != r.hold
            if changed:
                rospy.loginfo("%s: %s", n, ("BEKLE - " + hold[n]) if new_hold else "DEVAM")
            r.hold, r.reason = new_hold, hold[n]
            if changed or self.tick % 5 == 0:
                r.hold_pub.publish(Bool(r.hold))
            r.slow = slow[n] and not new_hold
            if r.slow:
                v = min(self.slow_speed, self.room_speed)
            elif r.zone in ("oda", "kapi"):
                v = self.room_speed
            else:
                v = self.normal_speed
            self.set_speed(r, v)

    def check_goal_conflict(self, a, b, hold):
        """Hedef cakismasi:
        * Bir robotun hedefinde (goal_conflict_dist icinde) gorevdeki diger robot duruyorsa,
          hedef bosalana kadar bekler. Aksi halde global planlayici dolu hedefe yol bulamaz
          ve hedef ABORTED olur.
        * Iki robotun hedefi ayniysa hedefe yakin olan once girer, digeri hedefe 3 m kala bekler."""
        for x, y in ((a, b), (b, a)):
            # Yer degistirme (y de x'in bulundugu yere gidiyor) bu kurala girmez;
            # gecisi karsilasma kurallari yonetir, aksi halde ikisi de birbirini bekler.
            swap = y.goal is not None and dist(y.goal, x.pose) < self.goal_conflict
            if x.goal and y.active and not swap and dist(x.goal, y.pose) < self.goal_conflict \
                    and not hold[x.name]:
                hold[x.name] = "hedef (%s) dolu: %s orada" % (x.task.get("goal_name"), y.name)
        ga, gb = a.goal, b.goal
        if not (ga and gb and dist(ga, gb) < self.goal_conflict):
            return
        first, second = (a, b) if a.remaining() <= b.remaining() else (b, a)
        if second.remaining() < 3.0 and not hold[second.name]:
            hold[second.name] = "hedef (%s) %s tarafindan kullaniliyor" % (
                second.task.get("goal_name"), first.name)

    def set_speed(self, r, v):
        """DWA hiz sinirini ayarlar (yalnizca degistiginde)."""
        if r.speed is not None and abs(r.speed - v) < 1e-3:
            return
        if r.pose is None or (r.speed_retry is not None and rospy.Time.now() < r.speed_retry):
            return      # robot (AMCL/move_base) henuz hazir degil
        try:
            if r.dyn is None:
                r.dyn = dynamic_reconfigure.client.Client(
                    "/%s/move_base/DWAPlannerROS" % r.name, timeout=2.0)
            r.dyn.update_configuration({"max_vel_x": v, "max_vel_trans": v})
            r.speed, r.speed_retry = v, None
            rospy.loginfo("%s: hiz siniri %.2f m/s (%s)", r.name, v,
                          "yavasla" if r.slow else r.zone)
        except Exception as e:  # sunucu henuz hazir degilse 5 s sonra tekrar dener
            r.speed_retry = rospy.Time.now() + rospy.Duration(5.0)
            rospy.logwarn_throttle(10, "%s hiz ayari yapilamadi: %s" % (r.name, e))

    # ---------------------------------------------------------- gorev dagitimi
    def _task_request_cb(self, msg):
        names = msg.data.split()
        robot, now = None, False
        if names and names[0] in self.robots:
            robot, names = names[0], names[1:]
            if names and names[0] == "--simdi":     # mevcut gorevi iptal edip hemen basla
                now, names = True, names[1:]
        bad = [n for n in names if n not in self.points]
        if not names or bad:
            rospy.logerr("Gecersiz gorev '%s' (bilinmeyen: %s). Tanimli noktalar: %s",
                         msg.data, ", ".join(bad), ", ".join(self.points))
            self.events_pub.publish(String(json.dumps(
                {"event": "rejected", "robot": robot, "task": names, "bad": bad})))
            return
        if now:
            self.cancel_robot(robot)
        with self.qlock:
            self.queue.append((robot, names))
        rospy.loginfo("Gorev kuyruga alindi: %s%s", " -> ".join(names),
                      (" (%s)" % robot) if robot else "")
        self.events_pub.publish(String(json.dumps(
            {"event": "queued", "robot": robot, "task": names})))

    SPEED_RANGE = (0.05, 0.80)    # m/s: panelden ayarlanabilen aralik

    def _speed_cb(self, msg):
        try:
            data = json.loads(msg.data)
            lo, hi = self.SPEED_RANGE
            corridor = min(hi, max(lo, float(data.get("koridor", self.normal_speed))))
            room = min(hi, max(lo, float(data.get("oda", self.room_speed))))
        except (ValueError, TypeError, AttributeError) as e:
            rospy.logerr("Gecersiz hiz ayari '%s': %s", msg.data, e)
            return
        self.normal_speed, self.room_speed = corridor, room
        # Kacis tahmini koridor hizina gore (iki robot da ~bu hizla gidiyor kabul edilir)
        self.predict_speed = 0.875 * corridor
        rospy.loginfo("Hiz sinirlari: koridor %.2f m/s, oda/kapi %.2f m/s", corridor, room)
        self.events_pub.publish(String(json.dumps(
            {"event": "speed", "koridor": corridor, "oda": room})))

    def _cancel_cb(self, msg):
        target = msg.data.strip()
        names = self.names if target in ("all", "hepsi") else [target]
        for n in names:
            if n not in self.robots:
                rospy.logerr("Iptal: bilinmeyen robot '%s'", n)
                continue
            self.cancel_robot(n)

    def cancel_robot(self, n):
        """Robotun aktif gorevini ve kuyrukta ona ayrilmis gorevleri iptal eder."""
        with self.qlock:
            kept = [t for t in self.queue if t[0] != n]
            dropped = len(self.queue) - len(kept)
            self.queue = collections.deque(kept)
        if self.agents[n].cancel():
            pass                    # gorevi koordinator yurutuyordu: dogrudan iptal edildi
        elif self.robots[n].active:
            # Gorev baska bir surecte (hastane_gorev.py): konu uzerinden iptal. Koordinatorun
            # kendi gorevine topic ile iptal gonderilmez; gecikmeli mesaj yeni gorevi iptal edebilir.
            self.robots[n].cancel_pub.publish(Bool(True))
        rospy.logwarn("%s: gorev iptal edildi (%d kuyruktaki gorev silindi)", n, dropped)
        self.events_pub.publish(String(json.dumps(
            {"event": "cancel", "robot": n, "dropped": dropped})))

    def dispatch(self):
        with self.qlock:
            if not self.queue:
                return
            idle = {r.name: r for r in self.robots.values()
                    if r.state == IDLE and r.pose is not None and r.name not in self.busy}
            if not idle:
                return
            for i, (want, task) in enumerate(self.queue):
                if want is not None:
                    robot = idle.get(want)
                else:
                    start = self.points[task[0]]
                    robot = min(idle.values(), key=lambda r: dist(r.pose, start))
                if robot is not None:
                    del self.queue[i]
                    break
            else:
                return
        start = self.points[task[0]]
        self.busy.add(robot.name)
        rospy.loginfo("Gorev %s -> %s robotuna atandi (baslangica %.1f m)",
                      " -> ".join(task), robot.name, dist(robot.pose, start))
        self.events_pub.publish(String(json.dumps(
            {"event": "assigned", "robot": robot.name, "task": task})))
        threading.Thread(target=self._run_task, args=(robot.name, task)).start()

    def _run_task(self, name, task):
        agent = self.agents[name]
        ok = False
        try:
            ok = agent.run([(n,) + tuple(self.points[n]) for n in task])
        finally:
            self.busy.discard(name)
        ev = "done" if ok else ("cancelled" if agent.cancelled else "failed")
        self.events_pub.publish(String(json.dumps({"event": ev, "robot": name, "task": task})))

    # ---------------------------------------------------------- durum
    def publish_status(self):
        robots = []
        for r in self.robots.values():
            st = {"robot": r.name, "state": WAITING if r.hold and r.active else r.state,
                  "x": round(r.pose[0], 2) if r.pose else None,
                  "y": round(r.pose[1], 2) if r.pose else None,
                  "yaw": round(r.pose[2], 2) if r.pose else None,
                  "zone": r.zone,
                  "room": self.hospital.room_of(r.pose[0], r.pose[1]) if r.pose else None,
                  "goal_name": r.task.get("goal_name") if r.active else None,
                  "leg": r.task.get("leg") if r.active else None,
                  "goal": r.goal, "hold": r.hold, "slow": r.slow, "speed": r.speed,
                  "reason": r.reason}
            r.status_pub.publish(String(json.dumps(st)))
            robots.append(st)
        with self.qlock:
            queue = [{"robot": rb, "task": list(t)} for rb, t in self.queue]
        self.status_pub.publish(String(json.dumps(
            {"stamp": rospy.Time.now().to_sec(), "robots": robots, "queue": queue,
             "limits": {"koridor": self.normal_speed, "oda": self.room_speed}})))

    def spin(self):
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            self.update_poses()
            self.publish_fleet_clouds()
            self.safety()
            self.dispatch()
            if self.tick % 5 == 0:
                self.publish_status()
            self.tick += 1
            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("fleet_coordinator")
    wait_for_clock()
    try:
        FleetCoordinator().spin()
    except rospy.ROSInterruptException:
        pass  # Ctrl+C / roslaunch kapanisi
