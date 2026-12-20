# -*- coding: utf-8 -*-
"""MediNav filo ortak kodu: hedef noktalari ve robot gorev yurutucusu (RobotAgent).

Topic sozlesmesi (her robot icin, <r> = robot1 | robot2):
  /<r>/move_base           (action)  RobotAgent -> move_base
  /<r>/fleet/task          (String)  RobotAgent -> koordinator: gorev durumu (JSON)
  /<r>/fleet/hold          (Bool)    koordinator -> RobotAgent: True ise dur ve bekle
  /<r>/fleet/yield         (PoseStamped) koordinator -> RobotAgent: kilitlenmede veya
                                      koridorda kacista bu noktaya cekilip yol ac
  /<r>/fleet/cancel        (Bool)    koordinator / kontrol paneli -> RobotAgent: gorevi iptal et
  /<r>/fleet/status        (String)  koordinator: konum + durum + hedef (JSON)
  /fleet/status            (String)  koordinator: tum filo (JSON)

Durumlar: IDLE, MOVING, WAITING, ARRIVED, FAILED

Oda / koridor mantigi (Hospital.route): hedef ile robot farkli bolgelerdeyse gorev,
kapi ortalama ara noktalarina bolunur:
  odadan cikis : kapinin 1 m icinde DUR + kapiya don (ortalanma) -> kapidan gec (koridor ekseni)
  odaya giris  : kapi onundeki koridor ekseninde DUR + kapiya don -> kapidan gec -> hedef
Boylece robot kapiya acili yaklasip kasaya takilmaz.
"""
import io
import json
import math
import os
import threading

import actionlib
import rospkg
import rospy
import tf2_ros
import yaml
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist, Vector3
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.srv import GetPlan
from std_msgs.msg import Bool, String
from std_srvs.srv import Empty
from tf.transformations import euler_from_quaternion, quaternion_from_euler

IDLE, MOVING, WAITING, ARRIVED, FAILED = "IDLE", "MOVING", "WAITING", "ARRIVED", "FAILED"


def _load_yaml():
    path = os.path.join(rospkg.RosPack().get_path("medinav_gazebo"),
                        "config", "hospital_locations.yaml")
    with io.open(path, encoding="utf-8") as f:
        return yaml.safe_load(f)


def load_locations():
    """hospital_locations.yaml -> (frame_id, {isim: (x, y, yaw)})"""
    data = _load_yaml()
    points = {name: (p["x"], p["y"], p["yaw"]) for name, p in data["locations"].items()}
    return data.get("frame_id", "map"), points


# Ara nokta turleri
STOP = "stop"      # noktada dur ve yonu tam ayarla (kapi ortalama, son hedef)
PASS = "pass"      # noktanin yakinindan gecince durmadan siradakine gec


class Hospital(object):
    """Odalar, kapilar ve Turkce adlar (hospital_locations.yaml: locations + rooms)."""

    DOOR_ZONE = 1.3     # kapi ortasina bu mesafede robot 'kapi' bolgesinde sayilir

    def __init__(self, data=None):
        data = data or _load_yaml()
        self.frame = data.get("frame_id", "map")
        locs = data["locations"]
        self.points = {k: (p["x"], p["y"], p["yaw"]) for k, p in locs.items()}
        self.names = {k: p.get("name", k) for k, p in locs.items()}
        self.rooms = {}
        for key, r in (data.get("rooms") or {}).items():
            doors = [dict(center=tuple(d["center"]), inside=tuple(d["inside"]),
                          outside=tuple(d["outside"])) for d in (r.get("doors") or [])]
            self.rooms[key] = dict(rect=tuple(r["rect"]), doors=doors)

    def name(self, key):
        return self.names.get(key, key)

    def room_of(self, x, y):
        """(x, y) hangi odada? Koridordaysa None."""
        for key, r in self.rooms.items():
            x0, x1, y0, y1 = r["rect"]
            if x0 < x < x1 and y0 < y < y1:
                return key
        return None

    def zone(self, x, y):
        """'kapi' | 'oda' | 'koridor' (hiz siniri ve kacis karari icin)"""
        for r in self.rooms.values():
            for d in r["doors"]:
                if math.hypot(x - d["center"][0], y - d["center"][1]) < self.DOOR_ZONE:
                    return "kapi"
        return "oda" if self.room_of(x, y) else "koridor"

    def route(self, pose, name, x, y, yaw):
        """Robot pozundan hedefe ara noktalar: [(ad, x, y, yaw, STOP|PASS), ...].
        Son eleman her zaman hedefin kendisidir."""
        px, py, pyaw = pose
        src, dst = self.room_of(px, py), self.room_of(x, y)
        goal = (name, x, y, yaw, STOP)
        if src == dst:
            return [goal]
        legs = []
        ref = (x, y)
        dst_doors = self.rooms[dst]["doors"] if dst else []
        if dst_doors:   # cikis kapisi secilirken giris kapisinin disi referans alinir
            ref = min((d["outside"] for d in dst_doors), key=lambda o: _d((px, py), o))
        src_doors = self.rooms[src]["doors"] if src else []
        if src_doors:
            d = min(src_doors, key=lambda d: _d((px, py), d["inside"]) + _d(d["outside"], ref))
            (ix, iy), (ox, oy) = d["inside"], d["outside"]
            out_yaw = math.atan2(oy - iy, ox - ix)
            # Robot zaten kapi agzinda ve disari donukse geri gidip ortalanmaz
            at_door = _d((px, py), d["center"]) < 1.2 and abs(_ang(out_yaw - pyaw)) < math.radians(35)
            if not at_door:
                legs.append(("%s kapısı (ortalanma)" % self.name(src), ix, iy, out_yaw, STOP))
            legs.append(("%s kapısı (çıkış)" % self.name(src), ox, oy, out_yaw, PASS))
            px, py = ox, oy
        if dst_doors:
            d = min(dst_doors, key=lambda d: _d((px, py), d["outside"]) + _d(d["inside"], (x, y)))
            (ix, iy), (ox, oy) = d["inside"], d["outside"]
            in_yaw = math.atan2(iy - oy, ix - ox)
            legs.append(("%s kapısı (ortalanma)" % self.name(dst), ox, oy, in_yaw, STOP))
            legs.append(("%s kapısı (giriş)" % self.name(dst), ix, iy, in_yaw, PASS))
        return legs + [goal]


def _d(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _ang(a):
    return math.atan2(math.sin(a), math.cos(a))


def wait_for_clock():
    """use_sim_time ile /clock gelene kadar zaman 0 okunur; o anda hesaplanan zaman
    asimlari saat atlayinca hemen dolmus sayilir. Saat gelene kadar bekle."""
    while not rospy.is_shutdown() and rospy.Time.now().is_zero():
        rospy.rostime.wallsleep(0.05)


class RobotAgent(object):
    """Tek robotun gorevini (sirali hedefler) yurutur.

    * Her hedef, oda / koridor mantigina gore ara noktalara bolunur (Hospital.route):
      odadan cikarken once kapinin icinde ortalanir, odaya girerken kapinin onunde ortalanir.
    * move_base hedefi ABORTED / zaman asimi olursa costmap'leri temizleyip
      `retries` kez yeniden dener; her denemeyi loglar. Kapi ara noktasi basarisiz olursa
      atlanir ve dogrudan siradaki noktaya gidilir; yalnizca son hedef gorevi bitirir.
    * Koordinator hold=True gonderirse hedefi iptal eder, WAITING'e gecer ve
      hold kalkinca ayni hedefi yeniden gonderir (bu bekleme deneme sayilmaz).
    * Kilitlenmede / koridorda kacista koordinatorun verdigi yield noktasina cekilir.
    * /<r>/fleet/cancel gelirse gorevi iptal eder (kontrol paneli 'Iptal' dugmesi).
    """

    PASS_RADIUS = 0.45      # PASS ara noktasina bu kadar yaklasinca siradakine gecilir
    YIELD_TIMEOUT = 60.0    # cekilme / kacis noktasina gitme zaman asimi (s)

    def __init__(self, robot, frame="map", retries=2, timeout=300.0, tf_buffer=None,
                 hospital=None):
        self.robot = robot
        self.frame = frame
        self.retries = retries
        self.timeout = timeout
        self.state = IDLE
        self.goal_name = None
        self.goal = None
        self.leg_name = None
        self.cancelled = False
        self._hold = False
        self._yield = None
        self._cancel = False
        self._lock = threading.Lock()
        try:
            self.hospital = hospital or Hospital()
        except Exception as e:  # eski yaml (rooms yok) veya okuma hatasi: kapi mantigi kapali
            rospy.logwarn("[%s] oda bilgisi okunamadi, kapi ortalama kapali: %s", robot, e)
            self.hospital = None

        self.client = actionlib.SimpleActionClient("/%s/move_base" % robot, MoveBaseAction)
        self._task_pub = rospy.Publisher("/%s/fleet/task" % robot, String, queue_size=1)
        rospy.Subscriber("/%s/fleet/hold" % robot, Bool, self._hold_cb)
        rospy.Subscriber("/%s/fleet/yield" % robot, PoseStamped, self._yield_cb)
        rospy.Subscriber("/%s/fleet/cancel" % robot, Bool, self._cancel_cb)
        self._clear = rospy.ServiceProxy("/%s/move_base/clear_costmaps" % robot, Empty)
        self._make_plan = rospy.ServiceProxy("/%s/move_base/make_plan" % robot, GetPlan)
        self._cmd_pub = rospy.Publisher("/%s/cmd_vel" % robot, Twist, queue_size=1)
        # Ayni surecteki agent'lar tek bir TF dinleyicisini paylasir (her dinleyici
        # /tf akisini ayri ayri isler; koordinatorde 3 dinleyici %24 CPU harciyordu)
        if tf_buffer is None:
            tf_buffer = tf2_ros.Buffer(rospy.Duration(5.0))
            self._tf_lis = tf2_ros.TransformListener(tf_buffer)
        self._tf_buf = tf_buffer
        self._active = False
        rospy.Timer(rospy.Duration(0.5), lambda _: self._publish())

    # ------------------------------------------------------------------ durum
    def _hold_cb(self, msg):
        self._hold = msg.data

    def _yield_cb(self, msg):
        with self._lock:
            self._yield = (rospy.Time.now(), msg)

    def _cancel_cb(self, msg):
        if msg.data and self._active:
            rospy.logwarn("[%s] gorev iptal istendi.", self.robot)
            self._cancel = True

    def cancel(self):
        """Gorev suruyorsa iptal eder; iptal edilecek gorev varsa True."""
        if self._active:
            self._cancel = True
            return True
        return False

    def _set(self, state):
        if state != self.state:
            rospy.loginfo("[%s] %s -> %s (hedef: %s)", self.robot, self.state, state, self.goal_name)
        self.state = state
        self._publish()

    def _publish(self):
        # Yalnizca gorev surerken yayinlanir (bitiste run() bir kez IDLE gonderir);
        # ayni robota bagli bos (gorevsiz) RobotAgent'lar koordinatorun durumunu bozmaz.
        if self._active:
            self._send()

    def _send(self):
        self._task_pub.publish(String(json.dumps({
            "robot": self.robot, "state": self.state, "goal_name": self.goal_name,
            "goal": list(self.goal[:2]) if self.goal else None, "leg": self.leg_name})))

    def wait_for_server(self, timeout=15.0):
        return self.client.wait_for_server(rospy.Duration(timeout))

    # ------------------------------------------------------------------ hareket
    def _make_goal(self, x, y, yaw):
        g = MoveBaseGoal()
        g.target_pose.header.frame_id = self.frame
        g.target_pose.header.stamp = rospy.Time.now()
        g.target_pose.pose.position.x = x
        g.target_pose.pose.position.y = y
        q = quaternion_from_euler(0, 0, yaw)
        o = g.target_pose.pose.orientation
        o.x, o.y, o.z, o.w = q
        return g

    def _pose(self):
        t = self._tf_buf.lookup_transform(self.frame, "%s/base_footprint" % self.robot,
                                          rospy.Time(0), rospy.Duration(1.0))
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                euler_from_quaternion([q.x, q.y, q.z, q.w])[2])

    def _goal_active(self):
        return self.client.gh is not None and self.client.get_state() in (
            GoalStatus.PENDING, GoalStatus.ACTIVE)

    def _align(self, x, y, yaw, interruptible=True, max_err=math.radians(45),
               done_err=math.radians(15)):
        """Yol robotun yonunden 45 dereceden fazla saparsa once yolun ilk metresinin
        yonune yavasca doner. Neden: yol arkada kalinca DWA'da sag/sol donus esit puan
        alir ve robot yerinde titrer; buyuk aci farkinda dar kapilarda (Hasta Odasi 1)
        donerken kasaya yaklasip salinim nedeniyle iptal olur.
        Yalnizca gerekli aci kadar; interruptible ise hold / iptal gelince durur.
        Onceki PASS ara noktasinin hedefi hala aktifse robot zaten yolda ilerliyordur:
        move_base aktifken make_plan servisi hata verir (ERROR logu), bu yuzden atlanir."""
        if self._goal_active():
            return
        try:
            px, py, pyaw = self._pose()
            start = PoseStamped()
            start.header.frame_id = self.frame
            start.pose.position.x, start.pose.position.y = px, py
            start.pose.orientation.w = 1.0
            plan = self._make_plan(start, self._make_goal(x, y, yaw).target_pose, 0.1).plan.poses
        except (tf2_ros.TransformException, rospy.ServiceException) as e:
            rospy.logwarn("[%s] on donus atlandi: %s", self.robot, e)
            return
        ahead = [p.pose.position for p in plan
                 if math.hypot(p.pose.position.x - px, p.pose.position.y - py) > 0.8]
        if not ahead:
            return
        bearing = math.atan2(ahead[0].y - py, ahead[0].x - px)

        def err():
            d = bearing - self._pose()[2]
            return math.atan2(math.sin(d), math.cos(d))
        e = err()
        if abs(e) < max_err:
            return
        if self._goal_active():
            self.client.cancel_goal()
            self.client.wait_for_result(rospy.Duration(1.0))
        rospy.loginfo("[%s] yol arkada (%.0f derece): once yola donuluyor", self.robot, math.degrees(e))
        w, rate, t0 = 0.0, rospy.Rate(20), rospy.Time.now()
        while not rospy.is_shutdown() and abs(e) > done_err and not self._cancel \
                and not (interruptible and self._hold) and (rospy.Time.now() - t0).to_sec() < 15.0:
            target = math.copysign(min(0.8, 0.15 + abs(e)), e)     # sona yaklasirken yavasla
            w += max(-0.05, min(0.05, target - w))                  # 1.0 rad/s^2 ivme siniri
            self._cmd_pub.publish(Twist(angular=Vector3(0.0, 0.0, w)))
            rate.sleep()
            e = err()
        self._cmd_pub.publish(Twist())

    def _stop_goal(self):
        self.client.cancel_goal()
        self.client.wait_for_result(rospy.Duration(2.0))

    def _drive(self, x, y, yaw, interruptible=True, pass_radius=None, timeout=None):
        """Hedefe surer. pass_radius verilirse noktaya o kadar yaklasinca hedef iptal
        edilmeden 'ok' doner (siradaki ara nokta onu devralir).
        Donus: 'ok' | 'hold' | 'failed' | 'timeout' | 'preempted' | 'cancelled'"""
        self._align(x, y, yaw, interruptible)
        if self._cancel or (interruptible and self._hold):
            if self._goal_active():     # onceki PASS ara noktasinin hedefi hala surebilir
                self._stop_goal()
            return "cancelled" if self._cancel else "hold"
        self.client.send_goal(self._make_goal(x, y, yaw))
        t0 = rospy.Time.now()
        timeout = timeout or self.timeout
        while not rospy.is_shutdown():
            if self.client.wait_for_result(rospy.Duration(0.2)):
                break
            if self._cancel:
                self._stop_goal()
                return "cancelled"
            if interruptible and self._hold:
                self._stop_goal()
                return "hold"
            if pass_radius:
                try:
                    px, py, _ = self._pose()
                    if math.hypot(px - x, py - y) < pass_radius:
                        return "ok"
                except tf2_ros.TransformException:
                    pass
            if (rospy.Time.now() - t0).to_sec() > timeout:
                self._stop_goal()
                return "timeout"
        st = self.client.get_state()
        if st == GoalStatus.SUCCEEDED:
            return "ok"
        if st in (GoalStatus.PREEMPTED, GoalStatus.RECALLED):
            return "cancelled" if self._cancel else "preempted"
        return "failed"

    def _wait_while_hold(self):
        """hold kalkana kadar bekler; bu sirada yield istenirse o noktaya cekilir."""
        if self._goal_active():
            self._stop_goal()
        self._set(WAITING)
        while not rospy.is_shutdown() and self._hold and not self._cancel:
            with self._lock:
                y, self._yield = self._yield, None
            # Eski (5 s'den once gelmis) cekilme istegi uygulanmaz
            if y is not None and (rospy.Time.now() - y[0]).to_sec() < 5.0:
                p = y[1].pose.position
                q = y[1].pose.orientation
                yaw = 2.0 * math.atan2(q.z, q.w)
                rospy.logwarn("[%s] (%.2f, %.2f) noktasina cekilip yol aciliyor",
                              self.robot, p.x, p.y)
                self._drive(p.x, p.y, yaw, interruptible=False, timeout=self.YIELD_TIMEOUT)
            rospy.sleep(0.2)

    def _leg(self, name, x, y, yaw, mode, final):
        """Tek ara nokta / hedef: hold/yield'e uyar, basarisizlikta kontrollu yeniden dener.
        Donus: 'ok' | 'failed' | 'cancelled'"""
        self.leg_name = None if final else name
        attempt = 0
        while not rospy.is_shutdown():
            if self._cancel:
                return "cancelled"
            if self._hold:
                self._wait_while_hold()
                continue
            self._set(MOVING)
            rospy.loginfo("[%s] %s gonderildi: %s (x=%.2f y=%.2f yaw=%.2f)", self.robot,
                          "hedef" if final else "ara nokta", name, x, y, yaw)
            res = self._drive(x, y, yaw, pass_radius=self.PASS_RADIUS if mode == PASS else None)
            if res in ("ok", "cancelled"):
                return res
            if res == "hold":
                continue
            if res == "preempted":
                rospy.logwarn("[%s] hedef baska bir istemci tarafindan iptal edildi: %s",
                              self.robot, name)
                return "failed"
            attempt += 1
            rospy.logwarn("[%s] %s noktasina ulasilamadi (%s), deneme %d/%d", self.robot, name,
                          res, attempt, self.retries + 1)
            if attempt > self.retries:
                return "failed"
            try:
                self._clear()
            except rospy.ServiceException as e:
                rospy.logwarn("[%s] costmap temizlenemedi: %s", self.robot, e)
            rospy.sleep(2.0)
        return "failed"

    def go(self, name, x, y, yaw):
        """Tek hedef: oda/koridor ara noktalariyla birlikte. Basariliysa True."""
        self.goal_name, self.goal = name, (x, y, yaw)
        legs = [(name, x, y, yaw, STOP)]
        if self.hospital is not None:
            try:
                legs = self.hospital.route(self._pose(), name, x, y, yaw)
            except tf2_ros.TransformException as e:
                rospy.logwarn("[%s] konum alinamadi, kapi ara noktalari atlandi: %s", self.robot, e)
        if len(legs) > 1:
            rospy.loginfo("[%s] rota: %s", self.robot, " -> ".join(l[0] for l in legs))
        for i, (lname, lx, ly, lyaw, mode) in enumerate(legs):
            final = i == len(legs) - 1
            res = self._leg(lname, lx, ly, lyaw, mode, final)
            if res == "cancelled":
                self.cancelled = True
                if self._goal_active():
                    self._stop_goal()
                self._set(FAILED)
                rospy.logwarn("[%s] gorev iptal edildi.", self.robot)
                return False
            if res == "failed":
                if final:
                    self._set(FAILED)
                    return False
                rospy.logwarn("[%s] ara nokta atlandi: %s", self.robot, lname)
        self.leg_name = None
        self._set(ARRIVED)
        rospy.loginfo("[%s] hedefe ulasildi: %s", self.robot, name)
        return True

    def run(self, targets):
        """targets: [(isim, x, y, yaw), ...] -> hepsi basariliysa True"""
        self._cancel = False
        self.cancelled = False
        self._active = True
        try:
            for name, x, y, yaw in targets:
                if not self.go(name, x, y, yaw):
                    rospy.logerr("[%s] gorev yarida kesildi (%s).", self.robot, name)
                    return False
            rospy.loginfo("[%s] tum hedefler tamamlandi.", self.robot)
            return True
        finally:
            self._active = False
            self._cancel = False
            self.leg_name = None
            self.state = IDLE
            self._send()
