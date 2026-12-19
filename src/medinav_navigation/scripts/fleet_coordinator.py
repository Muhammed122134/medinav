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
Dinler:
  /<r>/fleet/task          (String, JSON)  RobotAgent gorev durumu (hastane_gorev.py veya dagitici)
  /fleet/task_request      (String)        yeni gorev: "baslangic_noktasi hedef_noktasi [...]"

Kurallar (robot cifti icin):
  * Mesafe < slow_dist (2.5 m) ve ikisi de gorevdeyse karsilasma baslar; oncelik o anda
    hedefine (kus ucusu) daha yakin olan robota verilir (esitlikte robot1) ve karsilasma
    bitene kadar degismez.
  * Dusuk oncelikli robot: slow_dist icinde yavaslar (max_vel_x -> slow_speed),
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
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Header, String
from tf.transformations import euler_from_quaternion, quaternion_from_euler

from medinav_navigation.fleet import (IDLE, MOVING, WAITING, RobotAgent, load_locations,
                                      wait_for_clock)

# Robot ayak izi (base_footprint cercevesi) + konum belirsizligi icin pay
FOOTPRINT = (-0.30, 0.20, -0.21, 0.21)   # x_min, x_max, y_min, y_max
FOOTPRINT_MARGIN = 0.05
MARK_RANGE = 8.0       # diger robotlarin bu mesafedeki ayak izi noktalari costmap'e islenir
CLEAR_RADIUS = 8.05    # temizleme halkasi (MARK_RANGE'den buyuk: eski izler kalmaz)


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


class RobotView(object):
    """Koordinatorun bir robot hakkinda bildikleri."""

    def __init__(self, name):
        self.name = name
        self.pose = None          # (x, y, yaw) map cercevesinde
        self.stamp = None
        self.task = None          # RobotAgent'tan gelen son JSON
        self.task_time = None
        self.hold = False
        self.slow = False
        self.reason = ""
        self.history = collections.deque(maxlen=400)
        self.dyn = None
        latch = dict(queue_size=1, latch=True)
        self.hold_pub = rospy.Publisher("/%s/fleet/hold" % name, Bool, **latch)
        self.yield_pub = rospy.Publisher("/%s/fleet/yield" % name, PoseStamped, queue_size=1)
        self.status_pub = rospy.Publisher("/%s/fleet/status" % name, String, queue_size=1)
        self.others_pub = rospy.Publisher("/%s/fleet/others" % name, PointCloud2, queue_size=1)
        self.clear_pub = rospy.Publisher("/%s/fleet/clear" % name, PointCloud2, queue_size=1)
        rospy.Subscriber("/%s/fleet/task" % name, String, self._task_cb)
        self.hold_pub.publish(Bool(False))

    def _task_cb(self, msg):
        self.task = json.loads(msg.data)
        self.task_time = rospy.Time.now()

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

    def remaining(self):
        g = self.goal
        return dist(self.pose, g) if (g and self.pose) else float("inf")


class Encounter(object):
    def __init__(self, prio, low):
        self.prio, self.low = prio, low
        self.holding = False
        self.hold_since = None
        self.prio_ref = None
        self.yielded = False


class FleetCoordinator(object):
    def __init__(self):
        self.names = rospy.get_param("~robots", ["robot1", "robot2"])
        self.slow_dist = rospy.get_param("~slow_dist", 2.5)
        self.stop_dist = rospy.get_param("~stop_dist", 1.5)
        self.release_dist = rospy.get_param("~release_dist", 2.0)
        self.slow_speed = rospy.get_param("~slow_speed", 0.08)
        self.normal_speed = rospy.get_param("~normal_speed", 0.22)
        self.deadlock_time = rospy.get_param("~deadlock_time", 15.0)
        self.goal_conflict = rospy.get_param("~goal_conflict_dist", 1.0)

        self.frame, self.points = load_locations()
        self.robots = {n: RobotView(n) for n in self.names}
        self.encounters = {}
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
        self.agents = {n: RobotAgent(n, self.frame, tf_buffer=self.tf_buf) for n in self.names}
        self.busy = set()
        self.queue = collections.deque()
        rospy.Subscriber("/fleet/task_request", String, self._task_request_cb)
        self.tick = 0
        rospy.loginfo("Filo koordinatoru basladi: %s", ", ".join(self.names))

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

    # ---------------------------------------------------------- guvenlik
    def priority(self, a, b):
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
        msg = PoseStamped()
        msg.header = Header(stamp=rospy.Time.now(), frame_id="map")
        msg.pose.position.x, msg.pose.position.y = p[0], p[1]
        q = quaternion_from_euler(0, 0, p[2])
        o = msg.pose.orientation
        o.x, o.y, o.z, o.w = q
        low.yield_pub.publish(msg)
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
                enc = self.encounters.get(key)
                if enc is None and d < self.slow_dist and a.active and b.active:
                    prio, low = self.priority(a, b)
                    enc = self.encounters[key] = Encounter(prio, low)
                    rospy.loginfo("Karsilasma %s-%s (%.2f m): oncelik %s, %s yol verecek",
                                  an, bn, d, prio.name, low.name)
                if enc is None:
                    continue
                if d > self.slow_dist + 0.3 or not (a.active and b.active):
                    rospy.loginfo("Karsilasma bitti %s-%s (%.2f m)", an, bn, d)
                    del self.encounters[key]
                    continue
                prio, low = enc.prio, enc.low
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
            self.set_slow(r, slow[n] and not new_hold)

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

    def set_slow(self, r, slow):
        if slow == r.slow:
            return
        try:
            if r.dyn is None:
                r.dyn = dynamic_reconfigure.client.Client(
                    "/%s/move_base/DWAPlannerROS" % r.name, timeout=2.0)
            v = self.slow_speed if slow else self.normal_speed
            r.dyn.update_configuration({"max_vel_x": v, "max_vel_trans": v})
            r.slow = slow
            rospy.loginfo("%s: hiz siniri %.2f m/s", r.name, v)
        except Exception as e:  # sunucu henuz hazir degilse sonraki turda tekrar dener
            rospy.logwarn_throttle(10, "%s hiz ayari yapilamadi: %s" % (r.name, e))

    # ---------------------------------------------------------- gorev dagitimi
    def _task_request_cb(self, msg):
        names = msg.data.split()
        bad = [n for n in names if n not in self.points]
        if not names or bad:
            rospy.logerr("Gecersiz gorev '%s' (bilinmeyen: %s). Tanimli noktalar: %s",
                         msg.data, ", ".join(bad), ", ".join(self.points))
            return
        self.queue.append(names)
        rospy.loginfo("Gorev kuyruga alindi: %s", " -> ".join(names))

    def dispatch(self):
        if not self.queue:
            return
        task = self.queue[0]
        start = self.points[task[0]]
        idle = [r for r in self.robots.values()
                if r.state == IDLE and r.pose is not None and r.name not in self.busy]
        if not idle:
            return
        robot = min(idle, key=lambda r: dist(r.pose, start))
        self.queue.popleft()
        self.busy.add(robot.name)
        rospy.loginfo("Gorev %s -> %s robotuna atandi (baslangica %.1f m)",
                      " -> ".join(task), robot.name, dist(robot.pose, start))
        self.events_pub.publish(String(json.dumps(
            {"event": "assigned", "robot": robot.name, "task": task})))
        threading.Thread(target=self._run_task, args=(robot.name, task)).start()

    def _run_task(self, name, task):
        try:
            ok = self.agents[name].run([(n,) + tuple(self.points[n]) for n in task])
        finally:
            self.busy.discard(name)
        self.events_pub.publish(String(json.dumps(
            {"event": "done" if ok else "failed", "robot": name, "task": task})))

    # ---------------------------------------------------------- durum
    def publish_status(self):
        robots = []
        for r in self.robots.values():
            st = {"robot": r.name, "state": WAITING if r.hold and r.active else r.state,
                  "x": round(r.pose[0], 2) if r.pose else None,
                  "y": round(r.pose[1], 2) if r.pose else None,
                  "yaw": round(r.pose[2], 2) if r.pose else None,
                  "goal_name": r.task.get("goal_name") if r.active else None,
                  "goal": r.goal, "hold": r.hold, "slow": r.slow, "reason": r.reason}
            r.status_pub.publish(String(json.dumps(st)))
            robots.append(st)
        self.status_pub.publish(String(json.dumps(
            {"stamp": rospy.Time.now().to_sec(), "robots": robots,
             "queue": [list(t) for t in self.queue]})))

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
