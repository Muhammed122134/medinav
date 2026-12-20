#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""MediNav: hastane dunyasindaki hemsire ve sivilleri rotalarinda yurutur.

Rotalar config/hospital_locations.yaml -> humans (kaynak: build_hospital_world.py HUMANS).
Her insan noktalari sirayla gezer, noktadaki bekleme suresi kadar durur, son noktada
ters yonde geri doner (git-gel).

Neden <actor> degil: Gazebo 11'de actor'lerin collision'i yoktur; robotlarin CPU 'ray'
LiDAR'i (LDS) onlari goremez. Bunun yerine insanlar kinematik (yercekimsiz) modellerdir ve
pozlari /gazebo/set_model_state ile guncellenir: silindir collision'lari LiDAR'da gorunur,
move_base costmap'i (obstacle_layer) onlari engel olarak isler. Statik haritada yoklar
(build_map.py statik olmayan modelleri atlar).

Kibarlik kurallari (robotu itmemek ve kilitlenmemek icin). Insan durur ve bekler, eger:
  * Onunde stop_dist (1.1 m) icinde, yuruyus seridinde (yanal +-0.75 m) bir robot varsa.
    Seridin disinda duran robotun (or. koridor ekseninde 0.9 m yanda) yanindan gecer.
  * Herhangi bir yonden near_dist (0.8 m) icinde bir robot ona YAKLASIYORSA (yandan ya da
    arkadan gelen robot). Duran / uzaklasan robot arkada kalirsa insan yoluna devam eder,
    boylece robota yer acar.
  * Onunde human_stop_dist (0.9 m) icinde, seridinde baska bir insan varsa.
  * Kapiya yol verme: rotasi door_approach (2.6 m) icindeki bir kapidan geciyorsa ve
    kapi ortasinin door_clear (1.5 m) yakininda bir robot varsa kapiya girmeden bekler.
    2.6 m: kanat kapilarinda insan kendi seridinde (|x| = 9.8) bekler, robotlarin
    koridor eksenine (|x| = 10.6) girmez. Kapinin icindeyse (ortaya 0.6 m'den yakin)
    durmaz, kapiyi bosaltir.
  * give_up (20 s) boyunca yolu acilmazsa geri doner (onceki noktaya yonelir). Odada
    0.2 m/s giden robotun kapiyi bosaltmasi ~15 s surebilir.

Parametreler: ~robots ([robot1, robot2]), ~rate (20 Hz), ~stop_dist, ~near_dist,
              ~human_stop_dist, ~door_clear, ~door_approach, ~give_up
"""
import io
import math
import os
import time

import rospkg
import rospy
import yaml
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import GetModelState

TURN_RATE = 2.5                    # rad/s
TURN_IN_PLACE = 0.5                # rad: bundan buyuk yon farkinda once yerinde doner
LANE_HALF = 0.75                   # m: yuruyus seridinin yari genisligi (insan 0.28 + robot 0.36 + pay)
APPROACH_SPEED = 0.05              # m/s: robotun insana dogru hiz bileseni bundan buyukse 'yaklasiyor'
IN_DOOR = 0.6                      # m: kapi ortasina bundan yakin insan kapiyi bosaltir, durmaz
ON_PATH = 0.6                      # m: kapi ortasi yol parcasina bundan yakinsa kapi rotada

# Varsayilan esikler (main() ROS parametreleriyle gunceller)
P = dict(stop_dist=1.1, near_dist=0.8, human_stop_dist=0.9, door_clear=1.5,
         door_approach=2.6, give_up=20.0)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def seg_dist(p, a, b):
    """p noktasinin a-b parcasina uzakligi"""
    dx, dy = b[0] - a[0], b[1] - a[1]
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


class Walker(object):
    def __init__(self, name, cfg):
        self.name = name
        self.label = cfg.get("name", name)
        self.speed = float(cfg["speed"])
        self.wps = [tuple(float(v) for v in w) for w in cfg["waypoints"]]
        (x0, y0, pause), (x1, y1, _) = self.wps[0], self.wps[1]
        self.x, self.y = x0, y0
        self.yaw = math.atan2(y1 - y0, x1 - x0)
        self.i, self.step = 1, 1           # hedef nokta indeksi, gezinme yonu
        self.wait_until = pause            # sim saniyesi
        self.blocked_since = None

    def _advance(self):
        if not 0 <= self.i + self.step < len(self.wps):
            self.step = -self.step
        self.i += self.step

    def _in_front(self, ox, oy, dist):
        """(ox, oy) onunde, dist'ten yakin ve yuruyus seridinde mi?"""
        dx, dy = ox - self.x, oy - self.y
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        along, lateral = dx * c + dy * s, abs(-dx * s + dy * c)
        return 0.0 < along < dist and lateral < LANE_HALF

    def _blocked(self, robots, humans, doors):
        """Durma nedeni (str) ya da None. robots: [(x, y, vx, vy)], humans: [(x, y)], doors: [(x, y)]"""
        for rx, ry, vx, vy in robots:
            if self._in_front(rx, ry, P["stop_dist"]):
                return "onunde robot"
            dx, dy = self.x - rx, self.y - ry
            d = math.hypot(dx, dy)
            if d < P["near_dist"] and d > 1e-6 and (vx * dx + vy * dy) / d > APPROACH_SPEED:
                return "yaklasan robot"
        for hx, hy in humans:
            if self._in_front(hx, hy, P["human_stop_dist"]):
                return "onunde insan"
        target = self.wps[self.i][:2]
        for cx, cy in doors:
            dc = math.hypot(cx - self.x, cy - self.y)
            if IN_DOOR < dc < P["door_approach"] and seg_dist((cx, cy), (self.x, self.y), target) < ON_PATH:
                if any(math.hypot(rx - cx, ry - cy) < P["door_clear"] for rx, ry, _, _ in robots):
                    return "kapida robot"
        return None

    def update(self, now, dt, robots, humans, doors):
        if now < self.wait_until:
            return
        tx, ty, pause = self.wps[self.i]
        dx, dy = tx - self.x, ty - self.y
        d = math.hypot(dx, dy)
        if d > 1e-3:
            err = wrap(math.atan2(dy, dx) - self.yaw)
            self.yaw = wrap(self.yaw + max(-TURN_RATE * dt, min(TURN_RATE * dt, err)))
            if abs(err) > TURN_IN_PLACE:
                return
        reason = self._blocked(robots, humans, doors)
        if reason:
            if self.blocked_since is None:
                self.blocked_since = now
            elif now - self.blocked_since > P["give_up"]:
                rospy.loginfo("%s: yol %.0f s kapali (%s), geri donuyor", self.label, P["give_up"], reason)
                self.step = -self.step
                self.i += self.step            # bir onceki nokta (her zaman gecerli)
                self.blocked_since = None
            return
        self.blocked_since = None
        move = self.speed * dt
        if move >= d:
            self.x, self.y = tx, ty
            self.wait_until = now + pause
            self._advance()
        else:
            self.x += dx / d * move
            self.y += dy / d * move

    def state_msg(self):
        m = ModelState()
        m.model_name = self.name
        m.reference_frame = "world"
        m.pose.position.x, m.pose.position.y = self.x, self.y
        m.pose.orientation.z = math.sin(self.yaw / 2.0)
        m.pose.orientation.w = math.cos(self.yaw / 2.0)
        return m


def main():
    rospy.init_node("human_walker")
    robots = rospy.get_param("~robots", ["robot1", "robot2"])
    rate_hz = rospy.get_param("~rate", 20.0)
    for k in P:
        P[k] = rospy.get_param("~" + k, P[k])

    path = os.path.join(rospkg.RosPack().get_path("medinav_gazebo"), "config",
                        "hospital_locations.yaml")
    with io.open(path, encoding="utf-8") as f:
        data = yaml.safe_load(f)
    humans = data.get("humans") or {}
    if not humans:
        rospy.logwarn("hospital_locations.yaml icinde 'humans' yok; build_hospital_world.py calistirin.")
        return
    doors = [tuple(d["center"]) for r in (data.get("rooms") or {}).values() for d in (r.get("doors") or [])]
    walkers = [Walker(n, c) for n, c in humans.items()]

    while not rospy.is_shutdown() and rospy.Time.now().is_zero():   # /clock bekle
        time.sleep(0.1)
    rospy.wait_for_service("/gazebo/get_model_state")
    get_state = rospy.ServiceProxy("/gazebo/get_model_state", GetModelState, persistent=True)
    # Dunyada olmayan insanlar (or. world:=hospital_oda4.world) atlanir; yoksa Gazebo her
    # set_model_state icin hata basar. Modeller dunyayla birlikte yuklenir; 10 s pay birakilir.
    deadline = time.time() + 10.0
    missing = [w for w in walkers if not get_state(w.name, "world").success]
    while missing and time.time() < deadline and not rospy.is_shutdown():
        time.sleep(0.5)
        missing = [w for w in missing if not get_state(w.name, "world").success]
    if missing:
        rospy.logwarn("Dunyada olmayan insanlar atlandi: %s", ", ".join(w.name for w in missing))
        walkers = [w for w in walkers if w not in missing]
    if not walkers:
        return
    pub = rospy.Publisher("/gazebo/set_model_state", ModelState, queue_size=len(walkers) * 2)
    rospy.loginfo("Yuruyen insanlar: %s", ", ".join(w.label for w in walkers))

    robot_state, robot_time = {}, -1.0         # robot -> (x, y, vx, vy)
    rate = rospy.Rate(rate_hz)
    last = rospy.Time.now().to_sec()
    while not rospy.is_shutdown():
        now = rospy.Time.now().to_sec()
        dt, last = max(0.0, min(now - last, 0.2)), now
        if now - robot_time >= 0.2:                    # robot pozlari 5 Hz yeterli
            for r in robots:
                try:
                    s = get_state(r, "world")
                except rospy.ServiceException:
                    get_state = rospy.ServiceProxy("/gazebo/get_model_state", GetModelState,
                                                   persistent=True)
                    break
                if not s.success:
                    robot_state.pop(r, None)
                    continue
                x, y = s.pose.position.x, s.pose.position.y
                old, span = robot_state.get(r), now - robot_time
                vx, vy = ((x - old[0]) / span, (y - old[1]) / span) if old and 0 < span < 1.0 else (0.0, 0.0)
                robot_state[r] = (x, y, vx, vy)
            robot_time = now
        robot_list = list(robot_state.values())
        for w in walkers:
            w.update(now, dt, robot_list, [(o.x, o.y) for o in walkers if o is not w], doors)
            pub.publish(w.state_msg())
        try:
            rate.sleep()
        except rospy.ROSTimeMovedBackwardsException:   # Gazebo dunyasi sifirlandi
            last = rospy.Time.now().to_sec()


if __name__ == "__main__":
    main()
