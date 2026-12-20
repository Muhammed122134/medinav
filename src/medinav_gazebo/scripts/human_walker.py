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

Kibarlik kurallari (robotu itmemek ve kilitlenmemek icin):
  * Onundeki (+-60 derece) bir robot stop_dist (1.1 m) icindeyse veya baska bir insan
    human_stop_dist (0.9 m) icindeyse durur ve bekler.
  * give_up (10 s) boyunca yolu acilmazsa geri doner (onceki noktaya yonelir).

Parametreler: ~robots ([robot1, robot2]), ~rate (20 Hz), ~stop_dist, ~human_stop_dist, ~give_up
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
FRONT_COS = math.cos(math.radians(60))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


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

    def _blocked(self, obstacles):
        hx, hy = math.cos(self.yaw), math.sin(self.yaw)
        for ox, oy, stop in obstacles:
            dx, dy = ox - self.x, oy - self.y
            d = math.hypot(dx, dy)
            if 1e-6 < d < stop and (dx * hx + dy * hy) / d > FRONT_COS:
                return True
        return False

    def update(self, now, dt, obstacles, give_up):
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
        if self._blocked(obstacles):
            if self.blocked_since is None:
                self.blocked_since = now
            elif now - self.blocked_since > give_up:
                rospy.loginfo("%s: yol %.0f s kapali, geri donuyor", self.label, give_up)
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
    stop_dist = rospy.get_param("~stop_dist", 1.1)
    human_stop = rospy.get_param("~human_stop_dist", 0.9)
    give_up = rospy.get_param("~give_up", 10.0)

    path = os.path.join(rospkg.RosPack().get_path("medinav_gazebo"), "config",
                        "hospital_locations.yaml")
    with io.open(path, encoding="utf-8") as f:
        humans = yaml.safe_load(f).get("humans") or {}
    if not humans:
        rospy.logwarn("hospital_locations.yaml icinde 'humans' yok; build_hospital_world.py calistirin.")
        return
    walkers = [Walker(n, c) for n, c in humans.items()]

    while not rospy.is_shutdown() and rospy.Time.now().is_zero():   # /clock bekle
        time.sleep(0.1)
    rospy.wait_for_service("/gazebo/get_model_state")
    get_state = rospy.ServiceProxy("/gazebo/get_model_state", GetModelState, persistent=True)
    pub = rospy.Publisher("/gazebo/set_model_state", ModelState, queue_size=len(walkers) * 2)
    rospy.loginfo("Yuruyen insanlar: %s", ", ".join(w.label for w in walkers))

    robot_pos, robot_time = {}, -1.0
    rate = rospy.Rate(rate_hz)
    last = rospy.Time.now().to_sec()
    while not rospy.is_shutdown():
        now = rospy.Time.now().to_sec()
        dt, last = max(0.0, min(now - last, 0.2)), now
        if now - robot_time >= 0.2:                    # robot pozlari 5 Hz yeterli
            robot_time = now
            for r in robots:
                try:
                    s = get_state(r, "world")
                except rospy.ServiceException:
                    get_state = rospy.ServiceProxy("/gazebo/get_model_state", GetModelState,
                                                   persistent=True)
                    break
                if s.success:
                    robot_pos[r] = (s.pose.position.x, s.pose.position.y)
                else:
                    robot_pos.pop(r, None)
        for w in walkers:
            obstacles = [(x, y, stop_dist) for x, y in robot_pos.values()]
            obstacles += [(o.x, o.y, human_stop) for o in walkers if o is not w]
            w.update(now, dt, obstacles, give_up)
            pub.publish(w.state_msg())
        try:
            rate.sleep()
        except rospy.ROSTimeMovedBackwardsException:   # Gazebo dunyasi sifirlandi
            last = rospy.Time.now().to_sec()


if __name__ == "__main__":
    main()
