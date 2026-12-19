# -*- coding: utf-8 -*-
"""MediNav filo ortak kodu: hedef noktalari ve robot gorev yurutucusu (RobotAgent).

Topic sozlesmesi (her robot icin, <r> = robot1 | robot2):
  /<r>/move_base           (action)  RobotAgent -> move_base
  /<r>/fleet/task          (String)  RobotAgent -> koordinator: gorev durumu (JSON)
  /<r>/fleet/hold          (Bool)    koordinator -> RobotAgent: True ise dur ve bekle
  /<r>/fleet/yield         (PoseStamped) koordinator -> RobotAgent: kilitlenmede
                                      bu noktaya cekilip yol ac
  /<r>/fleet/status        (String)  koordinator: konum + durum + hedef (JSON)
  /fleet/status            (String)  koordinator: tum filo (JSON)

Durumlar: IDLE, MOVING, WAITING, ARRIVED, FAILED
"""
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


def load_locations():
    """hospital_locations.yaml -> (frame_id, {isim: (x, y, yaw)})"""
    path = os.path.join(rospkg.RosPack().get_path("medinav_gazebo"),
                        "config", "hospital_locations.yaml")
    with open(path) as f:
        data = yaml.safe_load(f)
    points = {name: (p["x"], p["y"], p["yaw"]) for name, p in data["locations"].items()}
    return data.get("frame_id", "map"), points


def wait_for_clock():
    """use_sim_time ile /clock gelene kadar zaman 0 okunur; o anda hesaplanan zaman
    asimlari saat atlayinca hemen dolmus sayilir. Saat gelene kadar bekle."""
    while not rospy.is_shutdown() and rospy.Time.now().is_zero():
        rospy.rostime.wallsleep(0.05)


class RobotAgent(object):
    """Tek robotun gorevini (sirali hedefler) yurutur.

    * move_base hedefi ABORTED / zaman asimi olursa costmap'leri temizleyip
      `retries` kez yeniden dener; her denemeyi loglar.
    * Koordinator hold=True gonderirse hedefi iptal eder, WAITING'e gecer ve
      hold kalkinca ayni hedefi yeniden gonderir (bu bekleme deneme sayilmaz).
    * Kilitlenmede koordinatorun verdigi yield noktasina cekilir.
    """

    def __init__(self, robot, frame="map", retries=2, timeout=300.0, tf_buffer=None):
        self.robot = robot
        self.frame = frame
        self.retries = retries
        self.timeout = timeout
        self.state = IDLE
        self.goal_name = None
        self.goal = None
        self._hold = False
        self._yield = None
        self._lock = threading.Lock()

        self.client = actionlib.SimpleActionClient("/%s/move_base" % robot, MoveBaseAction)
        self._task_pub = rospy.Publisher("/%s/fleet/task" % robot, String, queue_size=1)
        rospy.Subscriber("/%s/fleet/hold" % robot, Bool, self._hold_cb)
        rospy.Subscriber("/%s/fleet/yield" % robot, PoseStamped, self._yield_cb)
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
            self._yield = msg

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
            "goal": list(self.goal[:2]) if self.goal else None})))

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

    def _align(self, x, y, yaw, interruptible=True, max_err=math.radians(45),
               done_err=math.radians(15)):
        """Yol robotun yonunden 45 dereceden fazla saparsa once yolun ilk metresinin
        yonune yavasca doner. Neden: yol arkada kalinca DWA'da sag/sol donus esit puan
        alir ve robot yerinde titrer; buyuk aci farkinda dar kapilarda (Hasta Odasi 1)
        donerken kasaya yaklasip salinim nedeniyle iptal olur.
        Yalnizca robot dururken ve gerekli aci kadar; interruptible ise hold gelince durur."""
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
        rospy.loginfo("[%s] yol arkada (%.0f derece): once yola donuluyor", self.robot, math.degrees(e))
        w, rate, t0 = 0.0, rospy.Rate(20), rospy.Time.now()
        while not rospy.is_shutdown() and abs(e) > done_err \
                and not (interruptible and self._hold) and (rospy.Time.now() - t0).to_sec() < 15.0:
            target = math.copysign(min(0.5, 0.15 + abs(e)), e)     # sona yaklasirken yavasla
            w += max(-0.05, min(0.05, target - w))                  # 1.0 rad/s^2 ivme siniri
            self._cmd_pub.publish(Twist(angular=Vector3(0.0, 0.0, w)))
            rate.sleep()
            e = err()
        self._cmd_pub.publish(Twist())

    def _drive(self, x, y, yaw, interruptible=True):
        """Hedefe surer. Donus: 'ok' | 'hold' | 'failed' | 'timeout' | 'preempted'"""
        self._align(x, y, yaw, interruptible)
        if interruptible and self._hold:
            return "hold"
        self.client.send_goal(self._make_goal(x, y, yaw))
        t0 = rospy.Time.now()
        while not rospy.is_shutdown():
            if self.client.wait_for_result(rospy.Duration(0.2)):
                break
            if interruptible and self._hold:
                self.client.cancel_goal()
                self.client.wait_for_result(rospy.Duration(2.0))
                return "hold"
            if (rospy.Time.now() - t0).to_sec() > self.timeout:
                self.client.cancel_goal()
                self.client.wait_for_result(rospy.Duration(2.0))
                return "timeout"
        st = self.client.get_state()
        if st == GoalStatus.SUCCEEDED:
            return "ok"
        if st in (GoalStatus.PREEMPTED, GoalStatus.RECALLED):
            return "preempted"
        return "failed"

    def _wait_while_hold(self):
        """hold kalkana kadar bekler; bu sirada yield istenirse o noktaya cekilir."""
        self._set(WAITING)
        while not rospy.is_shutdown() and self._hold:
            with self._lock:
                y, self._yield = self._yield, None
            if y is not None:
                p = y.pose.position
                q = y.pose.orientation
                yaw = 2.0 * math.atan2(q.z, q.w)
                rospy.logwarn("[%s] kilitlenme: (%.2f, %.2f) noktasina cekilip yol aciliyor",
                              self.robot, p.x, p.y)
                self._drive(p.x, p.y, yaw, interruptible=False)
            rospy.sleep(0.2)

    def go(self, name, x, y, yaw):
        """Tek hedef: hold/yield'e uyar, basarisizlikta kontrollu yeniden dener."""
        self.goal_name, self.goal = name, (x, y, yaw)
        attempt = 0
        while not rospy.is_shutdown():
            if self._hold:
                self._wait_while_hold()
            self._set(MOVING)
            rospy.loginfo("[%s] hedef gonderildi: %s (x=%.2f y=%.2f yaw=%.2f)",
                          self.robot, name, x, y, yaw)
            res = self._drive(x, y, yaw)
            if res == "ok":
                self._set(ARRIVED)
                rospy.loginfo("[%s] hedefe ulasildi: %s", self.robot, name)
                return True
            if res == "hold":
                continue
            if res == "preempted":
                rospy.logwarn("[%s] hedef baska bir istemci tarafindan iptal edildi: %s",
                              self.robot, name)
                self._set(FAILED)
                return False
            attempt += 1
            rospy.logwarn("[%s] hedefe ulasilamadi (%s), deneme %d/%d: %s",
                          self.robot, res, attempt, self.retries + 1, name)
            if attempt > self.retries:
                self._set(FAILED)
                return False
            try:
                self._clear()
            except rospy.ServiceException as e:
                rospy.logwarn("[%s] costmap temizlenemedi: %s", self.robot, e)
            rospy.sleep(2.0)
        return False

    def run(self, targets):
        """targets: [(isim, x, y, yaw), ...] -> hepsi basariliysa True"""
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
            self.state = IDLE
            self._send()
