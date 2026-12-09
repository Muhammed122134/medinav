#!/usr/bin/env python3
"""Hastane robotu: move_base'e hedef gonderir; engel ve duvarlardan kacmayi
move_base (global + local planner + costmap) yapar.

Hedef noktalari medinav_gazebo/config/hospital_locations.yaml dosyasindan okunur
(hasta_odasi_1..4, hemsire_istasyonu, radyoloji, acil_triyaj, eczane_depo, ...).

Once simulasyon ve navigasyon calisiyor olmali:
  roslaunch medinav_gazebo hospital_world.launch
  roslaunch medinav_navigation navigation.launch

Kullanim:
  rosrun medinav_navigation hastane_gorev.py radyoloji                     -> tek noktaya git
  rosrun medinav_navigation hastane_gorev.py hasta_odasi_3 radyoloji baslangic  -> sirayla gez
  rosrun medinav_navigation hastane_gorev.py 3.5 -2.0 1.57                 -> x y yaw (radyan)
"""

import os
import sys
import time

import actionlib
import rospkg
import rospy
import yaml
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from tf.transformations import quaternion_from_euler

KONUM_DOSYASI = os.path.join(rospkg.RosPack().get_path("medinav_gazebo"),
                             "config", "hospital_locations.yaml")
ZAMAN_ASIMI = 300.0  # saniye, bir hedef icin maksimum bekleme (en uzun rota ~50 m, 0.22 m/s)


def noktalari_yukle():
    """hospital_locations.yaml -> (frame_id, {isim: (x, y, yaw)})"""
    with open(KONUM_DOSYASI) as f:
        veri = yaml.safe_load(f)
    noktalar = {isim: (k["x"], k["y"], k["yaw"]) for isim, k in veri["locations"].items()}
    return veri.get("frame_id", "map"), noktalar


FRAME, NOKTALAR = noktalari_yukle()


def hedef_git(client, x, y, yaw):
    goal = MoveBaseGoal()
    goal.target_pose.header.frame_id = FRAME
    goal.target_pose.header.stamp = rospy.Time.now()
    goal.target_pose.pose.position.x = x
    goal.target_pose.pose.position.y = y
    q = quaternion_from_euler(0, 0, yaw)
    goal.target_pose.pose.orientation.x = q[0]
    goal.target_pose.pose.orientation.y = q[1]
    goal.target_pose.pose.orientation.z = q[2]
    goal.target_pose.pose.orientation.w = q[3]

    rospy.loginfo("Hedef gonderildi: x=%.2f y=%.2f yaw=%.2f", x, y, yaw)
    client.send_goal(goal)

    if not client.wait_for_result(rospy.Duration(ZAMAN_ASIMI)):
        rospy.logwarn("Zaman asimi, hedef iptal ediliyor.")
        client.cancel_goal()
        return False

    durum = client.get_state()
    if durum == actionlib.GoalStatus.SUCCEEDED:
        rospy.loginfo("Hedefe ulasildi.")
        return True
    rospy.logwarn("Hedefe ulasilamadi (durum kodu: %d).", durum)
    return False


def argumanlari_coz(args):
    """Argumanlardan (x, y, yaw) listesi uretir."""
    try:  # sayisal giris: x y [yaw]
        sayilar = [float(a) for a in args]
        if len(sayilar) not in (2, 3):
            raise ValueError
        yaw = sayilar[2] if len(sayilar) == 3 else 0.0
        return [(sayilar[0], sayilar[1], yaw)]
    except ValueError:
        pass
    hedefler = []
    for isim in args:
        if isim not in NOKTALAR:
            sys.exit("Bilinmeyen nokta: %s (tanimli: %s)"
                     % (isim, ", ".join(NOKTALAR)))
        hedefler.append(NOKTALAR[isim])
    return hedefler


def main():
    # Argumanlar init_node'dan once kontrol edilir: roscore yokken de kullanim yazilir
    args = rospy.myargv(argv=sys.argv)[1:]
    if not args:
        sys.exit(__doc__ + "\nTanimli noktalar: " + ", ".join(NOKTALAR))
    hedefler = argumanlari_coz(args)
    rospy.init_node("hastane_gorev")
    # Simulasyonda (use_sim_time) /clock gelene kadar zaman 0 okunur; o anda
    # hesaplanan zaman asimlari saat atlayinca hemen dolmus sayilir. Saati bekle.
    while not rospy.is_shutdown() and rospy.Time.now().is_zero():
        time.sleep(0.05)

    client = actionlib.SimpleActionClient("move_base", MoveBaseAction)
    rospy.loginfo("move_base bekleniyor...")
    if not client.wait_for_server(rospy.Duration(15.0)):
        sys.exit("move_base action sunucusu bulunamadi. Navigasyon calisiyor mu?")

    for x, y, yaw in hedefler:
        if not hedef_git(client, x, y, yaw):
            rospy.logerr("Gorev yarida kesildi.")
            sys.exit(1)
    rospy.loginfo("Tum hedefler tamamlandi.")


if __name__ == "__main__":
    main()
