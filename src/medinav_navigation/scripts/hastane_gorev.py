#!/usr/bin/env python3
"""Hastane robotu: secilen robotun move_base'ine (/<robot>/move_base) sirali hedef gonderir;
engel ve duvarlardan kacmayi move_base (global + local planner + costmap) yapar.

Hedef noktalari medinav_gazebo/config/hospital_locations.yaml dosyasindan okunur
(hasta_odasi_1..4, hemsire_istasyonu, radyoloji, acil_triyaj, eczane_depo, ...).
Hedef ABORTED olursa costmap temizlenip 2 kez daha denenir. Filo koordinatoru
robotu bekletirse (WAITING) gorev bekler ve yol acilinca devam eder.

Once simulasyon ve navigasyon calisiyor olmali:
  roslaunch medinav_gazebo hospital_world.launch
  roslaunch medinav_navigation navigation.launch

Kullanim (robot adi verilmezse robot1):
  rosrun medinav_navigation hastane_gorev.py robot1 hasta_odasi_3 radyoloji   -> A -> B
  rosrun medinav_navigation hastane_gorev.py robot2 eczane_depo acil_triyaj   -> ayni anda 2. robot
  rosrun medinav_navigation hastane_gorev.py radyoloji                        -> robot1, tek nokta
  rosrun medinav_navigation hastane_gorev.py robot2 3.5 -2.0 1.57             -> x y yaw (radyan)
"""

import sys

import rospy

from medinav_navigation.fleet import RobotAgent, load_locations, wait_for_clock

ROBOTS = ("robot1", "robot2")
FRAME, NOKTALAR = load_locations()


def argumanlari_coz(args):
    """Argumanlardan (robot, [(isim, x, y, yaw), ...]) uretir."""
    robot = "robot1"
    if args and args[0] in ROBOTS:
        robot, args = args[0], args[1:]
    if not args:
        sys.exit(__doc__ + "\nTanimli noktalar: " + ", ".join(NOKTALAR))
    try:  # sayisal giris: x y [yaw]
        sayilar = [float(a) for a in args]
        if len(sayilar) not in (2, 3):
            raise ValueError
        yaw = sayilar[2] if len(sayilar) == 3 else 0.0
        return robot, [("(%.2f, %.2f)" % tuple(sayilar[:2]), sayilar[0], sayilar[1], yaw)]
    except ValueError:
        pass
    hedefler = []
    for isim in args:
        if isim not in NOKTALAR:
            sys.exit("Bilinmeyen nokta: %s (tanimli: %s)" % (isim, ", ".join(NOKTALAR)))
        hedefler.append((isim,) + tuple(NOKTALAR[isim]))
    return robot, hedefler


def main():
    # Argumanlar init_node'dan once kontrol edilir: roscore yokken de kullanim yazilir
    robot, hedefler = argumanlari_coz(rospy.myargv(argv=sys.argv)[1:])
    rospy.init_node("hastane_gorev_%s" % robot, anonymous=True)
    wait_for_clock()

    agent = RobotAgent(robot, FRAME)
    rospy.loginfo("/%s/move_base bekleniyor...", robot)
    if not agent.wait_for_server(15.0):
        sys.exit("/%s/move_base action sunucusu bulunamadi. Navigasyon calisiyor mu?" % robot)

    if not agent.run(hedefler):
        sys.exit(1)


if __name__ == "__main__":
    main()
