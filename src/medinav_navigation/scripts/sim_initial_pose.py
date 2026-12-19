#!/usr/bin/env python3
"""Simulasyon yardimcisi: AMCL baslangic pozunu Gazebo'daki gercek pozdan ayarlar.

Neden: navigation.launch, Gazebo kapatilmadan yeniden acilirsa robotlar artik baslangic
noktalarinda degildir ve launch argumanlarindaki varsayilan poz yanlis olur. Bu durumda
AMCL robotu yanlis yerde sanir. Bu dugum acilista her robot icin bir kez:
  * /<robot>/initialpose  <- /gazebo/model_states icindeki gercek poz
  * /<robot>/cmd_vel      <- sifir hiz (onceki oturumdan kalmis komut varsa durdurur)
yayinlar ve kapanir. Gazebo yoksa (gercek robot) hicbir sey yapmaz.
"""
import rospy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist

from medinav_navigation.fleet import wait_for_clock


def main():
    rospy.init_node("sim_initial_pose")
    wait_for_clock()
    robots = rospy.get_param("~robots", ["robot1", "robot2"])
    try:
        states = rospy.wait_for_message("/gazebo/model_states", ModelStates, 10.0)
    except rospy.ROSException:
        rospy.logwarn("Gazebo bulunamadi: AMCL baslangic pozlari launch argumanlarindan alinir.")
        return

    for robot in robots:
        if robot not in states.name:
            rospy.logwarn("%s Gazebo'da yok, baslangic pozu atlandi.", robot)
            continue
        pose_pub = rospy.Publisher("/%s/initialpose" % robot, PoseWithCovarianceStamped,
                                   queue_size=1, latch=True)
        cmd_pub = rospy.Publisher("/%s/cmd_vel" % robot, Twist, queue_size=1, latch=True)
        t0 = rospy.Time.now()
        while pose_pub.get_num_connections() == 0 and (rospy.Time.now() - t0).to_sec() < 30.0:
            rospy.sleep(0.2)                       # AMCL'in abone olmasini bekle
        cmd_pub.publish(Twist())

        pose = rospy.wait_for_message("/gazebo/model_states", ModelStates, 5.0)
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = rospy.Time.now()
        msg.pose.pose = pose.pose[pose.name.index(robot)]
        msg.pose.pose.position.z = 0.0
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.01     # std 0.1 m
        msg.pose.covariance[35] = 0.01                              # std ~6 derece
        pose_pub.publish(msg)
        p = msg.pose.pose.position
        rospy.loginfo("%s: AMCL baslangic pozu Gazebo'dan alindi (x=%.2f, y=%.2f)", robot, p.x, p.y)
    rospy.sleep(1.0)  # latched mesajlarin iletilmesi icin


if __name__ == "__main__":
    main()
