#!/usr/bin/env python3
import rospy
from std_msgs.msg import Bool, Int32
from geometry_msgs.msg import Twist
import numpy as np


class ObstacleAvoidance:
    def __init__(self):
        rospy.init_node('obstacle_avoidance', anonymous=False)

        # State
        self.obstacle_detected = False
        self.raw_yaw = 1500  # PWM center dari kamera/vision

        # PENTING: satuan PERSENTASE (0.0–1.0), BUKAN nilai PWM!
        # differential_control.py mengonversi persentase → PWM via percent_to_pwm().
        # 0.333 ≈ U0_target / U0_max = 0.5 / 1.5  →  PWM ≈ 1629 (kecepatan sedang)
        self.base_speed = 0.333

        # Subscribe vision data
        rospy.Subscriber('/detect/object/bool', Bool, self.cb_obstacle)
        rospy.Subscriber('/robot/vision/raw_yaw', Int32, self.cb_yaw)

        # Publish ke /autonomy/pathfollowing (SAMA dengan path_planning.py).
        # path_planning.py berhenti publish saat obstacle terdeteksi, sehingga
        # tidak ada konflik. differential_control.py langsung menjalankan perintah ini.
        self.pub_cmd    = rospy.Publisher('/autonomy/pathfollowing',   Twist, queue_size=1)
        self.pub_status = rospy.Publisher('/autonomy/obstacle_status', Bool,  queue_size=1)

        rospy.loginfo("[ObstacleAvoidance] Node started — base_speed=%.3f (persentase)",
                      self.base_speed)

    def cb_obstacle(self, msg):
        self.obstacle_detected = msg.data
        status_msg = Bool()
        status_msg.data = self.obstacle_detected
        self.pub_status.publish(status_msg)

    def cb_yaw(self, msg):
        self.raw_yaw = msg.data

    def pwm_to_rad(self, pwm):
        """Konversi PWM yaw dari vision (1000–2000) ke radians."""
        normalized = (pwm - 1500) / 500.0        # -1.0 s/d +1.0
        return -normalized * np.pi               # radians, arah sesuai konvensi

    def run(self):
        rate = rospy.Rate(15)

        while not rospy.is_shutdown():
            if self.obstacle_detected:
                cmd = Twist()
                cmd.linear.x  = self.base_speed            # 0.333 → ~PWM 1629
                cmd.angular.z = self.pwm_to_rad(self.raw_yaw)
                self.pub_cmd.publish(cmd)
                rospy.loginfo_throttle(1.0,
                    "[ObstacleAvoidance] Menghindari obstacle | "
                    "speed=%.3f  yaw_rad=%.3f", cmd.linear.x, cmd.angular.z)

            rate.sleep()


if __name__ == '__main__':
    try:
        node = ObstacleAvoidance()
        node.run()
    except rospy.ROSInterruptException:
        pass
