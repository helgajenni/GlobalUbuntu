#!/usr/bin/env python3
import json
import math
import rospy
from std_msgs.msg import Bool, Int32, String
from geometry_msgs.msg import Twist, Point
from std_msgs.msg import Float64
import numpy as np


class ObstacleAvoidance:
    def __init__(self):
        rospy.init_node('obstacle_avoidance', anonymous=False)

        # State kamera
        self.obstacle_detected = False
        self.raw_yaw = 1500  # PWM center dari kamera/vision

        # State USV dari GPS (untuk estimasi posisi obstacle)
        self.usv_x   = 0.0
        self.usv_y   = 0.0
        self.usv_yaw = 0.0   # heading USV [rad]

        # Estimasi jarak obstacle dari kamera (asumsi tetap untuk sekarang)
        # TODO: bisa diganti dengan estimasi dari ukuran bounding box YOLO
        self.D_est = rospy.get_param('~obstacle_dist_est', 5.0)   # [m]
        self.obs_r = rospy.get_param('~obstacle_radius',   0.5)   # [m]

        # PENTING: satuan PERSENTASE (0.0–1.0), BUKAN nilai PWM!
        # differential_control.py mengonversi persentase → PWM via percent_to_pwm().
        # 0.333 ≈ U0_target / U0_max = 0.5 / 1.5  →  PWM ≈ 1629 (kecepatan sedang)
        self.base_speed = 0.333

        # Subscribe vision data
        rospy.Subscriber('/detect/object/bool',    Bool,  self.cb_obstacle)
        rospy.Subscriber('/robot/vision/raw_yaw',  Int32, self.cb_yaw)

        # Subscribe posisi & heading USV dari GPS
        rospy.Subscriber('/tf_simple/pose', Point,   self.cb_pose)
        rospy.Subscriber('/tf_simple/yaw',  Float64, self.cb_usv_yaw)

        # Publish ke /autonomy/pathfollowing (SAMA dengan path_planning.py).
        # path_planning.py berhenti publish saat obstacle terdeteksi, sehingga
        # tidak ada konflik. differential_control.py langsung menjalankan perintah ini.
        self.pub_cmd    = rospy.Publisher('/autonomy/pathfollowing',    Twist,  queue_size=1)
        self.pub_status = rospy.Publisher('/autonomy/obstacle_status',  Bool,   queue_size=1)

        # Publish estimasi posisi obstacle → path_planning.py → LMPC
        # Format: JSON array [{"x":..,"y":..,"r":..,"vx":..,"vy":..}]
        # Hardware: dikirim saat obstacle terdeteksi, kosong saat tidak ada
        self.pub_dyn_obs = rospy.Publisher('/mission/dynamic_obstacles', String, queue_size=1)

        rospy.loginfo("[ObstacleAvoidance] Node started | D_est=%.1fm obs_r=%.2fm",
                      self.D_est, self.obs_r)

    def cb_obstacle(self, msg):
        self.obstacle_detected = msg.data
        self.pub_status.publish(Bool(data=self.obstacle_detected))

        if not self.obstacle_detected:
            # Obstacle hilang → kirim list kosong agar LMPC kembali ke GLOBAL
            self.pub_dyn_obs.publish(String(data=json.dumps([])))

    def cb_yaw(self, msg):
        self.raw_yaw = msg.data

    def cb_pose(self, msg):
        self.usv_x = msg.x
        self.usv_y = msg.y

    def cb_usv_yaw(self, msg):
        self.usv_yaw = msg.data   # [rad]

    def pwm_to_bearing_offset(self, pwm):
        """
        Konversi PWM yaw kamera (1000–2000) ke offset sudut [rad].
        PWM 1500 = lurus ke depan (offset=0).
        Asumsi FOV kamera ±60° (total 120°).
        """
        FOV_HALF = math.radians(60.0)
        normalized = (pwm - 1500) / 500.0      # -1.0 s/d +1.0
        return -normalized * FOV_HALF           # offset [rad], kiri=positif

    def estimate_obstacle_position(self):
        """
        Estimasi posisi obstacle dalam frame dunia (meter) dari:
        - Posisi USV (GPS)
        - Heading USV
        - Arah kamera (raw_yaw PWM)
        - Jarak asumsi D_est

        Returns: (ox, oy) posisi obstacle dalam frame dunia
        """
        bearing_offset = self.pwm_to_bearing_offset(self.raw_yaw)
        obs_bearing    = self.usv_yaw + bearing_offset
        ox = self.usv_x + self.D_est * math.cos(obs_bearing)
        oy = self.usv_y + self.D_est * math.sin(obs_bearing)
        return ox, oy

    def run(self):
        rate = rospy.Rate(10)

        while not rospy.is_shutdown():
            if self.obstacle_detected:
                # ── Estimasi posisi obstacle → kirim ke LMPC ──────────────
                ox, oy = self.estimate_obstacle_position()
                dyn_obs_msg = json.dumps([{
                    'x': round(ox, 3), 'y': round(oy, 3),
                    'r': self.obs_r,
                    'vx': 0.0, 'vy': 0.0   # kecepatan: asumsikan diam (konservatif)
                }])
                self.pub_dyn_obs.publish(String(data=dyn_obs_msg))

                rospy.loginfo_throttle(1.0,
                    "[ObstacleAvoidance] Obstacle terdeteksi | "
                    "estimasi pos=(%.2f, %.2f) | bearing_offset=%.1f°",
                    ox, oy, math.degrees(self.pwm_to_bearing_offset(self.raw_yaw)))

            rate.sleep()


if __name__ == '__main__':
    try:
        node = ObstacleAvoidance()
        node.run()
    except rospy.ROSInterruptException:
        pass
