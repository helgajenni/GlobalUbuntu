#!/usr/bin/env python
import rospy
import numpy as np
from geometry_msgs.msg import Twist
import serial
import time


class SteeringNode:
    def __init__(self):
        rospy.init_node('control', anonymous=False)

        # Sudut kemudi maksimum (fisik). Ubah via ROS param ~rudder_max_deg.
        rudder_max_deg      = rospy.get_param('~rudder_max_deg', 40.0)
        self.rudder_max_rad = np.radians(rudder_max_deg)
        rospy.loginfo("[Control] Rudder max: %.1f deg (%.3f rad)",
                      rudder_max_deg, self.rudder_max_rad)

        # Kalibrasi kecepatan → PWM (m/s langsung, bukan persentase).
        # Tuning lapangan: masih terlalu cepat → turunkan fwd_max_pwm.
        #                  terlalu lambat       → naikkan fwd_max_pwm.
        self.fwd_min_pwm   = int(rospy.get_param('~fwd_min_pwm',   1528))
        self.fwd_max_pwm   = int(rospy.get_param('~fwd_max_pwm',   1650))
        self.max_speed_mps = float(rospy.get_param('~max_speed_mps', 1.0))
        rospy.loginfo("[Control] Speed mapping: 0–%.1f m/s → PWM %d–%d",
                      self.max_speed_mps, self.fwd_min_pwm, self.fwd_max_pwm)

        # ── Buka serial port SEKALI di init ──────────────────────────
        self.ser = None
        port = rospy.get_param('~serial_port', '/dev/ttyUSB0')
        baud = rospy.get_param('~baud_rate',   115200)
        try:
            self.ser = serial.Serial()
            self.ser.port     = port
            self.ser.baudrate = baud
            self.ser.timeout  = 0.1
            self.ser.dtr      = False   # HARUS False sebelum open() → cegah Arduino reset
            self.ser.rts      = False
            self.ser.open()
            rospy.loginfo("[Control] Serial terbuka: %s @ %d baud (DTR=False)", port, baud)

            rospy.loginfo("[Control] Menunggu MCU boot (2s)...")
            rospy.sleep(2.0)

            self._send_arm_signal()

        except serial.SerialException as e:
            rospy.logerr("[Control] Gagal buka serial %s: %s", port, e)
            self.ser = None

        rospy.on_shutdown(self._shutdown)

        self._last_cmd_time = time.time()

        # Satu subscriber — path_planning DAN obstacle_avoidance
        # keduanya publish ke topik ini secara bergantian (obstacle_avoidance
        # hanya publish saat obstacle terdeteksi; path_planning berhenti saat itu).
        rospy.Subscriber('/autonomy/pathfollowing',
                         Twist, self._cb_cmd, queue_size=1)

        # Watchdog 10Hz: jika >0.5s tidak ada perintah → kirim Twist(0,0) → motor berhenti
        # Tidak mempengaruhi operasi normal (path_planning publish tiap 50ms << 500ms)
        rospy.Timer(rospy.Duration(0.1), self._watchdog_cb)

        rospy.loginfo("[Control] Siap menerima perintah dari /autonomy/pathfollowing")

    # ── Watchdog ────────────────────────────────────────────────────

    def _watchdog_cb(self, event):
        if time.time() - self._last_cmd_time > 0.5:
            self._send(Twist())   # linear.x=0, angular.z=0 → neutral PWM 1500/1500

    # ── Callback ────────────────────────────────────────────────────

    def _cb_cmd(self, msg):
        """Terima Twist dari path_planning ATAU obstacle_avoidance, langsung kirim.
        linear.x = kecepatan dalam m/s (diklem ke 0..max_speed_mps).
        angular.z = sudut kemudi dalam radian.
        """
        self._last_cmd_time = time.time()
        self._send(msg)

    # ── Helpers ─────────────────────────────────────────────────────

    def _send_arm_signal(self):
        """Kirim sinyal neutral (1500,1500) selama 2 detik untuk arming ESC.
        Banyak ESC butuh sinyal neutral yang stabil sebelum mau merespons throttle.
        """
        if self.ser is None or not self.ser.is_open:
            return
        neutral  = b'its'
        neutral += (1500).to_bytes(2, byteorder='little', signed=False)
        neutral += (1500).to_bytes(2, byteorder='little', signed=False)

        rospy.loginfo("[Control] ESC arming — kirim neutral selama 2 detik...")
        for i in range(40):          # 40 × 50ms = 2 detik sinyal stabil
            self.ser.write(neutral)
            time.sleep(0.05)
            if (i + 1) % 10 == 0:
                rospy.loginfo("[Control]   arming %d/%d ...", i + 1, 40)

        rospy.loginfo("[Control] ESC arming selesai ✓ — siap menerima throttle")

    def _shutdown(self):
        """Kirim stop sebelum node mati."""
        if self.ser and self.ser.is_open:
            try:
                stop  = b'its'
                stop += (1500).to_bytes(2, byteorder='little', signed=False)
                stop += (1500).to_bytes(2, byteorder='little', signed=False)
                self.ser.write(stop)
                self.ser.flush()
                self.ser.close()
                rospy.loginfo("[Control] Serial ditutup (stop dikirim)")
            except serial.SerialException:
                pass

    def speed_to_pwm(self, speed_mps):
        """Konversi setpoint kecepatan (m/s) ke PWM. Open-loop terkalibrasi lapangan.
        0 m/s      → 1500 (neutral, motor diam)
        max_speed  → fwd_max_pwm
        nilai lain → interpolasi linier dari fwd_min_pwm ke fwd_max_pwm
        """
        clamp = lambda x: max(min(x, 2000), 1000)
        speed_mps = max(0.0, min(speed_mps, self.max_speed_mps))
        if speed_mps < 0.001:
            return 1500
        pct = speed_mps / self.max_speed_mps
        return clamp(int(self.fwd_min_pwm + (self.fwd_max_pwm - self.fwd_min_pwm) * pct))

    def rad_to_pwm(self, rad):
        """Konversi sudut kemudi fisik (radians) ke PWM.
        rudder_max_rad = sudut fisik maksimum → full servo range (PWM 1000–2000).
        """
        clamp = lambda x: max(min(x, 2000), 1000)
        return clamp(1500 + int(-rad * 500 / self.rudder_max_rad))

    def _send(self, msg):
        """Konversi Twist → PWM dan kirim ke serial."""
        if self.ser is None or not self.ser.is_open:
            rospy.logwarn_throttle(5.0,
                "[Control] Serial tidak tersedia, skip perintah")
            return

        speed = self.speed_to_pwm(msg.linear.x)
        angle = self.rad_to_pwm(msg.angular.z)
        rospy.loginfo("[Control] Motor: %d, Rudder: %d  (spd=%.3f m/s ang=%.3f rad)",
                      speed, angle, msg.linear.x, msg.angular.z)

        try:
            data  = b'its'
            data += speed.to_bytes(2, byteorder='little', signed=False)
            data += angle.to_bytes(2, byteorder='little', signed=False)
            self.ser.write(data)
        except serial.SerialException as e:
            rospy.logerr("[Control] Serial exception: %s", e)
            try:
                self.ser.close()
                self.ser.dtr = False
                self.ser.open()
            except Exception:
                pass


def main():
    try:
        node = SteeringNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass

if __name__ == '__main__':
    main()
