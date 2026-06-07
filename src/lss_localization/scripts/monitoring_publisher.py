#!/usr/bin/env python3
"""
Telemetry Publisher Node
========================
Aggregates MAVROS sensor data into a single JSON topic for the web dashboard.

Published topic:
  /telemetry/nav_status  (std_msgs/String)  — JSON with:
      sog, cog, heading, ground_speed, roll, pitch, yaw

Subscribed topics (MAVROS):
  /mavros/global_position/compass_hdg   (std_msgs/Float64)
  /mavros/global_position/raw/gps_vel   (geometry_msgs/TwistStamped)
  /mavros/imu/data                      (sensor_msgs/Imu)
  /mavros/global_position/global        (sensor_msgs/NavSatFix)
  /mavros/vfr_hud                       (mavros_msgs/VFR_HUD)
"""

import rospy
import json
import math
import numpy as np
from std_msgs.msg import String, Float64
from sensor_msgs.msg import Imu, NavSatFix
from geometry_msgs.msg import TwistStamped

# Try importing mavros_msgs, fallback gracefully
try:
    from mavros_msgs.msg import VFR_HUD
    HAS_VFR_HUD = True
except ImportError:
    HAS_VFR_HUD = False
    rospy.logwarn("mavros_msgs not found, VFR_HUD will not be used")


class TelemetryPublisher:
    def __init__(self):
        rospy.init_node('telemetry_publisher', anonymous=False)

        # ----- Internal state -----
        self.heading = 0.0       # degrees, 0-360, compass heading
        self.roll = 0.0          # degrees
        self.pitch = 0.0         # degrees
        self.yaw = 0.0           # degrees (-180 to 180)
        self.sog = 0.0           # m/s  Speed Over Ground
        self.cog = 0.0           # degrees, Course Over Ground
        self.ground_speed = 0.0  # m/s  (horizontal ground speed)

        # Store velocity components for COG calculation
        self.vel_east = 0.0
        self.vel_north = 0.0

        # CTE dari path_planning.py
        self.cte = 0.0

        # Mode navigasi dari path_planning.py (GLOBAL / LMPC_AVOID / LMPC_RETURN)
        self.nav_mode = 'GLOBAL'

        # ----- Publisher -----
        self.pub = rospy.Publisher(
            '/telemetry/nav_status', String, queue_size=10)

        # ----- Subscribers -----
        # Compass heading (0-360 degrees)
        rospy.Subscriber(
            '/mavros/global_position/compass_hdg',
            Float64, self.compass_cb)

        # GPS velocity (NED frame)
        rospy.Subscriber(
            '/mavros/global_position/raw/gps_vel',
            TwistStamped, self.gps_vel_cb)

        # Also try /mavros/local_position/velocity_body as fallback
        rospy.Subscriber(
            '/mavros/local_position/velocity_local',
            TwistStamped, self.local_vel_cb)

        # IMU data (orientation as quaternion)
        rospy.Subscriber('/mavros/imu/data', Imu, self.imu_cb)

        # VFR_HUD (contains ground speed, heading, airspeed etc.)
        if HAS_VFR_HUD:
            rospy.Subscriber('/mavros/vfr_hud', VFR_HUD, self.vfr_hud_cb)

        # CTE dari path_planning.py (dihitung di sana, di-publish ke /usv/cte)
        rospy.Subscriber('/usv/cte', Float64, self.cte_cb)

        # Mode navigasi dari path_planning.py (GLOBAL / LMPC_AVOID / LMPC_RETURN)
        rospy.Subscriber('/autonomy/mission_manager/mode', String, self.mode_cb)

        # Sumber posisi: GPS / DR / DR_uncertain
        self.pos_source = 'GPS'
        rospy.Subscriber('/usv/pos_source', String, self.pos_source_cb)

        # Data kontroler dari path_planning.py (hardware mode)
        # psi_d, psi_e, rudder_deg, target_v, goal_dist, obs_dist, dr_active
        self.psi_d_deg  = 0.0
        self.psi_e_deg  = 0.0
        self.rudder_deg = 0.0
        self.target_v   = 0.0
        self.goal_dist  = 0.0
        self.obs_dist   = 999.0
        self.dr_active  = False
        rospy.Subscriber('/usv/ctrl_state', String, self.ctrl_state_cb)

        # Publish at 10 Hz
        self.rate = rospy.get_param('~rate', 10)
        self.timer = rospy.Timer(
            rospy.Duration(1.0 / self.rate), self.publish_telemetry)

        rospy.loginfo("Telemetry publisher started at %d Hz", self.rate)

    # ------------------------------------------------------------------ #
    #  Callbacks                                                          #
    # ------------------------------------------------------------------ #

    def compass_cb(self, msg):
        """Compass heading in degrees 0-360."""
        self.heading = msg.data

    def gps_vel_cb(self, msg):
        """GPS velocity — compute SOG and COG from velocity components."""
        vx = msg.twist.linear.x  # East
        vy = msg.twist.linear.y  # North
        vz = msg.twist.linear.z  # Up

        self.vel_east = vx
        self.vel_north = vy

        # SOG = horizontal speed magnitude
        self.sog = math.sqrt(vx ** 2 + vy ** 2)

        # COG = direction of travel (degrees, 0 = North, CW positive)
        if self.sog > 0.1:  # Only meaningful above threshold
            cog_rad = math.atan2(vx, vy)  # atan2(east, north)
            self.cog = math.degrees(cog_rad) % 360
        # else keep previous COG

    def local_vel_cb(self, msg):
        """Local velocity fallback — compute ground speed."""
        vx = msg.twist.linear.x
        vy = msg.twist.linear.y
        self.ground_speed = math.sqrt(vx ** 2 + vy ** 2)

    def imu_cb(self, msg):
        """IMU orientation quaternion → roll, pitch, yaw."""
        q = msg.orientation
        roll, pitch, yaw = self.quaternion_to_euler(q.x, q.y, q.z, q.w)
        self.roll = math.degrees(roll)
        self.pitch = math.degrees(pitch)
        self.yaw = math.degrees(yaw)

    def vfr_hud_cb(self, msg):
        """VFR HUD gives a ready-made groundspeed and heading."""
        self.ground_speed = msg.groundspeed
        self.heading = msg.heading

    def cte_cb(self, msg):
        """CTE dari path_planning.py."""
        self.cte = msg.data

    def mode_cb(self, msg):
        """Mode navigasi dari path_planning.py (GLOBAL/LMPC_AVOID/LMPC_RETURN)."""
        self.nav_mode = msg.data

    def pos_source_cb(self, msg):
        """Sumber posisi: GPS / DR / DR_uncertain."""
        self.pos_source = msg.data

    def ctrl_state_cb(self, msg):
        """Data kontroler dari path_planning.py: psi_d, psi_e, rudder, dll."""
        try:
            d = json.loads(msg.data)
            self.psi_d_deg  = d.get('psi_d_deg',  0.0)
            self.psi_e_deg  = d.get('psi_e_deg',  0.0)
            self.rudder_deg = d.get('rudder_deg', 0.0)
            self.target_v   = d.get('target_v',   0.0)
            self.goal_dist  = d.get('goal_dist',  0.0)
            self.obs_dist   = d.get('obs_dist',   999.0)
            self.dr_active  = d.get('dr_active',  False)
        except Exception:
            pass

    # ------------------------------------------------------------------ #
    #  Helpers                                                            #
    # ------------------------------------------------------------------ #

    @staticmethod
    def quaternion_to_euler(x, y, z, w):
        """Convert quaternion to euler angles (roll, pitch, yaw) in radians."""
        # Roll (x-axis rotation)
        sinr_cosp = 2.0 * (w * x + y * z)
        cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        # Pitch (y-axis rotation)
        sinp = 2.0 * (w * y - z * x)
        if abs(sinp) >= 1:
            pitch = math.copysign(math.pi / 2, sinp)
        else:
            pitch = math.asin(sinp)

        # Yaw (z-axis rotation)
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        return roll, pitch, yaw

    # ------------------------------------------------------------------ #
    #  Publisher                                                          #
    # ------------------------------------------------------------------ #

    def publish_telemetry(self, event):
        """Publish an aggregated JSON string at fixed rate."""
        # Use ground_speed from VFR_HUD if available, else SOG
        gs = self.ground_speed if self.ground_speed > 0 else self.sog

        # Surge & sway: rotate NED velocity into body frame using compass heading
        # surge = forward/backward (along bow), sway = lateral (port/starboard)
        h_rad = math.radians(self.heading)
        surge = self.vel_north * math.cos(h_rad) + self.vel_east * math.sin(h_rad)
        sway  = -self.vel_north * math.sin(h_rad) + self.vel_east * math.cos(h_rad)

        data = {
            'sog':          round(self.sog, 2),
            'cog':          round(self.cog, 1),
            'heading':      round(self.heading, 1),
            'ground_speed': round(gs, 2),
            'surge':        round(surge, 3),
            'sway':         round(sway, 3),
            'cte':          round(self.cte, 3),
            'roll':         round(self.roll, 1),
            'pitch':        round(self.pitch, 1),
            'yaw':          round(self.yaw, 1),
            'mode':         self.nav_mode,      # GLOBAL / LMPC_AVOID / LMPC_RETURN
            'pos_source':   self.pos_source,    # GPS / DR / DR_uncertain
            # Data kontroler dari path_planning.py via /usv/ctrl_state
            'psi_d_deg':    self.psi_d_deg,     # desired heading ILOS (°)
            'psi_e_deg':    self.psi_e_deg,     # heading error (°), wrap ±180°
            'rudder_deg':   self.rudder_deg,    # perintah kemudi (°), maks ±40°
            'target_v':     self.target_v,      # target kecepatan (m/s)
            'goal_dist':    round(self.goal_dist, 2),  # jarak ke WP target (m)
            'obs_dist':     self.obs_dist,      # jarak ke obstacle terdekat (m)
            'dr_active':    self.dr_active,     # dead reckoning aktif
        }

        msg = String()
        msg.data = json.dumps(data)
        self.pub.publish(msg)


def main():
    try:
        node = TelemetryPublisher()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass


if __name__ == '__main__':
    main()
