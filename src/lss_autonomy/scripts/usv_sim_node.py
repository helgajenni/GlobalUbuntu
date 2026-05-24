#!/usr/bin/env python3
"""
USV Web-UI Simulator
====================
Pengganti boat_tf.py + differential_control.py untuk simulasi tanpa hardware.
"""
import rospy
import math
from geometry_msgs.msg import Twist, Point
from std_msgs.msg import Float64
from visualization_msgs.msg import Marker, MarkerArray


class USVSimNode:
    def __init__(self):
        rospy.init_node('usv_sim_node', anonymous=False)

        start = rospy.get_param('/mission/start', [0.0, 0.0])
        self.x   = float(start[0])
        self.y   = float(start[1])
        self.yaw = 0.0

        self.speed     = 0.0
        self.yaw_error = 0.0
        self.last_cmd_time = None          # None = belum terima command apapun

        self.K_yaw = rospy.get_param('~K_yaw', 1.2)
        self.dt    = rospy.get_param('~dt',    0.05)   # 20 Hz
        self.CMD_TIMEOUT = 0.5             # detik tanpa command → berhenti

        self.Ls = rospy.get_param('/usv/L', 1.6)
        self.Bs = rospy.get_param('/usv/B', 0.4)

        self.trail = []                    # jejak posisi untuk RViz

        self.pose_pub  = rospy.Publisher('/tf_simple/pose', Point,       queue_size=10)
        self.yaw_pub   = rospy.Publisher('/tf_simple/yaw',  Float64,     queue_size=10)
        self.marker_pub = rospy.Publisher('/usv_sim/markers', MarkerArray, queue_size=10)

        rospy.Subscriber('/autonomy/pathfollowing', Twist, self.cmd_cb, queue_size=10)
        rospy.Timer(rospy.Duration(self.dt), self.update)

        rospy.loginfo(f"[USVSim] Start: ({self.x:.2f}, {self.y:.2f}), K_yaw={self.K_yaw}")

    def cmd_cb(self, msg):
        self.last_cmd_time = rospy.Time.now()
        self.speed     = max(0.0, msg.linear.x)
        self.yaw_error = msg.angular.z

    def update(self, event):
        # Berhenti jika tidak ada command masuk (mission selesai / belum mulai)
        if self.last_cmd_time is not None:
            elapsed = (rospy.Time.now() - self.last_cmd_time).to_sec()
            if elapsed > self.CMD_TIMEOUT:
                self.speed = 0.0

        if self.speed > 0.0:
            yaw_rate = self.K_yaw * self.yaw_error
            self.yaw = (self.yaw + yaw_rate * self.dt + math.pi) % (2 * math.pi) - math.pi
            self.x  += self.speed * math.cos(self.yaw) * self.dt
            self.y  += self.speed * math.sin(self.yaw) * self.dt
            self.trail.append((self.x, self.y))
            if len(self.trail) > 2000:
                self.trail.pop(0)

        pose_msg   = Point()
        pose_msg.x = self.x
        pose_msg.y = self.y
        self.pose_pub.publish(pose_msg)

        yaw_msg      = Float64()
        yaw_msg.data = self.yaw
        self.yaw_pub.publish(yaw_msg)

        self._publish_markers()

    def _publish_markers(self):
        ma = MarkerArray()
        now = rospy.Time.now()

        # — Kapal (kotak) —
        boat = Marker()
        boat.header.frame_id = 'map'
        boat.header.stamp    = now
        boat.ns = 'usv'; boat.id = 0
        boat.type   = Marker.CUBE
        boat.action = Marker.ADD
        boat.pose.position.x = self.x
        boat.pose.position.y = self.y
        boat.pose.position.z = 0.1
        # Orientasi dari yaw
        boat.pose.orientation.z = math.sin(self.yaw / 2)
        boat.pose.orientation.w = math.cos(self.yaw / 2)
        boat.scale.x = self.Ls; boat.scale.y = self.Bs; boat.scale.z = 0.2
        boat.color.r = 0.0; boat.color.g = 0.5; boat.color.b = 1.0; boat.color.a = 1.0
        ma.markers.append(boat)

        # — Jejak posisi —
        if len(self.trail) >= 2:
            trail = Marker()
            trail.header.frame_id = 'map'
            trail.header.stamp    = now
            trail.ns = 'trail'; trail.id = 1
            trail.type   = Marker.LINE_STRIP
            trail.action = Marker.ADD
            trail.scale.x = 0.1
            trail.color.r = 0.0; trail.color.g = 0.8; trail.color.b = 0.3; trail.color.a = 0.6
            for px, py in self.trail:
                p = Point(); p.x = px; p.y = py; p.z = 0.0
                trail.points.append(p)
            ma.markers.append(trail)

        self.marker_pub.publish(ma)


def main():
    try:
        USVSimNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass


if __name__ == '__main__':
    main()
