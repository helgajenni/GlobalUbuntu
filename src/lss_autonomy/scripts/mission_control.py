#!/usr/bin/env python
import rospy
import numpy as np
import json
from nav_msgs.msg import Path
from geometry_msgs.msg import Twist, Point
from std_msgs.msg import Float64, String, Bool


class PathFollower:
    def __init__(self):
        self.path_idx = 0
        self.path_idx_before = 0
        self.path = None
        self.current_pos = Point()
        self.current_yaw = 0.0
        self.waypoint_threshold = 2.0
        self.distance_to_wp = 0.0
        self.last_reached_wp = None  # dict, dikonsumsi oleh MissionManagerNode lalu di-clear

        rospy.Subscriber('/tf_simple/pose', Point, self.pose_callback)
        rospy.Subscriber('/tf_simple/yaw', Float64, self.yaw_callback)
    
    def pose_callback(self, msg):
        self.current_pos = msg
    
    def yaw_callback(self, msg):
        self.current_yaw = msg.data
    
    def set_path(self, path):
        self.path = path
        self.path_idx = 0
    
    def is_arrived_last_WP(self):
        if self.path is None or len(self.path.poses) == 0:
            return False
        return self.path_idx >= len(self.path.poses)
    
    def update(self):
        if self.path is None or len(self.path.poses) == 0:
            return 0.0
        
        if self.is_arrived_last_WP():
            return 0.0
        
        target = self.path.poses[self.path_idx].pose.position
        
        dx = target.x - self.current_pos.x
        dy = target.y - self.current_pos.y
        distance = np.sqrt(dx**2 + dy**2)
        self.distance_to_wp = distance

        if distance < self.waypoint_threshold:
            self.last_reached_wp = {
                'wp_index': self.path_idx + 1,
                'target_x': round(float(target.x), 3),
                'target_y': round(float(target.y), 3),
                'actual_x': round(float(self.current_pos.x), 3),
                'actual_y': round(float(self.current_pos.y), 3),
                'error_x':  round(float(self.current_pos.x - target.x), 3),
                'error_y':  round(float(self.current_pos.y - target.y), 3),
                'error_dist': round(float(distance), 3),
                'timestamp': rospy.Time.now().to_sec(),
            }
            self.path_idx += 1
            rospy.loginfo(
                f"Reached WP {self.path_idx}/{len(self.path.poses)} | "
                f"actual=({self.current_pos.x:.2f}, {self.current_pos.y:.2f}) "
                f"target=({target.x:.2f}, {target.y:.2f}) dist={distance:.2f}m"
            )
            if self.is_arrived_last_WP():
                return 0.0
            target = self.path.poses[self.path_idx].pose.position
            dx = target.x - self.current_pos.x
            dy = target.y - self.current_pos.y
        
        desired_yaw = np.arctan2(dy, dx)
        error = desired_yaw - self.current_yaw
        
        while error > np.pi:
            error -= 2 * np.pi
        while error < -np.pi:
            error += 2 * np.pi
        
        return error


class MissionManagerNode:
    def __init__(self):
        rospy.init_node('mission_manager_node', anonymous=False)
        
        self.path_subscriber = rospy.Subscriber('/waypoints/mission_1/in', Path, self.cb_path, queue_size=10)
        self.cmd_sub = rospy.Subscriber('/autonomy/mission_manager/state_cmd', String, self.cmd_cb, queue_size=10)
        self.obstacle_sub = rospy.Subscriber('/autonomy/obstacle_status', Bool, self.obstacle_cb, queue_size=10)
        self.speed_sub = rospy.Subscriber('/autonomy/mission_manager/speed', Float64, self.speed_cb, queue_size=10)     
        
        self.err_pub = rospy.Publisher('/autonomy/mission_manager/error', Float64, queue_size=1)
        self.trg_pub = rospy.Publisher('/autonomy/mission_manager/target', Float64, queue_size=1)
        self.pub = rospy.Publisher('/autonomy/pathfollowing', Twist, queue_size=1)
        self.state_pub = rospy.Publisher('/autonomy/mission_manager/state', String, queue_size=1)
        self.mode_pub = rospy.Publisher('/autonomy/mission_manager/mode', String, queue_size=1)
        self.dist_pub = rospy.Publisher('/autonomy/mission_manager/distance_to_wp', Float64, queue_size=1)
        self.wp_reached_pub = rospy.Publisher('/autonomy/mission_manager/wp_reached', String, queue_size=10)
        
        self.is_started = False
        self.obstacle_detected = False
        self.speed = 0.0
        self.path_follower = PathFollower()
        self.error = 0.0
        
        self.timer = rospy.Timer(rospy.Duration(1.0 / 15.0), self.update)
    
    def obstacle_cb(self, msg):
        self.obstacle_detected = msg.data
        if self.obstacle_detected:
            rospy.logwarn_throttle(2.0, "Obstacle detected - switching to avoidance mode")
    
    def speed_cb(self, msg):
        self.speed = msg.data
        rospy.loginfo(f"Speed updated to: {self.speed}")
        
    def cmd_cb(self, msg):
        cmd = msg.data
        if cmd == 'start':
            self.is_started = True
        elif cmd == 'stop':
            self.is_started = False
        elif cmd == 'restart':
            self.restart()
            
        state_msg = String()
        state_msg.data = 'running' if self.is_started else 'stopped'
        self.state_pub.publish(state_msg)

    def restart(self):
        self.path_follower.path_idx = 1
        self.path_follower.path_idx_before = 0
        rospy.loginfo("Mission Restart")
    
    def update(self, event):
        if not self.is_started:
            return
        
        # Priority: Obstacle avoidance > Path following
        # Saat obstacle terdeteksi, mission_control DIAM (tidak publish ke motor)
        # obstacle_avoidance.py yang langsung mengendalikan motor via /autonomy/pathfollowing
        if self.obstacle_detected: # changed
            mode_msg = String()
            mode_msg.data = 'vision'
            self.mode_pub.publish(mode_msg)
            return
        
        # Publish GPS mode
        mode_msg = String()
        mode_msg.data = 'gps'
        self.mode_pub.publish(mode_msg)
        
        if self.path_follower.is_arrived_last_WP():
            rospy.loginfo('Mission Finished')
            self.is_started = False
        else:
            self.error = self.path_follower.update()
            msg = Twist()
            msg.linear.x = self.speed
            msg.angular.z = self.error
            self.pub.publish(msg)

            err = Float64()
            err.data = self.error
            self.err_pub.publish(err)
            err.data = 0.0
            self.trg_pub.publish(err)

            dist_msg = Float64()
            dist_msg.data = self.path_follower.distance_to_wp
            self.dist_pub.publish(dist_msg)

            if self.path_follower.last_reached_wp is not None:
                wp_msg = String()
                wp_msg.data = json.dumps(self.path_follower.last_reached_wp)
                self.wp_reached_pub.publish(wp_msg)
                self.path_follower.last_reached_wp = None
    
    def cb_path(self, msg):
        self.path_follower.set_path(msg)
        self.path_follower.path_idx_before = 0
        rospy.loginfo('Path Received')


def main():
    try:
        node = MissionManagerNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass

if __name__ == "__main__":
    main()



# if self.obstacle_detected and self.obstacle_cmd is not None:
#             self.pub.publish(self.obstacle_cmd)