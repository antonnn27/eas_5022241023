#!/usr/bin/env python3
"""
safety_monitor
  Sub : /scan (sensor_msgs/LaserScan)
  Pub : /obstacle_status (eas_5022241023/ObstacleStatus)
        /obstacle_marker (visualization_msgs/Marker)  -> titik rintangan terdekat di RViz
Mencari jarak & sudut rintangan terdekat lalu mengklasifikasikan level bahaya.
"""
import math
import rospy
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker
from eas_5022241023.msg import ObstacleStatus


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def sector_of(angle):
    d = math.degrees(angle)
    if -45.0 <= d <= 45.0:
        return "FRONT"
    if 45.0 < d <= 135.0:
        return "LEFT"
    if -135.0 <= d < -45.0:
        return "RIGHT"
    return "BACK"


class SafetyMonitor:
    def __init__(self):
        self.warn_dist = rospy.get_param("~warning_distance", 0.35)
        self.danger_dist = rospy.get_param("~danger_distance", 0.18)
        self.pub = rospy.Publisher("/obstacle_status", ObstacleStatus, queue_size=10)
        self.mpub = rospy.Publisher("/obstacle_marker", Marker, queue_size=1)
        self.prev_level = ObstacleStatus.SAFE
        rospy.Subscriber("/scan", LaserScan, self.scan_cb, queue_size=1)
        rospy.loginfo("[safety_monitor] warn=%.2f m, danger=%.2f m", self.warn_dist, self.danger_dist)

    def scan_cb(self, scan):
        best_r, best_i = float("inf"), -1
        for i, r in enumerate(scan.ranges):
            if math.isnan(r) or math.isinf(r) or r < scan.range_min or r > scan.range_max:
                continue
            if r < best_r:
                best_r, best_i = r, i
        if best_i < 0:
            return  # tidak ada pembacaan valid

        angle = wrap(scan.angle_min + best_i * scan.angle_increment)
        if best_r < self.danger_dist:
            level = ObstacleStatus.DANGER
        elif best_r < self.warn_dist:
            level = ObstacleStatus.WARNING
        else:
            level = ObstacleStatus.SAFE

        msg = ObstacleStatus()
        msg.header = scan.header
        msg.distance = best_r
        msg.angle = angle
        msg.angle_deg = math.degrees(angle)
        msg.sector = sector_of(angle)
        msg.level = level
        self.pub.publish(msg)

        if level != self.prev_level:
            names = ["AMAN", "WASPADA", "BAHAYA"]
            rospy.loginfo("[safety_monitor] %s -> %s (%.2f m, %.0f deg, %s)",
                          names[self.prev_level], names[level], best_r, msg.angle_deg, msg.sector)
            self.prev_level = level

        m = Marker()
        m.header = scan.header  # frame base_scan
        m.ns, m.id, m.type, m.action = "nearest_obstacle", 0, Marker.SPHERE, Marker.ADD
        m.pose.position.x = best_r * math.cos(angle)
        m.pose.position.y = best_r * math.sin(angle)
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.08
        m.color.a = 1.0
        m.color.r, m.color.g, m.color.b = [(0, 1, 0), (1, 0.6, 0), (1, 0, 0)][level]
        self.mpub.publish(m)


if __name__ == "__main__":
    rospy.init_node("safety_monitor")
    SafetyMonitor()
    rospy.spin()
