#!/usr/bin/env python3
"""
metrics_logger (node ke-3: pencatat metrik + visualisasi jalur)
  Sub : /amcl_pose, /odom, /patrol_status, /obstacle_status, /cmd_vel
  Pub : /amcl_path, /odom_path (nav_msgs/Path) -> ditampilkan di RViz
Mencatat jarak tempuh, waktu, jarak rintangan minimum, dan kecepatan rata-rata per segmen patroli.
"""
import csv
import math
import os

import rospy
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from eas_5022241023.msg import PatrolStatus, ObstacleStatus


class MetricsLogger:
    def __init__(self):
        self.min_step = rospy.get_param("~path_min_step", 0.05)
        self.out_file = os.path.expanduser(
            rospy.get_param("~result_file", "~/eas_results/metrics_segments.csv"))

        self.amcl_path = Path()
        self.amcl_path.header.frame_id = "map"
        self.odom_path = Path()
        self.odom_path.header.frame_id = "odom"
        self.last_amcl = None
        self.last_odom = None
        self.odom_dist = 0.0         # jarak tempuh kumulatif dari odometri

        self.seg = None              # data segmen yang sedang berjalan
        self.rows = []
        self.min_obs = float("inf")
        self.cmd_count = 0

        self.pa = rospy.Publisher("/amcl_path", Path, queue_size=1, latch=True)
        self.po = rospy.Publisher("/odom_path", Path, queue_size=1, latch=True)
        rospy.Subscriber("/amcl_pose", PoseWithCovarianceStamped, self.amcl_cb)
        rospy.Subscriber("/odom", Odometry, self.odom_cb)
        rospy.Subscriber("/patrol_status", PatrolStatus, self.status_cb)
        rospy.Subscriber("/obstacle_status", ObstacleStatus, self.obs_cb)
        rospy.Subscriber("/cmd_vel", Twist, self.cmd_cb)
        rospy.on_shutdown(self.save)

    def amcl_cb(self, msg):
        p = msg.pose.pose
        if self.last_amcl is None or math.hypot(p.position.x - self.last_amcl[0],
                                                p.position.y - self.last_amcl[1]) > self.min_step:
            ps = PoseStamped(header=msg.header, pose=p)
            self.amcl_path.poses.append(ps)
            self.amcl_path.header.stamp = msg.header.stamp
            self.pa.publish(self.amcl_path)
            self.last_amcl = (p.position.x, p.position.y)

    def odom_cb(self, msg):
        p = msg.pose.pose
        x, y = p.position.x, p.position.y
        if self.last_odom is None:
            self.last_odom = (x, y)
            return
        d = math.hypot(x - self.last_odom[0], y - self.last_odom[1])
        if d > self.min_step:
            self.odom_dist += d
            self.last_odom = (x, y)
            self.odom_path.poses.append(PoseStamped(header=msg.header, pose=p))
            self.odom_path.header.stamp = msg.header.stamp
            self.po.publish(self.odom_path)

    def obs_cb(self, msg):
        if self.seg is not None:
            self.seg["min_obs"] = min(self.seg["min_obs"], msg.distance)
        self.min_obs = min(self.min_obs, msg.distance)

    def cmd_cb(self, msg):
        self.cmd_count += 1

    def status_cb(self, s):
        now = rospy.Time.now().to_sec()
        if s.state == "NAVIGATING" and (self.seg is None or self.seg["name"] != s.point_name):
            self.seg = {"name": s.point_name, "t0": now, "d0": self.odom_dist, "min_obs": float("inf")}
        elif s.state in ("REACHED", "FAILED") and self.seg is not None:
            dt = now - self.seg["t0"]
            dd = self.odom_dist - self.seg["d0"]
            row = [len(self.rows) + 1, self.seg["name"], s.state, round(dt, 2), round(dd, 3),
                   round(dd / dt, 3) if dt > 0 else 0.0, round(self.seg["min_obs"], 3)]
            self.rows.append(row)
            rospy.loginfo("[metrics_logger] %s %s: %.1f s, %.2f m, v_avg %.3f m/s, rintangan min %.2f m",
                          *[row[1], row[2], row[3], row[4], row[5], row[6]])
            self.seg = None
        elif s.state == "DONE":
            self.save()

    def save(self):
        if not self.rows:
            return
        d = os.path.dirname(self.out_file)
        if d and not os.path.isdir(d):
            os.makedirs(d)
        with open(self.out_file, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["no", "segmen_ke", "status", "waktu_s", "jarak_m", "v_avg_mps", "rintangan_min_m"])
            w.writerows(self.rows)
            w.writerow([])
            w.writerow(["total_jarak_odom_m", round(self.odom_dist, 3)])
            w.writerow(["rintangan_min_keseluruhan_m", round(self.min_obs, 3)])
            w.writerow(["jumlah_pesan_cmd_vel", self.cmd_count])
        rospy.loginfo("[metrics_logger] metrik disimpan ke %s", self.out_file)


if __name__ == "__main__":
    rospy.init_node("metrics_logger")
    MetricsLogger()
    rospy.spin()
