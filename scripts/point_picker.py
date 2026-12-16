#!/usr/bin/env python3
"""
point_picker (alat bantu, bukan bagian misi)
Klik tool "Publish Point" di RViz pada peta -> node ini mencetak baris YAML
yang bisa langsung disalin ke config/patrol_points.yaml.
"""
import rospy
from geometry_msgs.msg import PointStamped

count = [0]


def cb(msg):
    count[0] += 1
    print("  - {name: P%d, x: %.2f, y: %.2f, yaw_deg: 0.0}   # frame %s"
          % (count[0], msg.point.x, msg.point.y, msg.header.frame_id), flush=True)


if __name__ == "__main__":
    rospy.init_node("point_picker")
    rospy.Subscriber("/clicked_point", PointStamped, cb)
    print("Klik 'Publish Point' di RViz lalu klik di peta. Salin baris di bawah ke patrol_points.yaml:")
    print("patrol_points:")
    rospy.spin()
