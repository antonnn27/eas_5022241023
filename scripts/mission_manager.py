#!/usr/bin/env python3
"""
mission_manager
  Action client : move_base (move_base_msgs/MoveBaseAction)
  Service server: /start_patrol (eas_5022241023/StartPatrol)
  Sub : /amcl_pose (geometry_msgs/PoseWithCovarianceStamped), /obstacle_status
  Pub : /patrol_status (eas_5022241023/PatrolStatus)

Titik patroli dibaca dari parameter ~patrol_points (config/patrol_points.yaml),
atau dari request service /start_patrol. Tidak ada titik yang di-hardcode.
"""
import csv
import math
import os
import threading

import rospy
import actionlib
from actionlib_msgs.msg import GoalStatus
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from geometry_msgs.msg import PoseWithCovarianceStamped
from tf.transformations import quaternion_from_euler, euler_from_quaternion

from eas_5022241023.msg import ObstacleStatus, PatrolStatus
from eas_5022241023.srv import StartPatrol, StartPatrolResponse

STATE_NAMES = {GoalStatus.SUCCEEDED: "SUCCEEDED", GoalStatus.ABORTED: "ABORTED",
               GoalStatus.REJECTED: "REJECTED", GoalStatus.PREEMPTED: "PREEMPTED",
               GoalStatus.LOST: "LOST", GoalStatus.ACTIVE: "ACTIVE", GoalStatus.PENDING: "PENDING"}


class MissionManager:
    def __init__(self):
        self.frame_id = rospy.get_param("~frame_id", "map")
        self.goal_timeout = rospy.get_param("~goal_timeout", 150.0)
        self.max_retries = rospy.get_param("~max_retries", 1)
        self.return_home = rospy.get_param("~return_home", True)
        self.auto_start = rospy.get_param("~auto_start", False)
        self.start_delay = rospy.get_param("~start_delay", 5.0)
        self.result_file = os.path.expanduser(
            rospy.get_param("~result_file", "~/eas_results/patrol_result.csv"))

        self.lock = threading.Lock()
        self.pending = None          # (points, return_home) menunggu dieksekusi
        self.running = False
        self.pose = None             # (x, y, yaw) dari AMCL
        self.idx, self.total, self.cur = 0, 0, None

        self.status_pub = rospy.Publisher("/patrol_status", PatrolStatus, queue_size=10, latch=True)
        rospy.Subscriber("/amcl_pose", PoseWithCovarianceStamped, self.pose_cb)
        rospy.Subscriber("/obstacle_status", ObstacleStatus, self.obs_cb)

        self.client = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        rospy.loginfo("[mission_manager] menunggu action server move_base ...")
        self.client.wait_for_server()
        rospy.loginfo("[mission_manager] move_base siap.")

        rospy.Service("/start_patrol", StartPatrol, self.handle_start)
        self.publish_status("IDLE")

        if self.auto_start:
            rospy.loginfo("[mission_manager] auto_start: mulai dalam %.1f s", self.start_delay)
            rospy.sleep(self.start_delay)
            pts = self.points_from_param()
            if pts:
                self.pending = (pts, self.return_home)

    # ---------- callbacks ----------
    def pose_cb(self, msg):
        p = msg.pose.pose
        q = p.orientation
        yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
        self.pose = (p.position.x, p.position.y, yaw)

    def obs_cb(self, msg):
        if self.running and msg.level == ObstacleStatus.DANGER:
            rospy.logwarn_throttle(2.0, "[mission_manager] rintangan dekat %.2f m di %s",
                                   msg.distance, msg.sector)

    def handle_start(self, req):
        with self.lock:
            if self.running or self.pending:
                return StartPatrolResponse(False, "Misi sedang berjalan", 0)
            if len(req.xs) == 0:
                pts = self.points_from_param()
                src = "parameter/YAML"
            else:
                n = len(req.xs)
                if not (len(req.ys) == n and len(req.yaws_deg) in (0, n) and len(req.names) in (0, n)):
                    return StartPatrolResponse(False, "Panjang array tidak sama", 0)
                pts = []
                for i in range(n):
                    pts.append({"name": req.names[i] if req.names else "P%d" % (i + 1),
                                "x": req.xs[i], "y": req.ys[i],
                                "yaw": math.radians(req.yaws_deg[i]) if req.yaws_deg else 0.0})
                src = "request service"
            if not pts:
                return StartPatrolResponse(False, "Daftar titik kosong", 0)
            self.pending = (pts, req.return_home or self.return_home)
        return StartPatrolResponse(True, "Patroli dimulai (%d titik dari %s)" % (len(pts), src), len(pts))

    # ---------- helpers ----------
    def points_from_param(self):
        raw = rospy.get_param("~patrol_points", [])
        pts = []
        for i, p in enumerate(raw):
            pts.append({"name": str(p.get("name", "P%d" % (i + 1))),
                        "x": float(p["x"]), "y": float(p["y"]),
                        "yaw": math.radians(float(p.get("yaw_deg", 0.0)))})
        if not pts:
            rospy.logerr("[mission_manager] ~patrol_points kosong! cek config/patrol_points.yaml")
        return pts

    def home_point(self):
        h = rospy.get_param("~home", None)
        if h:
            return {"name": "HOME", "x": float(h["x"]), "y": float(h["y"]),
                    "yaw": math.radians(float(h.get("yaw_deg", 0.0)))}
        if self.pose:
            return {"name": "HOME", "x": self.pose[0], "y": self.pose[1], "yaw": self.pose[2]}
        return None

    def publish_status(self, state, elapsed=0.0):
        s = PatrolStatus()
        s.header.stamp = rospy.Time.now()
        s.header.frame_id = self.frame_id
        s.state, s.index, s.total, s.elapsed = state, self.idx, self.total, elapsed
        if self.cur:
            s.point_name = self.cur["name"]
            s.target_x, s.target_y, s.target_yaw = self.cur["x"], self.cur["y"], self.cur["yaw"]
        self.status_pub.publish(s)

    def make_goal(self, p):
        g = MoveBaseGoal()
        g.target_pose.header.frame_id = self.frame_id
        g.target_pose.header.stamp = rospy.Time.now()
        g.target_pose.pose.position.x = p["x"]
        g.target_pose.pose.position.y = p["y"]
        q = quaternion_from_euler(0.0, 0.0, p["yaw"])
        o = g.target_pose.pose.orientation
        o.x, o.y, o.z, o.w = q
        return g

    def go_to(self, p):
        """Kirim goal, tunggu hasil. Return (berhasil, status_str, durasi, percobaan)."""
        t0 = rospy.Time.now()
        for attempt in range(1, self.max_retries + 2):
            self.client.send_goal(self.make_goal(p))
            start = rospy.Time.now()
            rate = rospy.Rate(2)
            finished = False
            while not rospy.is_shutdown():
                el = (rospy.Time.now() - start).to_sec()
                self.publish_status("NAVIGATING", el)
                if self.client.wait_for_result(rospy.Duration(0.01)):
                    finished = True
                    break
                if el > self.goal_timeout:
                    break
                rate.sleep()
            if not finished:
                self.client.cancel_goal()
                st = "TIMEOUT"
            else:
                code = self.client.get_state()
                st = STATE_NAMES.get(code, str(code))
                if code == GoalStatus.SUCCEEDED:
                    return True, st, (rospy.Time.now() - t0).to_sec(), attempt
            rospy.logwarn("[mission_manager] %s gagal (%s), percobaan %d", p["name"], st, attempt)
        return False, st, (rospy.Time.now() - t0).to_sec(), attempt

    def run_mission(self, points, ret_home):
        self.running = True
        route = list(points)
        if ret_home:
            h = self.home_point()
            if h:
                route.append(h)
            else:
                rospy.logwarn("[mission_manager] pose HOME belum diketahui, tidak kembali ke awal")
        self.total = len(route)
        results = []
        t_mission = rospy.Time.now()
        rospy.loginfo("[mission_manager] MULAI patroli: %s", " -> ".join(p["name"] for p in route))

        for i, p in enumerate(route):
            if rospy.is_shutdown():
                break
            self.idx, self.cur = i, p
            rospy.loginfo("[mission_manager] (%d/%d) menuju %s (%.2f, %.2f, %.0f deg)",
                          i + 1, self.total, p["name"], p["x"], p["y"], math.degrees(p["yaw"]))
            ok, st, dur, tries = self.go_to(p)
            final = self.pose if self.pose else (float("nan"),) * 3
            err = math.hypot(final[0] - p["x"], final[1] - p["y"])
            self.publish_status("REACHED" if ok else "FAILED", dur)
            rospy.loginfo("[mission_manager] %s: %s (%.1f s, error posisi %.3f m)",
                          p["name"], "TERCAPAI" if ok else "GAGAL", dur, err)
            results.append([i + 1, p["name"], p["x"], p["y"], math.degrees(p["yaw"]),
                            "TERCAPAI" if ok else "GAGAL", st, tries, round(dur, 2),
                            round(final[0], 3), round(final[1], 3), round(math.degrees(final[2]), 1),
                            round(err, 3)])

        total_t = (rospy.Time.now() - t_mission).to_sec()
        self.publish_status("DONE", total_t)
        self.save_results(results, total_t)
        n_ok = sum(1 for r in results if r[5] == "TERCAPAI")
        rospy.loginfo("[mission_manager] SELESAI: %d/%d titik tercapai, total %.1f s",
                      n_ok, len(results), total_t)
        self.running = False

    def save_results(self, rows, total_t):
        d = os.path.dirname(self.result_file)
        if d and not os.path.isdir(d):
            os.makedirs(d)
        with open(self.result_file, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["no", "nama", "x_target", "y_target", "yaw_target_deg", "status",
                        "status_move_base", "percobaan", "durasi_s",
                        "x_akhir", "y_akhir", "yaw_akhir_deg", "error_posisi_m"])
            w.writerows(rows)
            w.writerow([])
            w.writerow(["total_waktu_misi_s", round(total_t, 2)])
        rospy.loginfo("[mission_manager] hasil disimpan ke %s", self.result_file)

    def spin(self):
        r = rospy.Rate(5)
        while not rospy.is_shutdown():
            job = None
            with self.lock:
                if self.pending and not self.running:
                    job, self.pending = self.pending, None
            if job:
                self.run_mission(*job)
            r.sleep()


if __name__ == "__main__":
    rospy.init_node("mission_manager")
    MissionManager().spin()
