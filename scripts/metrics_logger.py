#!/usr/bin/env python3
"""metrics_logger (node ketiga): pencatat metrik + visualisasi jalur.

- Publish nav_msgs/Path untuk lintasan odometri (/odom_path, frame odom) dan AMCL (/amcl_path, frame map)
  agar jalur robot terlihat di RViz (untuk screenshot Soal 4).
- Menghitung jarak tempuh, durasi misi, jarak rintangan terdekat selama misi, jumlah kejadian DANGER.
- Menyimpan ringkasan ke CSV saat node dimatikan.
"""
import csv
import math
import os

import rospy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, Path

from eas_5022231107.msg import ObstacleStatus, PatrolStatus


class MetricsLogger:
    def __init__(self):
        self.min_step = float(rospy.get_param("~path_min_step", 0.05))  # [m] jarak minimum antar titik Path
        self.summary_file = os.path.expanduser(
            rospy.get_param("~summary_file", "~/eas_results/metrics_summary.csv"))

        self.odom_path = Path()
        self.odom_path.header.frame_id = "odom"
        self.amcl_path = Path()
        self.amcl_path.header.frame_id = "map"
        self.odom_pub = rospy.Publisher("/odom_path", Path, queue_size=1, latch=True)
        self.amcl_pub = rospy.Publisher("/amcl_path", Path, queue_size=1, latch=True)

        self.distance = 0.0
        self.last_xy = None
        self.min_obstacle = float("inf")
        self.danger_events = 0
        self.prev_level = ObstacleStatus.SAFE
        self.t_start = None
        self.t_end = None
        self.patrol = None

        rospy.Subscriber("/odom", Odometry, self.odom_cb, queue_size=10)
        rospy.Subscriber("/amcl_pose", PoseWithCovarianceStamped, self.amcl_cb, queue_size=10)
        rospy.Subscriber("/obstacle_status", ObstacleStatus, self.obs_cb, queue_size=10)
        rospy.Subscriber("/patrol_status", PatrolStatus, self.patrol_cb, queue_size=10)
        rospy.on_shutdown(self.save_summary)

    def mission_active(self):
        return self.patrol is not None and self.patrol.state in ("RUNNING", "RETURNING_HOME")

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        if self.last_xy is not None:
            step = math.hypot(p.x - self.last_xy[0], p.y - self.last_xy[1])
            if step < self.min_step:
                return
            if self.mission_active():
                self.distance += step
        self.last_xy = (p.x, p.y)
        self.append(self.odom_path, msg.header, msg.pose.pose, self.odom_pub)

    def amcl_cb(self, msg):
        self.append(self.amcl_path, msg.header, msg.pose.pose, self.amcl_pub)

    def append(self, path, header, pose, pub):
        ps = PoseStamped()
        ps.header = header
        ps.pose = pose
        path.poses.append(ps)
        path.header.stamp = header.stamp
        pub.publish(path)

    def obs_cb(self, msg):
        if not self.mission_active():
            return
        if msg.valid:
            self.min_obstacle = min(self.min_obstacle, msg.min_distance)
        if msg.level == ObstacleStatus.DANGER and self.prev_level != ObstacleStatus.DANGER:
            self.danger_events += 1
        self.prev_level = msg.level

    def patrol_cb(self, msg):
        if self.t_start is None and msg.state in ("RUNNING", "RETURNING_HOME"):
            self.t_start = rospy.Time.now()
        if self.t_start is not None and self.t_end is None and msg.state in ("DONE", "STOPPED"):
            self.t_end = rospy.Time.now()
            rospy.loginfo("[metrics_logger] misi %s: jarak %.2f m, durasi %.1f s, rintangan terdekat %.2f m",
                          msg.state, self.distance, (self.t_end - self.t_start).to_sec(), self.min_obstacle)
        self.patrol = msg

    def save_summary(self):
        dur = (self.t_end - self.t_start).to_sec() if (self.t_start and self.t_end) else float("nan")
        row = {
            "state": self.patrol.state if self.patrol else "UNKNOWN",
            "reached": self.patrol.reached if self.patrol else 0,
            "failed": self.patrol.failed if self.patrol else 0,
            "distance_m": round(self.distance, 3),
            "duration_s": round(dur, 2),
            "min_obstacle_m": round(self.min_obstacle, 3),
            "danger_events": self.danger_events,
        }
        try:
            os.makedirs(os.path.dirname(self.summary_file), exist_ok=True)
            with open(self.summary_file, "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(row))
                w.writeheader()
                w.writerow(row)
            print("[metrics_logger] ringkasan disimpan ke %s: %s" % (self.summary_file, row))
        except OSError as e:
            print("[metrics_logger] gagal menyimpan ringkasan: %s" % e)


if __name__ == "__main__":
    rospy.init_node("metrics_logger")
    MetricsLogger()
    rospy.spin()
