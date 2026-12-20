#!/usr/bin/env python3
"""safety_monitor: subscribe /scan, publish rintangan terdekat ke /obstacle_status (eas_5022231107/ObstacleStatus).

Node ini hanya memantau (persepsi). Ia TIDAK menulis /cmd_vel agar tidak bertabrakan dengan
local planner move_base; penghindaran rintangan tetap dilakukan move_base lewat costmap.
"""
import math

import rospy
from sensor_msgs.msg import LaserScan

from eas_5022231107.msg import ObstacleStatus


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


class SafetyMonitor:
    def __init__(self):
        self.warn_dist = float(rospy.get_param("~warning_distance", 0.50))
        self.danger_dist = float(rospy.get_param("~danger_distance", 0.25))
        self.front_half = math.radians(float(rospy.get_param("~front_half_angle_deg", 30.0)))
        self.pub = rospy.Publisher("/obstacle_status", ObstacleStatus, queue_size=10)
        rospy.Subscriber("/scan", LaserScan, self.scan_cb, queue_size=1)
        self.last_level = None
        rospy.loginfo("[safety_monitor] warning=%.2f m, danger=%.2f m", self.warn_dist, self.danger_dist)

    def scan_cb(self, scan):
        out = ObstacleStatus()
        out.header = scan.header  # frame base_scan, stamp dari scan
        best_r, best_a = float("inf"), 0.0
        front_r = float("inf")

        for i, r in enumerate(scan.ranges):
            # LDS TurtleBot3: nilai inf / 0 / di luar rentang = tidak valid
            if not math.isfinite(r) or r < scan.range_min or r > scan.range_max:
                continue
            a = wrap_angle(scan.angle_min + i * scan.angle_increment)
            if r < best_r:
                best_r, best_a = r, a
            if abs(a) <= self.front_half and r < front_r:
                front_r = r

        out.valid = math.isfinite(best_r)
        out.min_distance = best_r if out.valid else scan.range_max
        out.angle = best_a
        out.front_distance = front_r if math.isfinite(front_r) else scan.range_max
        if not out.valid or out.min_distance > self.warn_dist:
            out.level = ObstacleStatus.SAFE
        elif out.min_distance > self.danger_dist:
            out.level = ObstacleStatus.WARNING
        else:
            out.level = ObstacleStatus.DANGER
        self.pub.publish(out)

        if out.level != self.last_level:
            name = {0: "SAFE", 1: "WARNING", 2: "DANGER"}[out.level]
            rospy.loginfo("[safety_monitor] %s: %.2f m @ %.0f deg", name, out.min_distance, math.degrees(out.angle))
            self.last_level = out.level


if __name__ == "__main__":
    rospy.init_node("safety_monitor")
    SafetyMonitor()
    rospy.spin()
