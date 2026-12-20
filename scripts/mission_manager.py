#!/usr/bin/env python3
"""mission_manager: mengelola urutan titik patroli dan mengirim goal ke move_base (actionlib).

Titik patroli dibaca dari parameter privat (~waypoints, dimuat dari config/patrol_points.yaml)
atau diberikan lewat service /start_patrol. Tidak ada titik yang ditulis di kode.

Service:
  /start_patrol (eas_5022231107/StartPatrol)  mulai misi
  /stop_patrol  (std_srvs/Trigger)      batalkan misi
Topic:
  /patrol_status (eas_5022231107/PatrolStatus)
"""
import csv
import math
import os
import threading
import time

import actionlib
import rospy
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from std_srvs.srv import Trigger, TriggerResponse

from eas_5022231107.msg import PatrolStatus
from eas_5022231107.srv import StartPatrol, StartPatrolResponse

STATUS_TEXT = {
    GoalStatus.SUCCEEDED: "SUCCEEDED",
    GoalStatus.ABORTED: "ABORTED",
    GoalStatus.REJECTED: "REJECTED",
    GoalStatus.PREEMPTED: "PREEMPTED",
    GoalStatus.RECALLED: "RECALLED",
    GoalStatus.LOST: "LOST",
}


def yaw_to_quaternion(yaw):
    """Rotasi murni terhadap sumbu z: q = (0, 0, sin(yaw/2), cos(yaw/2))."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def parse_point(p, idx):
    """Terima dict {name, x, y, yaw_deg} atau {name, x, y, yaw} (radian)."""
    if "yaw_deg" in p:
        yaw = math.radians(float(p["yaw_deg"]))
    else:
        yaw = float(p.get("yaw", 0.0))
    return {
        "name": str(p.get("name", "P%d" % (idx + 1))),
        "x": float(p["x"]),
        "y": float(p["y"]),
        "yaw": yaw,
    }


class MissionManager:
    def __init__(self):
        self.frame_id = rospy.get_param("~frame_id", "map")
        self.goal_timeout = float(rospy.get_param("~goal_timeout", 120.0))
        self.max_retries = int(rospy.get_param("~max_retries", 1))
        self.return_home = bool(rospy.get_param("~return_home", True))
        self.auto_start = bool(rospy.get_param("~auto_start", False))
        self.start_delay = float(rospy.get_param("~start_delay", 5.0))
        self.results_file = os.path.expanduser(
            rospy.get_param("~results_file", "~/eas_results/patrol_results.csv"))

        raw = rospy.get_param("~waypoints", [])
        self.param_waypoints = [parse_point(p, i) for i, p in enumerate(raw)]
        home_raw = rospy.get_param("~home", None)
        self.home = parse_point(home_raw, -1) if home_raw else None

        self.status_pub = rospy.Publisher("/patrol_status", PatrolStatus, queue_size=10)
        self.client = actionlib.SimpleActionClient("move_base", MoveBaseAction)

        self.lock = threading.Lock()
        self.running = False
        self.stop_requested = False
        self.status = PatrolStatus(state="IDLE")
        self.last_amcl = None

        rospy.Subscriber("/amcl_pose", PoseWithCovarianceStamped, self.amcl_cb, queue_size=1)
        rospy.Service("/start_patrol", StartPatrol, self.handle_start)
        rospy.Service("/stop_patrol", Trigger, self.handle_stop)
        rospy.Timer(rospy.Duration(0.5), lambda _: self.publish_status())

        rospy.loginfo("[mission_manager] %d titik dari parameter, home=%s",
                      len(self.param_waypoints), self.home["name"] if self.home else "-")
        rospy.loginfo("[mission_manager] menunggu server move_base ...")
        self.client.wait_for_server()
        rospy.loginfo("[mission_manager] move_base siap")

        if self.auto_start:
            threading.Thread(target=self.delayed_start, daemon=True).start()

    # ---------- callbacks ----------
    def amcl_cb(self, msg):
        self.last_amcl = msg

    def handle_start(self, req):
        if req.waypoints:
            names = list(req.names) + ["P%d" % (i + 1) for i in range(len(req.names), len(req.waypoints))]
            wps = [{"name": names[i], "x": p.x, "y": p.y, "yaw": p.theta}
                   for i, p in enumerate(req.waypoints)]
        else:
            wps = list(self.param_waypoints)
        ok, msg = self.start(wps)
        return StartPatrolResponse(success=ok, message=msg, n_waypoints=len(wps) if ok else 0)

    def handle_stop(self, _req):
        if not self.running:
            return TriggerResponse(success=False, message="tidak ada misi berjalan")
        self.stop_requested = True
        self.client.cancel_all_goals()
        return TriggerResponse(success=True, message="misi dibatalkan")

    def feedback_cb(self, fb, goal_xy):
        p = fb.base_position.pose.position
        self.status.distance_to_goal = math.hypot(goal_xy[0] - p.x, goal_xy[1] - p.y)

    # ---------- misi ----------
    def delayed_start(self):
        rospy.loginfo("[mission_manager] auto_start: mulai dalam %.1f s", self.start_delay)
        rospy.sleep(self.start_delay)
        ok, msg = self.start(list(self.param_waypoints))
        rospy.loginfo("[mission_manager] auto_start: %s", msg)

    def start(self, waypoints):
        with self.lock:
            if self.running:
                return False, "misi sedang berjalan"
            if not waypoints:
                return False, "daftar titik kosong"
            self.running = True
            self.stop_requested = False
        threading.Thread(target=self.run_patrol, args=(waypoints,), daemon=True).start()
        return True, "misi dimulai dengan %d titik" % len(waypoints)

    def run_patrol(self, waypoints):
        results = []
        self.status = PatrolStatus(state="RUNNING", total=len(waypoints))
        plan = [(wp, False) for wp in waypoints]
        if self.return_home and self.home:
            plan.append((self.home, True))

        t_mission = time.time()
        for i, (wp, is_home) in enumerate(plan):
            if self.stop_requested or rospy.is_shutdown():
                break
            self.status.state = "RETURNING_HOME" if is_home else "RUNNING"
            self.status.current_index = i
            self.status.current_name = wp["name"]
            rospy.loginfo("[mission_manager] -> %s (%.2f, %.2f, %.0f deg)",
                          wp["name"], wp["x"], wp["y"], math.degrees(wp["yaw"]))

            result = self.go_to(wp)
            result["index"] = i
            result["is_home"] = is_home
            results.append(result)
            if not is_home:
                if result["status"] == "SUCCEEDED":
                    self.status.reached += 1
                else:
                    self.status.failed += 1
            rospy.loginfo("[mission_manager] %s: %s (%.1f s, %d percobaan)",
                          wp["name"], result["status"], result["duration"], result["attempts"])

        self.status.state = "STOPPED" if self.stop_requested else "DONE"
        rospy.loginfo("[mission_manager] misi selesai: %d tercapai, %d gagal, total %.1f s",
                      self.status.reached, self.status.failed, time.time() - t_mission)
        self.save_results(results)
        self.running = False

    def go_to(self, wp):
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = self.frame_id
        goal.target_pose.pose.position.x = wp["x"]
        goal.target_pose.pose.position.y = wp["y"]
        q = yaw_to_quaternion(wp["yaw"])
        o = goal.target_pose.pose.orientation
        o.x, o.y, o.z, o.w = q

        t0 = time.time()
        status_text = "NOT_SENT"
        attempts = 0
        for attempts in range(1, self.max_retries + 2):
            if self.stop_requested:
                status_text = "STOPPED"
                break
            goal.target_pose.header.stamp = rospy.Time.now()
            self.client.send_goal(goal, feedback_cb=lambda fb: self.feedback_cb(fb, (wp["x"], wp["y"])))
            finished = self.client.wait_for_result(rospy.Duration(self.goal_timeout))
            if not finished:
                self.client.cancel_goal()
                status_text = "TIMEOUT"
            else:
                status_text = STATUS_TEXT.get(self.client.get_state(), str(self.client.get_state()))
            if status_text == "SUCCEEDED":
                break
            rospy.logwarn("[mission_manager] %s gagal (%s), percobaan %d", wp["name"], status_text, attempts)

        final = self.last_amcl.pose.pose.position if self.last_amcl else None
        err = math.hypot(wp["x"] - final.x, wp["y"] - final.y) if final else float("nan")
        return {"name": wp["name"], "x": wp["x"], "y": wp["y"], "yaw_deg": math.degrees(wp["yaw"]),
                "status": status_text, "attempts": attempts, "duration": time.time() - t0,
                "final_error_m": err}

    def save_results(self, results):
        try:
            os.makedirs(os.path.dirname(self.results_file), exist_ok=True)
            keys = ["index", "name", "is_home", "x", "y", "yaw_deg", "status",
                    "attempts", "duration", "final_error_m"]
            with open(self.results_file, "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=keys)
                w.writeheader()
                for r in results:
                    w.writerow({k: r.get(k) for k in keys})
            rospy.loginfo("[mission_manager] hasil disimpan ke %s", self.results_file)
        except OSError as e:
            rospy.logerr("[mission_manager] gagal menyimpan hasil: %s", e)

    def publish_status(self):
        self.status.header.stamp = rospy.Time.now()
        self.status_pub.publish(self.status)


if __name__ == "__main__":
    rospy.init_node("mission_manager")
    MissionManager()
    rospy.spin()
