#!/usr/bin/env python3
import math, os, shutil, sys

def build_block(points, home=(0.0, 0.0)):
    lines = ["waypoints:"]
    for i, (x, y) in enumerate(points):
        nx, ny = points[i + 1] if i + 1 < len(points) else home
        yaw = math.degrees(math.atan2(ny - y, nx - x))
        lines.append("  - {name: P%d, x: %.2f, y: %.2f, yaw_deg: %.1f}" % (i + 1, x, y, yaw))
    return "\n".join(lines) + "\n"

def apply_to_yaml(path, block):
    s = open(path).read()
    i = s.index("waypoints:")
    shutil.copy(path, path + ".bak")
    open(path, "w").write(s[:i] + block)

def main():
    import rospy
    from geometry_msgs.msg import PointStamped
    apply_path = None
    if "--apply" in sys.argv:
        apply_path = os.path.expanduser(sys.argv[sys.argv.index("--apply") + 1])
    rospy.init_node("collect_waypoints", anonymous=True)
    pts = []
    def cb(msg):
        if msg.header.frame_id not in ("map", ""):
            rospy.logwarn("frame %s bukan map, klik diabaikan", msg.header.frame_id)
            return
        pts.append((msg.point.x, msg.point.y))
        print("titik %d: x=%.2f  y=%.2f" % (len(pts), msg.point.x, msg.point.y))
    rospy.Subscriber("/clicked_point", PointStamped, cb)
    print("Klik titik dengan Publish Point (urut sesuai rute). Ctrl+C untuk selesai.")
    rospy.spin()
    if not pts:
        print("Tidak ada titik."); return
    block = build_block(pts)
    print("\n" + block)
    out = os.path.expanduser("~/eas_results/waypoints_new.yaml")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    open(out, "w").write(block)
    print("Disimpan: " + out)
    if apply_path:
        apply_to_yaml(apply_path, block)
        print("Diterapkan ke %s (backup: %s.bak)" % (apply_path, apply_path))

if __name__ == "__main__":
    main()
