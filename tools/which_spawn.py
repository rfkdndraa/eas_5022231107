#!/usr/bin/env python3
import math

BASE_SCAN_DX = -0.032
HYPOTHESES = [("A: spawn = (0, 0, 0)", (0.0, 0.0, 0.0)),
              ("B: spawn = (-2.988, 1.002, 0.008)", (-2.988, 1.002, 0.008))]

def hit_ratio(ranges, amin, ainc, rmin, rmax, pose, g):
    sx, sy, sth = pose
    hits = total = 0
    for i, r in enumerate(ranges):
        if not (rmin < r < rmax) or math.isinf(r) or math.isnan(r):
            continue
        a = sth + amin + i * ainc
        cx = int((sx + r * math.cos(a) - g["ox"]) / g["res"])
        cy = int((sy + r * math.sin(a) - g["oy"]) / g["res"])
        total += 1
        hits += any(0 <= cx + dx < g["w"] and 0 <= cy + dy < g["h"] and g["d"][(cy + dy) * g["w"] + cx + dx] >= 65
                    for dy in (-1, 0, 1) for dx in (-1, 0, 1))
    return hits, total

def sensor_pose(base):
    x, y, th = base
    return (x + BASE_SCAN_DX * math.cos(th), y + BASE_SCAN_DX * math.sin(th), th)

def main():
    import rospy
    from nav_msgs.msg import OccupancyGrid
    from sensor_msgs.msg import LaserScan
    rospy.init_node("which_spawn", anonymous=True)
    m = rospy.wait_for_message("/map", OccupancyGrid, timeout=10)
    g = dict(w=m.info.width, h=m.info.height, res=m.info.resolution,
             ox=m.info.origin.position.x, oy=m.info.origin.position.y, d=m.data)
    scans = [rospy.wait_for_message("/scan", LaserScan, timeout=5) for _ in range(5)]
    for name, base in HYPOTHESES:
        pct = []
        for s in scans:
            h, n = hit_ratio(s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max, sensor_pose(base), g)
            pct.append(100.0 * h / max(n, 1))
        print("%-38s rata-rata %.0f%% titik laser di dinding peta" % (name, sum(pct) / len(pct)))

if __name__ == "__main__":
    main()
