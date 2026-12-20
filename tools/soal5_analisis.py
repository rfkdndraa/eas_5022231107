#!/usr/bin/env python3
"""Analisis Soal 5 dari mission.bag (bukan node ROS, dijalankan sekali setelah misi).

Keluaran (default ke ~/eas_results/soal5/):
  yaw_comparison.csv / .md  : yaw manual (rumus umum & 2D) vs tf.transformations.euler_from_quaternion
                              untuk sampel /odom dan /amcl_pose pada waktu yang sama
  trajectory_on_map.png     : lintasan /odom dan /amcl_pose + panah arah theta di atas peta Soal 3
  correction_vs_time.png    : selisih posisi odom-AMCL dan koreksi map->odom dari /tf terhadap waktu
  summary.txt               : ringkasan angka untuk laporan

Pakai:
  python3 tools/soal5_analisis.py --bag ~/eas_bags/mission.bag \
      --map $(rospack find eas_5022231107)/maps/map.yaml
"""
import argparse
import bisect
import csv
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml


# ---------------- konversi quaternion -> yaw ----------------
def yaw_general(x, y, z, w):
    """Yaw (rotasi sumbu z, urutan ZYX) dari quaternion umum."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def yaw_planar(z, w):
    """Untuk robot 2D (qx = qy = 0): q = (0, 0, sin(t/2), cos(t/2)) -> t = 2 atan2(z, w)."""
    return wrap(2.0 * math.atan2(z, w))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# ---------------- baca peta ----------------
def read_pgm(path):
    with open(path, "rb") as f:
        data = f.read()
    tokens, i = [], 0
    while len(tokens) < 4:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b"#":
            while data[i:i + 1] not in (b"\n", b""):
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        tokens.append(data[i:j])
        i = j
    magic, w, h, maxval = tokens[0], int(tokens[1]), int(tokens[2]), int(tokens[3])
    i += 1  # satu whitespace setelah maxval
    if magic != b"P5":
        raise ValueError("hanya PGM biner (P5) yang didukung")
    dtype = np.uint8 if maxval < 256 else ">u2"
    return np.frombuffer(data, dtype=dtype, count=w * h, offset=i).reshape(h, w)


def load_map(yaml_path):
    with open(yaml_path) as f:
        meta = yaml.safe_load(f)
    img_path = meta["image"]
    if not os.path.isabs(img_path):
        img_path = os.path.join(os.path.dirname(yaml_path), img_path)
    img = read_pgm(img_path)
    res = float(meta["resolution"])
    ox, oy = float(meta["origin"][0]), float(meta["origin"][1])
    h, w = img.shape
    extent = [ox, ox + w * res, oy, oy + h * res]  # baris 0 gambar = sisi atas (y terbesar)
    return img, extent


# ---------------- baca bag ----------------
def load_bag(bag_path, odom_topic, amcl_topic):
    import rosbag

    odom, amcl, m2o = [], [], []
    with rosbag.Bag(bag_path) as bag:
        for topic, msg, t in bag.read_messages(topics=[odom_topic, amcl_topic, "/tf"]):
            if topic == odom_topic:
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                odom.append((msg.header.stamp.to_sec(), p.x, p.y, q.x, q.y, q.z, q.w))
            elif topic == amcl_topic:
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                amcl.append((msg.header.stamp.to_sec(), p.x, p.y, q.x, q.y, q.z, q.w))
            else:
                for tr in msg.transforms:
                    if tr.header.frame_id.lstrip("/") == "map" and tr.child_frame_id.lstrip("/") == "odom":
                        tt, q = tr.transform.translation, tr.transform.rotation
                        m2o.append((tr.header.stamp.to_sec(), tt.x, tt.y, yaw_general(q.x, q.y, q.z, q.w)))
    if not odom or not amcl:
        raise RuntimeError("bag tidak berisi %s atau %s" % (odom_topic, amcl_topic))
    return np.array(odom), np.array(amcl), np.array(m2o) if m2o else np.zeros((0, 4))


def nearest(times, t):
    k = bisect.bisect_left(times, t)
    if k == 0:
        return 0
    if k == len(times):
        return len(times) - 1
    return k if abs(times[k] - t) < abs(times[k - 1] - t) else k - 1


# ---------------- analisis ----------------
def yaw_table(odom, amcl, n_samples, euler_fn):
    t0 = odom[0, 0]
    amcl_t = list(amcl[:, 0])
    # sampel tersebar merata dari awal sampai akhir misi
    picks = np.linspace(0, len(odom) - 1, n_samples + 2)[1:-1].astype(int)
    rows = []
    for k, i in enumerate(picks, 1):
        t, x, y, qx, qy, qz, qw = odom[i]
        j = nearest(amcl_t, t)
        at, ax, ay, aqx, aqy, aqz, aqw = amcl[j]
        o_gen, o_2d, o_lib = yaw_general(qx, qy, qz, qw), yaw_planar(qz, qw), euler_fn([qx, qy, qz, qw])[2]
        a_gen, a_lib = yaw_general(aqx, aqy, aqz, aqw), euler_fn([aqx, aqy, aqz, aqw])[2]
        rows.append({
            "sampel": k, "t_s": round(t - t0, 2),
            "odom_qz": round(qz, 5), "odom_qw": round(qw, 5),
            "odom_yaw_manual_deg": round(math.degrees(o_gen), 3),
            "odom_yaw_2d_deg": round(math.degrees(o_2d), 3),
            "odom_yaw_tf_deg": round(math.degrees(o_lib), 3),
            "selisih_manual_tf_deg": "%.2e" % abs(math.degrees(wrap(o_gen - o_lib))),
            "amcl_dt_s": round(at - t, 3),
            "amcl_qz": round(aqz, 5), "amcl_qw": round(aqw, 5),
            "amcl_yaw_manual_deg": round(math.degrees(a_gen), 3),
            "amcl_yaw_tf_deg": round(math.degrees(a_lib), 3),
            "selisih_odom_amcl_deg": round(math.degrees(wrap(o_gen - a_gen)), 3),
            "selisih_posisi_odom_amcl_m": round(math.hypot(x - ax, y - ay), 4),
        })
    return rows


def write_tables(rows, out_dir):
    keys = list(rows[0])
    with open(os.path.join(out_dir, "yaw_comparison.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    short = ["sampel", "t_s", "odom_qz", "odom_qw", "odom_yaw_manual_deg", "odom_yaw_2d_deg",
             "odom_yaw_tf_deg", "selisih_manual_tf_deg", "amcl_yaw_manual_deg", "amcl_yaw_tf_deg",
             "selisih_odom_amcl_deg", "selisih_posisi_odom_amcl_m"]
    with open(os.path.join(out_dir, "yaw_comparison.md"), "w") as f:
        f.write("| " + " | ".join(short) + " |\n")
        f.write("|" + "---|" * len(short) + "\n")
        for r in rows:
            f.write("| " + " | ".join(str(r[k]) for k in short) + " |\n")


def arrow_idx(traj, step_m):
    idx, last = [0], traj[0, 1:3]
    for i in range(1, len(traj)):
        if np.hypot(*(traj[i, 1:3] - last)) >= step_m:
            idx.append(i)
            last = traj[i, 1:3]
    return np.array(idx)


def plot_trajectories(odom, amcl, map_data, out_dir, arrow_step):
    fig, ax = plt.subplots(figsize=(10, 8))
    if map_data is not None:
        img, extent = map_data
        ax.imshow(img, cmap="gray", extent=extent, origin="upper", vmin=0, vmax=255)

    ax.plot(odom[:, 1], odom[:, 2], "-", color="tab:orange", lw=1.6, label="/odom (frame odom)")
    ax.plot(amcl[:, 1], amcl[:, 2], "-", color="tab:blue", lw=1.6, label="/amcl_pose (frame map)")
    for traj, color in ((odom, "tab:orange"), (amcl, "tab:blue")):
        ii = arrow_idx(traj, arrow_step)
        th = np.array([yaw_general(*traj[i, 3:7]) for i in ii])
        ax.quiver(traj[ii, 1], traj[ii, 2], np.cos(th), np.sin(th), color=color,
                  angles="xy", scale_units="xy", scale=4.0, width=0.004)
    ax.plot(*amcl[0, 1:3], "go", ms=9, label="awal")
    ax.plot(*amcl[-1, 1:3], "rs", ms=8, label="akhir")

    xs = np.concatenate([odom[:, 1], amcl[:, 1]])
    ys = np.concatenate([odom[:, 2], amcl[:, 2]])
    pad = 1.0
    ax.set_xlim(xs.min() - pad, xs.max() + pad)
    ax.set_ylim(ys.min() - pad, ys.max() + pad)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title("Lintasan robot: /odom vs /amcl_pose (panah = arah θ)")
    ax.legend(loc="best")
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "trajectory_on_map.png"), dpi=150)
    plt.close(fig)


def plot_correction(odom, amcl, m2o, out_dir):
    t0 = odom[0, 0]
    odom_t = list(odom[:, 0])
    dpos, dyaw, ts = [], [], []
    for row in amcl:
        i = nearest(odom_t, row[0])
        dpos.append(math.hypot(odom[i, 1] - row[1], odom[i, 2] - row[2]))
        dyaw.append(math.degrees(wrap(yaw_general(*odom[i, 3:7]) - yaw_general(*row[3:7]))))
        ts.append(row[0] - t0)

    fig, axs = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    axs[0].plot(ts, dpos, ".-", color="tab:purple", label="|posisi odom − AMCL|")
    axs[1].plot(ts, dyaw, ".-", color="tab:purple", label="θ odom − θ AMCL")
    if len(m2o):
        tm = m2o[:, 0] - t0
        axs[0].plot(tm, np.hypot(m2o[:, 1], m2o[:, 2]), "-", color="tab:green", alpha=0.7,
                    label="|translasi map→odom| (/tf)")
        axs[1].plot(tm, np.degrees(m2o[:, 3]), "-", color="tab:green", alpha=0.7,
                    label="yaw map→odom (/tf)")
    axs[0].set_ylabel("[m]")
    axs[1].set_ylabel("[deg]")
    axs[1].set_xlabel("waktu sejak awal bag [s]")
    for a in axs:
        a.grid(alpha=0.3)
        a.legend(loc="best")
    axs[0].set_title("Drift odometri dan koreksi AMCL")
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "correction_vs_time.png"), dpi=150)
    plt.close(fig)
    return np.array(ts), np.array(dpos), np.array(dyaw)


def path_length(traj):
    return float(np.sum(np.hypot(np.diff(traj[:, 1]), np.diff(traj[:, 2]))))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bag", default=os.path.expanduser("~/eas_bags/mission.bag"))
    ap.add_argument("--map", default=None, help="path map.yaml dari Soal 3")
    ap.add_argument("--out", default=os.path.expanduser("~/eas_results/soal5"))
    ap.add_argument("--samples", type=int, default=5, help="jumlah sampel tabel yaw (minimal 3)")
    ap.add_argument("--arrow-step", type=float, default=0.6, help="jarak antar panah [m]")
    ap.add_argument("--odom-topic", default="/odom")
    ap.add_argument("--amcl-topic", default="/amcl_pose")
    args = ap.parse_args()

    from tf.transformations import euler_from_quaternion

    os.makedirs(args.out, exist_ok=True)
    odom, amcl, m2o = load_bag(os.path.expanduser(args.bag), args.odom_topic, args.amcl_topic)
    map_data = load_map(args.map) if args.map else None

    rows = yaw_table(odom, amcl, max(3, args.samples), euler_from_quaternion)
    write_tables(rows, args.out)
    plot_trajectories(odom, amcl, map_data, args.out, args.arrow_step)
    ts, dpos, dyaw = plot_correction(odom, amcl, m2o, args.out)

    lines = [
        "Durasi bag            : %.1f s" % (odom[-1, 0] - odom[0, 0]),
        "Jumlah pesan          : /odom %d, /amcl_pose %d, map->odom %d" % (len(odom), len(amcl), len(m2o)),
        "Panjang lintasan      : odom %.2f m, AMCL %.2f m" % (path_length(odom), path_length(amcl)),
        "Selisih posisi odom-AMCL: rata-rata %.3f m, maks %.3f m, akhir %.3f m"
        % (dpos.mean(), dpos.max(), dpos[-1]),
        "Selisih yaw odom-AMCL : rata-rata |%.2f| deg, maks |%.2f| deg"
        % (np.abs(dyaw).mean(), np.abs(dyaw).max()),
    ]
    if len(m2o):
        lines.append("Koreksi map->odom     : translasi maks %.3f m, akhir %.3f m; yaw akhir %.2f deg"
                     % (np.hypot(m2o[:, 1], m2o[:, 2]).max(), math.hypot(m2o[-1, 1], m2o[-1, 2]),
                        math.degrees(m2o[-1, 3])))
    lines.append("Selisih maks yaw manual vs euler_from_quaternion: %s deg"
                 % max(float(r["selisih_manual_tf_deg"]) for r in rows))
    summary = "\n".join(lines)
    with open(os.path.join(args.out, "summary.txt"), "w") as f:
        f.write(summary + "\n")
    print(summary)
    print("\nTabel yaw:\n" + open(os.path.join(args.out, "yaw_comparison.md")).read())
    print("Semua keluaran ada di", args.out)


if __name__ == "__main__":
    main()
