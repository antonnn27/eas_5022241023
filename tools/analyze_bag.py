#!/usr/bin/env python3
"""
Soal 5 - Analisis pose dari mission.bag
Pemakaian:
  rosrun eas_5022241023 analyze_bag.py ~/eas_bags/mission.bag MAP_YAML -o OUTDIR -n 5 --points PATROL_YAML
"""
import argparse
import csv
import math
import os

import yaml
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import rosbag
from tf.transformations import euler_from_quaternion


def yaw_manual(x, y, z, w):
    """yaw = atan2( 2(wz + xy), 1 - 2(y^2 + z^2) )  -> elemen R21 dan R11 matriks rotasi."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def read_bag(path, full=False, margin=3.0):
    odom, amcl = [], []
    t_start, t_end = None, None
    with rosbag.Bag(path) as bag:
        for topic, msg, t in bag.read_messages(topics=["/odom", "/amcl_pose", "/patrol_status"]):
            if topic == "/patrol_status":
                ts = msg.header.stamp.to_sec()
                if msg.state == "NAVIGATING" and t_start is None:
                    t_start = ts
                elif msg.state == "DONE" and t_start is not None and t_end is None:
                    t_end = ts
                continue
            p = msg.pose.pose
            q = p.orientation
            row = (msg.header.stamp.to_sec(), p.position.x, p.position.y, q.x, q.y, q.z, q.w)
            (odom if topic == "/odom" else amcl).append(row)
    odom, amcl = np.array(odom), np.array(amcl)
    if len(odom) == 0:
        raise SystemExit("Tidak ada pesan /odom di bag")
    if len(amcl) == 0:
        raise SystemExit("Tidak ada pesan /amcl_pose di bag")
    if not full and t_start is not None:
        a = t_start - margin
        b = (t_end if t_end is not None else odom[-1, 0]) + margin
        odom = odom[(odom[:, 0] >= a) & (odom[:, 0] <= b)]
        idx = np.where(amcl[:, 0] >= a)[0]
        first = idx[0] if len(idx) else 0
        amcl = amcl[first:]
        amcl = amcl[amcl[:, 0] <= b]
        print("Jendela misi: t = %.2f s s.d. %.2f s (durasi %.1f s)" % (a, b, b - a))
    return odom, amcl


def write_table(rows, header, base):
    with open(base + ".csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)
    with open(base + ".md", "w") as f:
        f.write("| " + " | ".join(header) + " |\n")
        f.write("|" + "---|" * len(header) + "\n")
        for r in rows:
            f.write("| " + " | ".join(str(c) for c in r) + " |\n")


def load_map(yaml_path):
    with open(yaml_path) as f:
        m = yaml.safe_load(f)
    img_path = m["image"]
    if not os.path.isabs(img_path):
        img_path = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), img_path)
    img = plt.imread(img_path)
    h, w = img.shape[:2]
    res = m["resolution"]
    ox, oy = m["origin"][0], m["origin"][1]
    return img, [ox, ox + w * res, oy, oy + h * res]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("map_yaml")
    ap.add_argument("-o", "--outdir", default=os.path.expanduser("~/eas_results/soal5"))
    ap.add_argument("-n", "--samples", type=int, default=5)
    ap.add_argument("--arrow_every", type=float, default=1.0)
    ap.add_argument("--points", default="")
    ap.add_argument("--full", action="store_true")
    args = ap.parse_args()
    os.makedirs(args.outdir, exist_ok=True)

    odom, amcl = read_bag(args.bag, full=args.full)
    t0 = odom[0, 0]
    yaw_o = np.array([yaw_manual(*r[3:7]) for r in odom])
    yaw_a = np.array([yaw_manual(*r[3:7]) for r in amcl])

    n = max(3, args.samples)
    idx = np.linspace(len(odom) * 0.05, len(odom) * 0.95, n).astype(int)
    rows = []
    for k, i in enumerate(idx, 1):
        t, x, y, qx, qy, qz, qw = odom[i]
        ym = yaw_manual(qx, qy, qz, qw)
        yt = euler_from_quaternion([qx, qy, qz, qw])[2]
        rows.append([k, "%.2f" % (t - t0), "%.3f" % x, "%.3f" % y,
                     "%.5f" % qx, "%.5f" % qy, "%.5f" % qz, "%.5f" % qw,
                     "%.4f" % math.degrees(ym), "%.4f" % math.degrees(yt),
                     "%.2e" % abs(math.degrees(wrap(ym - yt)))])
    write_table(rows, ["No", "t (s)", "x", "y", "qx", "qy", "qz", "qw",
                       "yaw manual (deg)", "yaw tf (deg)", "|selisih| (deg)"],
                os.path.join(args.outdir, "tabel_yaw_odom"))

    rows2 = []
    for k, i in enumerate(idx, 1):
        t = odom[i, 0]
        j = int(np.argmin(np.abs(amcl[:, 0] - t)))
        dpos = math.hypot(odom[i, 1] - amcl[j, 1], odom[i, 2] - amcl[j, 2])
        dyaw = math.degrees(wrap(yaw_o[i] - yaw_a[j]))
        rows2.append([k, "%.2f" % (t - t0),
                      "%.3f" % odom[i, 1], "%.3f" % odom[i, 2], "%.2f" % math.degrees(yaw_o[i]),
                      "%.3f" % amcl[j, 1], "%.3f" % amcl[j, 2], "%.2f" % math.degrees(yaw_a[j]),
                      "%.3f" % dpos, "%.2f" % dyaw, "%.2f" % abs(amcl[j, 0] - t)])
    write_table(rows2, ["No", "t (s)", "x_odom", "y_odom", "yaw_odom (deg)",
                        "x_amcl", "y_amcl", "yaw_amcl (deg)", "Δpos (m)", "Δyaw (deg)", "Δt sampel (s)"],
                os.path.join(args.outdir, "tabel_odom_vs_amcl"))

    ox_i = np.interp(amcl[:, 0], odom[:, 0], odom[:, 1])
    oy_i = np.interp(amcl[:, 0], odom[:, 0], odom[:, 2])
    oyaw_i = np.interp(amcl[:, 0], odom[:, 0], np.unwrap(yaw_o))
    epos = np.hypot(ox_i - amcl[:, 1], oy_i - amcl[:, 2])
    eyaw = np.degrees([wrap(a - b) for a, b in zip(oyaw_i, yaw_a)])
    max_err = max(abs(math.degrees(wrap(yaw_manual(*r[3:7]) -
                                        euler_from_quaternion(list(r[3:7]))[2]))) for r in odom)

    img, extent = load_map(args.map_yaml)
    fig, ax = plt.subplots(figsize=(10, 8))
    ax.imshow(img, cmap="gray", extent=extent, origin="upper")
    ax.plot(odom[:, 1], odom[:, 2], "-", color="tab:blue", lw=1.5, label="/odom (frame odom)")
    ax.plot(amcl[:, 1], amcl[:, 2], "-", color="tab:red", lw=1.5, label="/amcl_pose (frame map)")

    def arrows(data, yaws, color):
        last, sel = None, []
        for i in range(len(data)):
            p = data[i, 1:3]
            if last is None or np.hypot(*(p - last)) >= args.arrow_every:
                sel.append(i)
                last = p
        sel = np.array(sel)
        ax.quiver(data[sel, 1], data[sel, 2], np.cos(yaws[sel]), np.sin(yaws[sel]),
                  color=color, angles="xy", scale_units="xy", scale=3.0, width=0.004)

    arrows(odom, yaw_o, "tab:blue")
    arrows(amcl, yaw_a, "tab:red")
    ax.plot(odom[0, 1], odom[0, 2], "go", ms=9, label="start")
    ax.plot(odom[-1, 1], odom[-1, 2], "ks", ms=8, label="akhir")
    try:
        pts = yaml.safe_load(open(args.points)) if args.points else None
    except Exception:
        pts = None
    if pts:
        for p in pts.get("patrol_points", []):
            ax.plot(p["x"], p["y"], "*", color="gold", ms=16, mec="k")
            ax.annotate(p["name"].split("_")[0], (p["x"], p["y"]), textcoords="offset points",
                        xytext=(8, 8), fontsize=10, weight="bold")
    pad = 1.0
    xs = np.concatenate([odom[:, 1], amcl[:, 1]])
    ys = np.concatenate([odom[:, 2], amcl[:, 2]])
    ax.set_xlim(xs.min() - pad, xs.max() + pad)
    ax.set_ylim(ys.min() - pad, ys.max() + pad)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title("Lintasan robot: /odom vs /amcl_pose (panah = arah θ)")
    ax.set_aspect("equal")
    ax.legend(loc="best")
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(args.outdir, "lintasan_odom_amcl.png"), dpi=150)
    plt.close(fig)

    fig, (a1, a2) = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    a1.plot(amcl[:, 0] - t0, epos, color="tab:purple")
    a1.set_ylabel("|Δposisi| [m]")
    a1.grid(alpha=0.3)
    a1.set_title("Selisih pose /odom terhadap /amcl_pose selama misi")
    a2.plot(amcl[:, 0] - t0, eyaw, color="tab:orange")
    a2.set_ylabel("Δyaw [deg]")
    a2.set_xlabel("waktu sejak awal misi [s]")
    a2.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(args.outdir, "error_odom_amcl.png"), dpi=150)
    plt.close(fig)

    dist = np.sum(np.hypot(np.diff(odom[:, 1]), np.diff(odom[:, 2])))
    summary = (
        "Jumlah pesan /odom      : %d\n"
        "Jumlah pesan /amcl_pose : %d\n"
        "Durasi dianalisis       : %.1f s\n"
        "Jarak tempuh (odom)     : %.2f m\n"
        "Selisih maks yaw manual vs tf (semua /odom): %.3e deg\n"
        "Δposisi odom-amcl  rata2 / maks / akhir: %.3f / %.3f / %.3f m\n"
        "Δyaw    odom-amcl  rata2 |.| / maks |.| : %.2f / %.2f deg\n"
        % (len(odom), len(amcl), odom[-1, 0] - t0, dist, max_err,
           epos.mean(), epos.max(), epos[-1], np.mean(np.abs(eyaw)), np.max(np.abs(eyaw))))
    with open(os.path.join(args.outdir, "ringkasan.txt"), "w") as f:
        f.write(summary)
    print(summary)
    print("Hasil tersimpan di", args.outdir)


if __name__ == "__main__":
    main()
