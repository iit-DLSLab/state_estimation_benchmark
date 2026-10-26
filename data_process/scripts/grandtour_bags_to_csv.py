#!/usr/bin/env python3
"""ANYmal GrandTour rosbags (ROS1) -> benchmark CSV files of one sequence.

Reproduces the recipe that produced the CYN-1 CSVs (originally a chain of scripts in
grandtour_dataset/proprio_data/preprocessing), reading the bags directly with the
pure-Python `rosbags` package (no ROS 1 installation needed):

  sensor_data.csv      IMU timeline (/anymal/imu): t, imu_w*, imu_a*; joint position and
                       velocity (/anymal/state_estimator/anymal_state, by joint name, legs
                       LF RF LH RH, joints HAA HFE KFE) and contacts (state != 0, i.e. closed
                       or slipping -> 1) of the nearest state message within 2 ms, then
                       forward-filled; rows before the first complete row are dropped.
  groundtruth.csv      /boxi/inertial_explorer/rt/odometry as recorded: t, x, y, z,
                       qx, qy, qz, qw, vx, vy, vz (angular velocity dropped).
  groundtruth_vel.csv  groundtruth.csv with v -> (vy, vx, -vz) (rotate_gt_velocity.py).
  tum/gt_navsatfix.csv /boxi/inertial_explorer/rt/navsatfix: t, lat, lon, alt, status, service.
  conversion_info.yaml bags, topics, message counts, time ranges, settings.

All timestamps are the bag RECORD time of each message (as in CYN-1), in seconds.
feet_kinematics.csv is computed afterwards from sensor_data.csv with
data_process/apps/precompute_feet_kinematics (Pinocchio, ANYmal D URDF).

  python3 data_process/scripts/grandtour_bags_to_csv.py <bag_dir> <out_dir>
"""

import argparse
import glob
import os
from pathlib import Path

import numpy as np
import pandas as pd
import yaml
from rosbags.highlevel import AnyReader

LEGS = ["LF", "RF", "LH", "RH"]
JOINTS = ["HAA", "HFE", "KFE"]
TOPICS = {
    "imu": ("_anymal_imu.bag", "/anymal/imu"),
    "state": ("_anymal_state.bag", "/anymal/state_estimator/anymal_state"),
    "gt": ("_cpt7_ie_rt.bag", "/boxi/inertial_explorer/rt/odometry"),
    "navsat": ("_cpt7_ie_rt.bag", "/boxi/inertial_explorer/rt/navsatfix"),
}
SYNC_TOL_S = 0.002
ROT_GT_VEL = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])


def find_bag(bag_dir, suffix):
    found = sorted(glob.glob(os.path.join(bag_dir, f"*{suffix}")))
    if len(found) != 1:
        raise FileNotFoundError(f"expected one *{suffix} in {bag_dir}, found {found}")
    return Path(found[0])


def read_topic(bag, topic, convert):
    """Rows convert(msg) with the bag record time t [s]; also returns topic info."""
    rows = []
    with AnyReader([bag]) as reader:
        conns = [c for c in reader.connections if c.topic == topic]
        if not conns:
            raise KeyError(f"{topic} not in {bag}")
        for conn, t_ns, raw in reader.messages(connections=conns):
            r = convert(reader.deserialize(raw, conn.msgtype))
            r["t"] = (t_ns // 10**9) + (t_ns % 10**9) / 1e9  # = rospy Time.to_sec() of CYN-1
            rows.append(r)
        info = dict(bag=bag.name, topic=topic, msgtype=conns[0].msgtype, messages=len(rows))
    df = pd.DataFrame(rows)
    df = df[["t"] + [c for c in df.columns if c != "t"]]
    info.update(t_first=float(df.t.iloc[0]), t_last=float(df.t.iloc[-1]))
    return df, info


def imu_row(m):
    w, a = m.angular_velocity, m.linear_acceleration
    return dict(imu_wx=w.x, imu_wy=w.y, imu_wz=w.z, imu_ax=a.x, imu_ay=a.y, imu_az=a.z)


def state_row(m):
    pos = dict(zip(m.joints.name, m.joints.position))
    vel = dict(zip(m.joints.name, m.joints.velocity))
    r = {}
    for leg in LEGS:
        for j in JOINTS:
            r[f"joint_pos_{leg}_{j}"] = pos.get(f"{leg}_{j}", np.nan)
    for leg in LEGS:
        for j in JOINTS:
            r[f"joint_vel_{leg}_{j}"] = vel.get(f"{leg}_{j}", np.nan)
    states = {c.name: c.state for c in m.contacts}
    for leg in LEGS:
        s = states.get(f"{leg}_FOOT")
        r[f"contact_{leg}"] = np.nan if s is None else float(s != 0)  # closed (1) or slipping (2)
    return r


def gt_row(m):
    p, q, v = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist.linear
    return dict(x=p.x, y=p.y, z=p.z, qx=q.x, qy=q.y, qz=q.z, qw=q.w, vx=v.x, vy=v.y, vz=v.z)


def navsat_row(m):
    return dict(lat=m.latitude, lon=m.longitude, alt=m.altitude, status=int(m.status.status),
                service=int(m.status.service))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag_dir")
    ap.add_argument("out_dir")
    args = ap.parse_args()
    out = Path(args.out_dir)
    (out / "tum").mkdir(parents=True, exist_ok=True)
    for d in ["muse", "iekf", "invariant_smoother"]:
        (out / d).mkdir(exist_ok=True)

    infos = {}
    print("reading IMU ...", flush=True)
    imu, infos["imu"] = read_topic(find_bag(args.bag_dir, TOPICS["imu"][0]), TOPICS["imu"][1], imu_row)
    print("reading ANYmal state ...", flush=True)
    st, infos["state"] = read_topic(find_bag(args.bag_dir, TOPICS["state"][0]), TOPICS["state"][1], state_row)
    print("reading ground truth ...", flush=True)
    gt, infos["groundtruth"] = read_topic(find_bag(args.bag_dir, TOPICS["gt"][0]), TOPICS["gt"][1], gt_row)
    nav, infos["navsatfix"] = read_topic(find_bag(args.bag_dir, TOPICS["navsat"][0]), TOPICS["navsat"][1], navsat_row)

    # ---- sensor_data.csv: state merged on the IMU timeline
    imu = imu.sort_values("t").reset_index(drop=True)
    st = st.sort_values("t").rename(columns={"t": "t_state"}).reset_index(drop=True)
    merged = pd.merge_asof(imu, st, left_on="t", right_on="t_state", direction="nearest", tolerance=SYNC_TOL_S)
    matched = int(merged.t_state.notna().sum())
    fill = [c for c in st.columns if c != "t_state"]
    merged[fill] = merged[fill].ffill()
    merged = merged.drop(columns=["t_state"])
    first_valid = merged.dropna().index[0]
    merged = merged.iloc[first_valid:].reset_index(drop=True)
    for leg in LEGS:
        merged[f"contact_{leg}"] = merged[f"contact_{leg}"].astype(int)
    merged.to_csv(out / "sensor_data.csv", index=False)

    # ---- ground truth
    gt.to_csv(out / "groundtruth.csv", index=False)
    gv = gt.copy()
    gv[["vx", "vy", "vz"]] = (ROT_GT_VEL @ gt[["vx", "vy", "vz"]].to_numpy().T).T
    gv.to_csv(out / "groundtruth_vel.csv", index=False)
    nav.to_csv(out / "tum" / "gt_navsatfix.csv", index=False)

    dt = np.diff(merged.t.to_numpy())
    info = dict(
        source_bag_dir=str(Path(args.bag_dir).resolve()),
        timestamps="bag record time [s]",
        topics=infos,
        sensor_data=dict(rows=len(merged), t_first=float(merged.t.iloc[0]), t_last=float(merged.t.iloc[-1]),
                         dropped_leading_rows=int(first_valid), imu_rows_with_state_within_tol=matched,
                         sync="merge_asof nearest, tolerance 2 ms, forward fill",
                         contact="anymal_state contact state != 0 (closed or slipping)",
                         imu_rate_hz_median=float(1.0 / np.median(dt)), max_gap_s=float(dt.max()),
                         contact_fraction={leg: float(merged[f'contact_{leg}'].mean()) for leg in LEGS}),
        groundtruth=dict(rows=len(gt), rate_hz_median=float(1.0 / np.median(np.diff(gt.t))),
                         note="odometry of /boxi/inertial_explorer/rt as recorded (CPT7 frame), angular velocity dropped"),
        groundtruth_vel="groundtruth.csv with (vx, vy, vz) -> (vy, vx, -vz)",
    )
    with open(out / "conversion_info.yaml", "w") as f:
        yaml.safe_dump(info, f, sort_keys=False)
    print(yaml.safe_dump(info["sensor_data"], sort_keys=False))
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
