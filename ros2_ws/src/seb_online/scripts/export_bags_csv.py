#!/usr/bin/env python3
"""Export benchmark rosbags to CSV, one folder per bag, one file per topic.

  ros2 run seb_online export_bags_csv.py <bags_dir> <out_dir> [--runs-dir ~/.ros/seb_online]

<out_dir>/runs.csv indexes the bags. <out_dir>/<bag>/ contains, for the topics
present in the bag:

  estimator_timing.csv       /benchmark/estimator_timing
  resources.csv              /benchmark/resources
  mpc_state_consumption.csv  /benchmark/mpc_state_consumption (+ mpc_cost of the same step)
  mpc_cost.csv               /mpc_cost
  estimator_state.csv        /seb_online_estimator/state
  base_state.csv             /base_state
  lowstate.csv               /lowstate
  diagnostics.csv            /diagnostics (pipeline status, one row per message)
  events.csv, run_config.yaml, samples.csv
                             from the seb_online run log that recorded the bag
                             (--runs-dir), matched by start time

Times: *_ns are integer nanoseconds (ROS clock, Unix epoch), bag_ns is when the
recorder received the message, t_s is bag_ns relative to the first message of the
bag. Durations are in ms as in the messages; missing values stay empty (NaN).
"""

import argparse
import datetime
import glob
import os
import shutil

import numpy as np
import pandas as pd
import yaml
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosidl_runtime_py.utilities import get_message

LEGS = ["LF", "RF", "LH", "RH"]  # seb_online contact order (= FL, FR, RL, RR)
STATUS = {0: "INITIALIZING", 1: "VALID", 2: "DEGRADED", 3: "INVALID"}
# /diagnostics counters known to be wrong in bags recorded before the event-counter
# fix (2026-10-21): the true counts are in events.csv.
UNRELIABLE_DIAG = {"events.no_stance_hold", "events.hold_restart"}


def ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def xyz(prefix, v):
    return {f"{prefix}_x": v.x, f"{prefix}_y": v.y, f"{prefix}_z": v.z}


def quat(prefix, q):
    return {f"{prefix}_w": q.w, f"{prefix}_x": q.x, f"{prefix}_y": q.y, f"{prefix}_z": q.z}


def row_timing(m):
    return dict(publish_ns=ns(m.header.stamp), estimator=m.estimator, sample_id=m.sample_id,
                lowstate_tick=m.lowstate_tick, status=STATUS.get(m.status, m.status),
                estimator_ms=m.estimator_ms, kinematics_ms=m.kinematics_ms, contact_ms=m.contact_ms,
                receive_to_publish_ms=m.receive_to_publish_ms)


def row_resources(m):
    return dict(stamp_ns=ns(m.header.stamp), pid=m.pid, process_name=m.process_name,
                cpu_percent_one_core=m.cpu_percent, num_cpus=m.num_cpus, rss_mb=m.rss_mb,
                num_threads=m.num_threads)


def row_consumption(m):
    consume, state = ns(m.header.stamp), ns(m.time_ref)
    return dict(consume_ns=consume, state_stamp_ns=state, sequence_id=int(m.source),
                state_age_ms=(consume - state) * 1e-6)


def row_state(m):
    r = dict(stamp_ns=ns(m.header.stamp), estimator=m.estimator, sample_id=m.sample_id,
             lowstate_tick=m.lowstate_tick, status=STATUS.get(m.status, m.status),
             stamp_source="receive_time" if m.stamp_source == 0 else "lowstate_tick")
    r.update(quat("q_wb", m.orientation))
    r.update({"p_x": m.position.x, "p_y": m.position.y, "p_z": m.position.z, "position_valid": m.position_valid})
    r.update(xyz("v_world", m.linear_velocity_world))
    r.update(xyz("v_base", m.linear_velocity_base))
    r.update(xyz("omega_base", m.angular_velocity_base))
    r.update(xyz("gyro_bias", m.gyro_bias))
    r.update(xyz("accel_bias", m.accel_bias))
    r.update(gyro_bias_valid=m.gyro_bias_valid, accel_bias_valid=m.accel_bias_valid)
    r.update({f"contact_{leg}": bool(c) for leg, c in zip(LEGS, m.contact)})
    r.update(latency_to_estimate_ms=m.latency_to_estimate_s * 1e3,
             estimator_compute_ms=m.estimator_compute_time_s * 1e3,
             state_age_at_publish_ms=m.state_age_at_publish_s * 1e3,
             estimator_queue_depth=m.estimator_queue_depth, dropped_samples_total=m.dropped_samples_total)
    return r


def row_base_state(m):
    p, q, v, w = m.pose.position, m.pose.orientation, m.velocity.linear, m.velocity.angular
    r = dict(timestamp_ns=int(m.timestamp), sequence_id=m.sequence_id,
             p_x=p[0], p_y=p[1], p_z=p[2], q_x=q[0], q_y=q[1], q_z=q[2], q_w=q[3],
             v_world_x=v[0], v_world_y=v[1], v_world_z=v[2], omega_base_x=w[0], omega_base_y=w[1], omega_base_z=w[2])
    r.update({f"stance_{leg}": bool(s) for leg, s in zip(LEGS, m.stance_status)})
    return r


def row_lowstate(m):
    # Raw message order: motor_state and foot_force are in Unitree order (index 0..11 / 0..3,
    # documented by Unitree as FR, FL, RR, RL), kept as indices here.
    imu = m.imu_state
    r = dict(tick=m.tick)
    r.update({f"imu_quat_{c}": imu.quaternion[i] for i, c in enumerate("wxyz")})
    r.update({f"imu_gyro_{c}": imu.gyroscope[i] for i, c in enumerate("xyz")})
    r.update({f"imu_acc_{c}": imu.accelerometer[i] for i, c in enumerate("xyz")})
    r.update({f"imu_rpy_{c}": imu.rpy[i] for i, c in enumerate("xyz")})
    for i in range(12):
        ms = m.motor_state[i]
        r.update({f"m{i}_q": ms.q, f"m{i}_dq": ms.dq, f"m{i}_tau_est": ms.tau_est})
    r.update({f"foot_force_{i}": m.foot_force[i] for i in range(4)})
    return r


def row_diagnostics(m):
    rows = []
    for st in m.status:
        values = {kv.key: kv.value for kv in st.values}
        if "updates_per_s" not in values:
            continue
        r = dict(stamp_ns=ns(m.header.stamp), level=int.from_bytes(st.level, "little") if isinstance(st.level, bytes)
                 else int(st.level), message=st.message)
        for k, v in values.items():
            if k in UNRELIABLE_DIAG:
                continue
            try:
                r[k] = float(v)
            except ValueError:
                r[k] = v
        rows.append(r)
    return rows


TOPICS = {
    "/benchmark/estimator_timing": ("estimator_timing", row_timing),
    "/benchmark/resources": ("resources", row_resources),
    "/benchmark/mpc_state_consumption": ("mpc_state_consumption", row_consumption),
    "/mpc_cost": ("mpc_cost", lambda m: dict(mpc_cost=m.data)),
    "/seb_online_estimator/state": ("estimator_state", row_state),
    "/base_state": ("base_state", row_base_state),
    "/lowstate": ("lowstate", row_lowstate),
    "/diagnostics": ("diagnostics", row_diagnostics),
}


def read_bag(path):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=path, storage_id=""), ConverterOptions("cdr", "cdr"))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    rows = {name: [] for name, _ in TOPICS.values()}
    while reader.has_next():
        topic, data, bag_ns = reader.read_next()
        if topic not in TOPICS or topic not in types:
            continue
        name, convert = TOPICS[topic]
        out = convert(deserialize_message(data, types[topic]))
        for r in out if isinstance(out, list) else [out]:
            rows[name].append({"bag_ns": bag_ns, **r})
    frames = {k: pd.DataFrame(v) for k, v in rows.items() if v}
    t0 = min(df.bag_ns.min() for df in frames.values())
    for df in frames.values():
        df.insert(1, "t_s", (df.bag_ns - t0) * 1e-9)
    return frames


def find_run(runs_dir, bag_start_ns):
    """seb_online run directory that was running when the bag started (latest start before it)."""
    if not runs_dir:
        return None
    start = datetime.datetime.fromtimestamp(bag_start_ns * 1e-9)
    best = None
    for d in glob.glob(os.path.join(os.path.expanduser(runs_dir), "*_*_*")):
        try:
            t = datetime.datetime.strptime(os.path.basename(d)[:15], "%Y%m%d_%H%M%S")
        except ValueError:
            continue
        if t <= start and (best is None or t > best[0]):
            best = (t, d)
    return best[1] if best else None


def config_value(cfg_text, key):
    for line in cfg_text.splitlines():
        if line.strip().startswith(key + ":"):
            return line.split(":", 1)[1].strip()
    return ""


README = """# Benchmark bags exported to CSV

Generated by `seb_online/scripts/export_bags_csv.py` (see its header and
`docs/ROS2_ONLINE.md`, section "Benchmark metrics").

`runs.csv`: one row per bag: estimator, smoother window, matching seb_online run log,
duration, sample counts, drops/holds/restarts (from events.csv), MPC loop rate.

Per bag folder (only the topics recorded in that bag):

| file | topic | one row per |
|---|---|---|
| estimator_timing.csv | /benchmark/estimator_timing | estimator update |
| estimator_state.csv | /seb_online_estimator/state | estimate (same sample_id as timing) |
| base_state.csv | /base_state | estimate sent to the MPC (VALID/DEGRADED only) |
| mpc_state_consumption.csv | /benchmark/mpc_state_consumption | control step: state used, state_age_ms, mpc_cost of that step |
| mpc_cost.csv | /mpc_cost | control step |
| resources.csv | /benchmark/resources | 0.5 s sample of the estimator process |
| diagnostics.csv | /diagnostics | 1 s pipeline status |
| lowstate.csv | /lowstate | raw robot message |
| events.csv | seb_online run log | pipeline event (holds, restarts, drops) |
| run_config.yaml | seb_online run log | all parameters of the run |
| samples.csv | seb_online run log | per-sample log of the WHOLE run (also before/after the bag) |

Times: `*_ns` integer ns (ROS clock, Unix epoch); `bag_ns` = recorder reception;
`t_s` = bag_ns since the first message of the bag (common to all files of a bag).
Joins: `sample_id` (timing, state, samples.csv) = `sequence_id` (base_state,
mpc_state_consumption) modulo 2^32.

Notes:
- `cpu_percent_one_core`: % of one core, can exceed 100 (max 100 * num_cpus).
- `status` INITIALIZING samples include allocations (~35 ms for a new smoother):
  exclude them from timing statistics.
- `lowstate.csv`: motor (`m0..m11`) and `foot_force_0..3` indices in the raw Unitree
  message order (FR, FL, RR, RL as documented by Unitree); contacts in the
  estimator files are LF, RF, LH, RH (= FL, FR, RL, RR).
- `diagnostics.csv` omits events.no_stance_hold / events.hold_restart (wrong in
  bags recorded before the 2026-10-21 counter fix): use events.csv.
- 2026-10-21 bags: smoother window 6 overruns the 2 ms budget (DEGRADED samples,
  backlog/stale drops, state age ~100 ms = queue capacity); bench_smoother_03 has a
  slower MPC loop (~270 Hz) for the whole run.
"""


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bags_dir")
    ap.add_argument("out_dir")
    ap.add_argument("--runs-dir", default="~/.ros/seb_online", help="seb_online run logs ('' to skip)")
    args = ap.parse_args()

    index = []
    for bag in sorted(glob.glob(os.path.join(args.bags_dir, "*", "metadata.yaml"))):
        bag_dir = os.path.dirname(bag)
        name = os.path.basename(bag_dir)
        meta = yaml.safe_load(open(bag))["rosbag2_bagfile_information"]
        out = os.path.join(args.out_dir, name)
        os.makedirs(out, exist_ok=True)
        print(f"{name} ...", flush=True)
        frames = read_bag(bag_dir)

        # mpc_cost is published in the same control step as mpc_state_consumption, ~30 us
        # after it (both after the control signal): attach it by step when the counts
        # match and the pairing is aligned (cost received just after its consumption).
        cons, cost = frames.get("mpc_state_consumption"), frames.get("mpc_cost")
        if cons is not None and cost is not None and len(cons) == len(cost) and len(cons) > 1:
            lag = cost.bag_ns.values - cons.bag_ns.values
            if abs(np.median(lag)) < 0.25 * np.median(np.diff(cons.consume_ns)):
                cons["mpc_cost"] = cost.mpc_cost.values
        for fname, df in frames.items():
            df.to_csv(os.path.join(out, fname + ".csv"), index=False)

        run = find_run(args.runs_dir, meta["starting_time"]["nanoseconds_since_epoch"])
        cfg = ""
        if run:
            for f in ["events.csv", "run_config.yaml", "samples.csv"]:
                if os.path.exists(os.path.join(run, f)):
                    shutil.copy(os.path.join(run, f), out)
            cfg = open(os.path.join(run, "run_config.yaml")).read()

        timing = frames.get("estimator_timing")
        estimator = timing.estimator.iloc[0] if timing is not None else config_value(cfg, "estimator.type")
        events = pd.read_csv(os.path.join(out, "events.csv")) if run else None
        count = (lambda e: int((events.event == e).sum())) if events is not None else (lambda e: None)
        index.append(dict(
            bag=name, estimator=estimator,
            smoother_window=config_value(cfg, "smoother.window_size") if estimator == "invariant_smoother" else "",
            run_log=os.path.basename(run) if run else None,
            bag_start_ns=meta["starting_time"]["nanoseconds_since_epoch"], duration_s=meta["duration"]["nanoseconds"] * 1e-9,
            n_lowstate=len(frames["lowstate"]) if "lowstate" in frames else 0,
            n_estimates=len(timing) if timing is not None else 0,
            n_degraded=int((timing.status == "DEGRADED").sum()) if timing is not None else None,
            backlog_drops=count("estimator_backlog_drop"), stale_drops=count("stale_input"),
            no_stance_hold=count("no_stance_hold"), hold_restart=count("hold_restart"),
            n_mpc_steps=len(cons) if cons is not None else 0,
            mpc_loop_hz_median=round(1e9 / np.median(np.diff(cons.consume_ns)), 1) if cons is not None and len(cons) > 1 else None,
            files=" ".join(sorted(os.listdir(out)))))

    pd.DataFrame(index).to_csv(os.path.join(args.out_dir, "runs.csv"), index=False)
    with open(os.path.join(args.out_dir, "README.md"), "w") as f:
        f.write(README)
    print(f"wrote {len(index)} bags to {args.out_dir}")


if __name__ == "__main__":
    main()
