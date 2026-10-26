#!/usr/bin/env python3

import argparse
import csv
import math
from bisect import bisect_left
from pathlib import Path
from typing import List, Tuple


VelRec = Tuple[float, float, float, float]  # (t, vx, vy, vz)
TIME_CANDIDATES = ("t_abs", "t", "time", "timestamp", "stamp")

# Default sequence folder (relative to repo root)
DATASET_DIR = "data/anymalD_grandtour/CYN-1"

# Rotations estimator frame -> groundtruth frame. By default they are computed for the
# evaluated sequence with the Umeyama alignment of its TUM trajectories (as evo_ape -a,
# no scale): they depend on the initial heading, i.e. on the sequence. The fixed matrices
# below are the ones used for the CYN-1 results of the paper (--paper-rotations).
ROT_MUSE = (
    (0.71744476, -0.69589424, -0.03168947),
    (0.69644101, 0.71754045, 0.01027768),
    (0.01558629, -0.02944351, 0.99944492),
)

ROT_IEKF = (
    (0.71849142, -0.69482244, -0.03149382),
    (0.69527739, 0.71872202, 0.00529164),
    (0.01895855, -0.02569894, 0.99948994),
)

ROT_IS = (
    (0.71790964, -0.69544522, -0.03101111),
    (0.69589757, 0.71811755, 0.00580931),
    (0.01822957, -0.02575112, 0.99950216),
)


def parse_float(value: str) -> float | None:
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def read_velocity_csv(path: Path) -> List[VelRec]:
    if not path.exists():
        raise FileNotFoundError(f"File not found: {path}")

    records: List[VelRec] = []
    with path.open("r", newline="") as f:
        reader = csv.DictReader(f)
        headers = set(reader.fieldnames or [])

        for req in ("vx", "vy", "vz"):
            if req not in headers:
                raise ValueError(f"{path} is missing required column '{req}'")

        time_col = next((c for c in TIME_CANDIDATES if c in headers), None)
        if time_col is None:
            candidates = ", ".join(TIME_CANDIDATES)
            raise ValueError(
                f"{path} is missing a timestamp column (expected one of: {candidates})"
            )

        for row in reader:
            t = parse_float(row.get(time_col, ""))
            vx = parse_float(row.get("vx", ""))
            vy = parse_float(row.get("vy", ""))
            vz = parse_float(row.get("vz", ""))
            if t is None or vx is None or vy is None or vz is None:
                continue

            records.append((t, vx, vy, vz))

    if not records:
        raise ValueError(f"No valid timestamped velocity rows found in {path}")
    return records


def align_records(gt: List[VelRec], est: List[VelRec]) -> Tuple[List[VelRec], List[VelRec], str]:
    if not gt or not est:
        raise ValueError("GT and EST records must both be non-empty")

    gt_sorted_with_duplicates = sorted(gt, key=lambda r: r[0])
    gt_sorted: List[VelRec] = []
    for record in gt_sorted_with_duplicates:
        if not gt_sorted or record[0] != gt_sorted[-1][0]:
            gt_sorted.append(record)

    est_sorted = sorted(est, key=lambda r: r[0])
    gt_times = [r[0] for r in gt_sorted]

    gt_aligned: List[VelRec] = []
    est_aligned: List[VelRec] = []

    for est_record in est_sorted:
        t = est_record[0]
        if t < gt_times[0] or t > gt_times[-1]:
            continue

        right = bisect_left(gt_times, t)
        if right < len(gt_sorted) and gt_times[right] == t:
            gt_record = gt_sorted[right]
        else:
            left = right - 1
            t0, vx0, vy0, vz0 = gt_sorted[left]
            t1, vx1, vy1, vz1 = gt_sorted[right]
            alpha = (t - t0) / (t1 - t0)
            gt_record = (
                t,
                vx0 + alpha * (vx1 - vx0),
                vy0 + alpha * (vy1 - vy0),
                vz0 + alpha * (vz1 - vz0),
            )

        gt_aligned.append(gt_record)
        est_aligned.append(est_record)

    if not gt_aligned:
        raise ValueError("GT and EST timestamp ranges do not overlap")

    return gt_aligned, est_aligned, "timestamp interpolation (GT -> EST)"


def mat3_vec3_mul(R, v):
    return (
        R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2],
        R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2],
        R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2],
    )


def rotate_records(records: List[VelRec], R) -> List[VelRec]:
    out: List[VelRec] = []
    for t, vx, vy, vz in records:
        rx, ry, rz = mat3_vec3_mul(R, (vx, vy, vz))
        out.append((t, rx, ry, rz))
    return out


def compute_rmse(gt: List[VelRec], est: List[VelRec]) -> Tuple[float, float, float, float]:
    if len(gt) != len(est) or len(gt) == 0:
        raise ValueError("Aligned arrays must have same non-zero length")

    se_x = se_y = se_z = se_norm = 0.0
    n = len(gt)

    for g, e in zip(gt, est):
        ex = e[1] - g[1]
        ey = e[2] - g[2]
        ez = e[3] - g[3]
        se_x += ex * ex
        se_y += ey * ey
        se_z += ez * ez
        se_norm += ex * ex + ey * ey + ez * ez

    rmse_x = math.sqrt(se_x / n)
    rmse_y = math.sqrt(se_y / n)
    rmse_z = math.sqrt(se_z / n)
    rmse_vec = math.sqrt(se_norm / n)
    return rmse_x, rmse_y, rmse_z, rmse_vec


def evaluate(gt_path: Path, est_path: Path, label: str, R_est_to_gt) -> None:
    gt = read_velocity_csv(gt_path)
    est = read_velocity_csv(est_path)

    gt_a, est_a, mode = align_records(gt, est)
    est_a = rotate_records(est_a, R_est_to_gt)  # rotate velocities into GT frame

    rmse_x, rmse_y, rmse_z, rmse_vec = compute_rmse(gt_a, est_a)

    print(f"{label}:")
    print(f"  files         : GT={gt_path} | EST={est_path}")
    print(f"  aligned by    : {mode}")
    print(f"  frame align   : applied R_est_to_gt")
    print(f"  samples       : {len(gt_a)}")
    print(f"  RMSE vx [m/s] : {rmse_x:.6f}")
    print(f"  RMSE vy [m/s] : {rmse_y:.6f}")
    print(f"  RMSE vz [m/s] : {rmse_z:.6f}")
    print(f"  RMSE |v| [m/s]: {rmse_vec:.6f}")
    print("")


def umeyama_rotation(gt_tum: Path, est_tum: Path):
    """Rotation of the Umeyama alignment est -> gt of two TUM trajectories (as evo_ape -a)."""
    from evo.core import sync
    from evo.tools import file_interface

    gt = file_interface.read_tum_trajectory_file(str(gt_tum))
    est = file_interface.read_tum_trajectory_file(str(est_tum))
    gt, est = sync.associate_trajectories(gt, est)
    r, _, _ = est.align(gt, correct_scale=False)
    return tuple(tuple(float(x) for x in row) for row in r)


def main() -> None:
    # script path: <repo>/data_process/scripts/compute_vel_rmse.py
    repo_root = Path(__file__).resolve().parents[2]
    ap = argparse.ArgumentParser(description="Velocity RMSE of MUSE / IEKF / IS against the ground truth")
    ap.add_argument("dataset", nargs="?", default=str(repo_root / DATASET_DIR), help="sequence folder")
    ap.add_argument("--gt", default="groundtruth_vel.csv",
                    help="ground-truth file in the sequence folder. groundtruth_vel.csv has the velocity in the "
                         "estimators' axes (vy, vx, -vz of the CPT7 odometry); groundtruth.csv keeps the raw CPT7 "
                         "axes and gives a frame mismatch of ~0.6 m/s on x and y")
    ap.add_argument("--paper-rotations", action="store_true",
                    help="use the fixed CYN-1 rotations of the paper instead of aligning this sequence")
    args = ap.parse_args()
    dataset_dir = Path(args.dataset).resolve()

    gt_path = dataset_dir / args.gt
    runs = [("MUSE", "muse/fused_state.csv", "muse_traj_tum.csv", ROT_MUSE),
            ("IEKF", "iekf/fused_state.csv", "iekf_traj_tum.csv", ROT_IEKF),
            ("INVARIANT_SMOOTHER", "invariant_smoother/fused_state.csv", "is_traj_tum.csv", ROT_IS)]
    for label, est, tum, rot_paper in runs:
        if not (dataset_dir / est).exists():
            print(f"{label}: [SKIP] not found: {dataset_dir / est}\n")
            continue
        if args.paper_rotations:
            rot = rot_paper
        else:
            tum_dir = dataset_dir / "tum"
            if not (tum_dir / tum).exists():
                print(f"{label}: [SKIP] {tum_dir / tum} missing: run convert_to_tum.py in {dataset_dir} first\n")
                continue
            rot = umeyama_rotation(tum_dir / "groundtruth_traj_tum.csv", tum_dir / tum)
        evaluate(gt_path, dataset_dir / est, label, rot)


if __name__ == "__main__":
    main()
