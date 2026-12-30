#!/usr/bin/env python3
"""Quantifies raw wheel odometry error against ground truth from a ROS 2 MCAP recording.

Reads `nav_msgs/msg/Odometry` messages from an MCAP rosbag2 directory (or `.mcap` file),
interpolates ground-truth SE(2) poses onto the estimated odometry timestamps, and computes
position RMSE, max/final position error, heading RMSE, path length, and drift ratio.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
import pathlib
import sys
from dataclasses import asdict, dataclass


@dataclass(frozen=True)
class StampedPose2D:
    time_s: float
    x_m: float
    y_m: float
    yaw_rad: float


@dataclass(frozen=True)
class OdometryReport:
    gt_topic: str
    odom_topic: str
    sample_count: int
    duration_s: float
    reference_path_length_m: float
    position_rmse_m: float
    max_position_error_m: float
    final_position_error_m: float
    yaw_rmse_rad: float
    max_yaw_error_rad: float
    final_yaw_error_rad: float
    drift_ratio: float
    drift_percent: float


def normalize_angle(radians: float) -> float:
    two_pi = 2.0 * math.pi
    wrapped = math.fmod(radians + math.pi, two_pi)
    if wrapped <= 0.0:
        wrapped += two_pi
    return wrapped - math.pi


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def interpolate_pose(a: StampedPose2D, b: StampedPose2D, time_s: float) -> StampedPose2D:
    dt = b.time_s - a.time_s
    alpha = 0.0 if dt <= 0.0 else (time_s - a.time_s) / dt
    dyaw = normalize_angle(b.yaw_rad - a.yaw_rad)
    return StampedPose2D(
        time_s=time_s,
        x_m=a.x_m + alpha * (b.x_m - a.x_m),
        y_m=a.y_m + alpha * (b.y_m - a.y_m),
        yaw_rad=normalize_angle(a.yaw_rad + alpha * dyaw),
    )


def align_to_origin(poses: list[StampedPose2D]) -> list[StampedPose2D]:
    if not poses:
        return []
    origin = poses[0]
    cos_y = math.cos(-origin.yaw_rad)
    sin_y = math.sin(-origin.yaw_rad)
    aligned: list[StampedPose2D] = []
    for p in poses:
        dx = p.x_m - origin.x_m
        dy = p.y_m - origin.y_m
        aligned.append(
            StampedPose2D(
                time_s=p.time_s,
                x_m=cos_y * dx - sin_y * dy,
                y_m=sin_y * dx + cos_y * dy,
                yaw_rad=normalize_angle(p.yaw_rad - origin.yaw_rad),
            )
        )
    return aligned


def compute_metrics(
    gt_poses: list[StampedPose2D],
    odom_poses: list[StampedPose2D],
    gt_topic: str,
    odom_topic: str,
    max_dt_s: float = 0.1,
    align_initial: bool = True,
) -> OdometryReport:
    if len(gt_poses) < 2:
        raise ValueError(f"Need at least 2 ground-truth poses on '{gt_topic}', got {len(gt_poses)}")
    if len(odom_poses) < 2:
        raise ValueError(f"Need at least 2 odometry poses on '{odom_topic}', got {len(odom_poses)}")

    gt_times = [p.time_s for p in gt_poses]
    matched_gt: list[StampedPose2D] = []
    matched_est: list[StampedPose2D] = []

    for est in odom_poses:
        if est.time_s < gt_times[0] or est.time_s > gt_times[-1]:
            continue
        idx = bisect.bisect_right(gt_times, est.time_s)
        idx = min(max(idx, 1), len(gt_poses) - 1)
        left, right = gt_poses[idx - 1], gt_poses[idx]
        if (right.time_s - left.time_s) > max_dt_s:
            continue
        matched_gt.append(interpolate_pose(left, right, est.time_s))
        matched_est.append(est)

    if len(matched_gt) < 2:
        raise ValueError("No overlapping ground-truth and odometry samples within max_dt_s")

    if align_initial:
        matched_gt = align_to_origin(matched_gt)
        matched_est = align_to_origin(matched_est)

    sum_sq_pos = 0.0
    sum_sq_yaw = 0.0
    max_pos = 0.0
    max_yaw = 0.0
    path_len = 0.0
    final_pos = 0.0
    final_yaw = 0.0

    for i, (ref, est) in enumerate(zip(matched_gt, matched_est)):
        if i > 0:
            prev = matched_gt[i - 1]
            path_len += math.hypot(ref.x_m - prev.x_m, ref.y_m - prev.y_m)
        pos_err = math.hypot(est.x_m - ref.x_m, est.y_m - ref.y_m)
        yaw_err = abs(normalize_angle(est.yaw_rad - ref.yaw_rad))
        sum_sq_pos += pos_err * pos_err
        sum_sq_yaw += yaw_err * yaw_err
        max_pos = max(max_pos, pos_err)
        max_yaw = max(max_yaw, yaw_err)
        final_pos = pos_err
        final_yaw = yaw_err

    n = len(matched_gt)
    drift_ratio = final_pos / path_len if path_len > 0.0 else 0.0
    return OdometryReport(
        gt_topic=gt_topic,
        odom_topic=odom_topic,
        sample_count=n,
        duration_s=matched_gt[-1].time_s - matched_gt[0].time_s,
        reference_path_length_m=path_len,
        position_rmse_m=math.sqrt(sum_sq_pos / n),
        max_position_error_m=max_pos,
        final_position_error_m=final_pos,
        yaw_rmse_rad=math.sqrt(sum_sq_yaw / n),
        max_yaw_error_rad=max_yaw,
        final_yaw_error_rad=final_yaw,
        drift_ratio=drift_ratio,
        drift_percent=drift_ratio * 100.0,
    )


def read_odometry_from_mcap(
    bag_path: pathlib.Path, gt_topic: str, odom_topic: str
) -> tuple[list[StampedPose2D], list[StampedPose2D]]:
    import rosbag2_py
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message

    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=str(bag_path), storage_id="mcap")
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr", output_serialization_format="cdr"
    )
    reader.open(storage_options, converter_options)
    reader.set_filter(rosbag2_py.StorageFilter(topics=[gt_topic, odom_topic]))

    gt_poses: list[StampedPose2D] = []
    odom_poses: list[StampedPose2D] = []

    while reader.has_next():
        topic, data, bag_timestamp_ns = reader.read_next()
        msg = deserialize_message(data, Odometry)
        stamp = msg.header.stamp
        stamp_s = stamp.sec + stamp.nanosec * 1e-9
        time_s = stamp_s if stamp_s > 0.0 else bag_timestamp_ns * 1e-9
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        pose = StampedPose2D(
            time_s=time_s,
            x_m=float(pos.x),
            y_m=float(pos.y),
            yaw_rad=yaw_from_quaternion(ori.x, ori.y, ori.z, ori.w),
        )
        if topic == gt_topic:
            gt_poses.append(pose)
        elif topic == odom_topic:
            odom_poses.append(pose)

    gt_poses.sort(key=lambda p: p.time_s)
    odom_poses.sort(key=lambda p: p.time_s)
    return gt_poses, odom_poses


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag_path", type=pathlib.Path, help="Path to MCAP bag directory or file")
    parser.add_argument("--gt-topic", default="/ground_truth/odom")
    parser.add_argument("--odom-topic", default="/wheel_odom")
    parser.add_argument("--max-dt-s", type=float, default=0.1)
    parser.add_argument(
        "--no-align-initial",
        action="store_true",
        help="Compare poses directly without shifting both trajectories to a common start pose",
    )
    parser.add_argument("--json-out", type=pathlib.Path, default=None)
    args = parser.parse_args()

    gt_poses, odom_poses = read_odometry_from_mcap(args.bag_path, args.gt_topic, args.odom_topic)
    report = compute_metrics(
        gt_poses,
        odom_poses,
        gt_topic=args.gt_topic,
        odom_topic=args.odom_topic,
        max_dt_s=args.max_dt_s,
        align_initial=not args.no_align_initial,
    )

    print("DauerNav Odometry vs. Ground Truth Report")
    print("-----------------------------------------")
    print(f"Ground truth topic : {report.gt_topic}")
    print(f"Odometry topic     : {report.odom_topic}")
    print(f"Aligned samples    : {report.sample_count} ({report.duration_s:.2f} s)")
    print(f"Reference distance : {report.reference_path_length_m:.3f} m")
    print(f"Position RMSE      : {report.position_rmse_m:.4f} m")
    print(f"Max position error : {report.max_position_error_m:.4f} m")
    print(f"Final drift        : {report.final_position_error_m:.4f} m ({report.drift_percent:.2f}%)")
    print(f"Yaw RMSE           : {report.yaw_rmse_rad:.4f} rad ({math.degrees(report.yaw_rmse_rad):.2f} deg)")
    print(f"Max yaw error      : {report.max_yaw_error_rad:.4f} rad ({math.degrees(report.max_yaw_error_rad):.2f} deg)")

    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(asdict(report), indent=2) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
