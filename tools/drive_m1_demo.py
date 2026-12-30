#!/usr/bin/env python3
"""Publishes a deterministic Ackermann-feasible TwistStamped maneuver on /cmd_vel.

Used to generate reproducible MCAP datasets in Gazebo Harmonic for quantifying
slip-induced wheel odometry drift (M1) and benchmarking EKF estimators (M2).
"""

from __future__ import annotations

import argparse
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.parameter import Parameter

# (duration_s, linear_x_mps, angular_z_rad_s) — collision-free yard U-turn + S-curve
MANEUVER_SEGMENTS: tuple[tuple[float, float, float], ...] = (
    (1.5, 2.0, 0.0),    # Straight acceleration across spawn apron
    (6.8, 2.0, 0.45),   # 180-deg left U-turn (R ~ 4.44 m, delta ~ 0.49 rad)
    (2.5, 2.0, 0.36),   # South-west arc toward central courtyard
    (4.0, 2.0, -0.40),  # Right S-curve recovery across central apron
    (2.0, 2.0, 0.0),    # Final straight run
    (1.5, 0.0, 0.0),    # Controlled stop
)


class DeterministicDriver(Node):
    def __init__(self, topic: str, rate_hz: float) -> None:
        super().__init__(
            "dauernav_m1_driver",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        self._pub = self.create_publisher(TwistStamped, topic, 10)
        self._rate_hz = rate_hz

    def _sim_now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _publish(self, linear_x: float, angular_z: float) -> None:
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_footprint"
        msg.twist.linear.x = float(linear_x)
        msg.twist.angular.z = float(angular_z)
        self._pub.publish(msg)

    def wait_for_sim_clock(self, timeout_wall_s: float = 20.0) -> bool:
        deadline = time.monotonic() + timeout_wall_s
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self._sim_now_s() > 0.0:
                return True
        return False

    def execute(self) -> None:
        if not self.wait_for_sim_clock():
            raise RuntimeError("Timed out waiting for simulated /clock")

        period_sim_s = 1.0 / self._rate_hz
        start_sim_s = self._sim_now_s()
        last_pub_sim_s = -period_sim_s
        total_duration_s = sum(seg[0] for seg in MANEUVER_SEGMENTS)
        self.get_logger().info(
            f"Executing deterministic M1 maneuver ({total_duration_s:.1f} s sim time)"
        )

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)
            elapsed = self._sim_now_s() - start_sim_s
            if elapsed >= total_duration_s:
                break
            if elapsed - last_pub_sim_s < period_sim_s:
                continue

            accum = 0.0
            cmd_v, cmd_w = 0.0, 0.0
            for dur, lin_v, ang_w in MANEUVER_SEGMENTS:
                accum += dur
                if elapsed <= accum:
                    cmd_v, cmd_w = lin_v, ang_w
                    break
            self._publish(cmd_v, cmd_w)
            last_pub_sim_s = elapsed

        # Publish zero velocity briefly to guarantee a clean halt.
        stop_start_s = self._sim_now_s()
        last_stop_pub = -period_sim_s
        while rclpy.ok() and (self._sim_now_s() - stop_start_s) < 0.5:
            rclpy.spin_once(self, timeout_sec=0.01)
            elapsed_stop = self._sim_now_s() - stop_start_s
            if elapsed_stop - last_stop_pub >= period_sim_s:
                self._publish(0.0, 0.0)
                last_stop_pub = elapsed_stop
        self.get_logger().info("Deterministic M1 maneuver complete.")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", default="/cmd_vel")
    parser.add_argument("--rate-hz", type=float, default=20.0)
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    driver = DeterministicDriver(topic=args.topic, rate_hz=args.rate_hz)
    try:
        driver.execute()
    finally:
        driver.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
