#!/usr/bin/env python3
# Copyright 2026 CME Research
# SPDX-License-Identifier: GPL-3.0-only
"""
Compare the wheel odometry with the ground truth (/truth).

usage: odom_error.py <label> [--topic /cmexa_base_diff_controller/odom] [--max-error M]

The odometry starts at the robot's start pose like /truth, so both are
compared directly (latest message of each, the robot should stand still).
Prints
  <label> odom vs truth: 0.123 m, yaw 4.5 deg (odom (x, y), truth (x, y))
Only with --max-error it exits 1 if the translation error is larger; without
it the result is for information (odometry drifts, slam_toolbox corrects it).
"""
import argparse
import math
import sys

from common import angle_diff, sim_node, spin_until, Truth, yaw_of
from nav_msgs.msg import Odometry
import rclpy


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('label')
    parser.add_argument('--topic', default='/cmexa_base_diff_controller/odom')
    parser.add_argument('--max-error', type=float)
    args = parser.parse_args()

    node = sim_node('sim_test_odom_error')
    truth = Truth(node)
    odom = []
    node.create_subscription(Odometry, args.topic, lambda msg: odom.append(msg), 10)
    if not spin_until(node, lambda: odom and truth.msg is not None, 10.0):
        print(f'{args.label} odom vs truth: no {args.topic} or /truth')
        return 1
    spin_until(node, lambda: False, 0.5)
    pose = odom[-1].pose.pose
    tx, ty, tyaw = truth.pose
    error = math.hypot(pose.position.x - tx, pose.position.y - ty)
    yaw_error = abs(angle_diff(yaw_of(pose.orientation), tyaw))
    ok = args.max_error is None or error <= args.max_error
    print(f'{args.label} odom vs truth: {error:.3f} m, yaw {math.degrees(yaw_error):.1f} deg '
          f'(odom ({pose.position.x:.3f}, {pose.position.y:.3f}), truth ({tx:.3f}, {ty:.3f}))'
          + ('' if ok else f'  > {args.max_error} m: FAIL'))
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
