#!/usr/bin/env python3
# Copyright 2026 CME Research
# SPDX-License-Identifier: GPL-3.0-only
"""
Compare the localization (map -> base_link) with the ground truth (/truth).

usage: pose_error.py <label> [--seconds 5] [--max-error 0.10] [--wait 30]

Each /truth message is compared with the TF at its own stamp. Prints
  <label> pose error: mean 0.012 max 0.015 m, yaw 0.4 deg (n samples)
and exits 1 if there is no map -> base_link or the max error exceeds --max-error.
"""
import argparse
from collections import deque
import math
import sys
import time

from common import angle_diff, sim_node, spin_until, Truth, yaw_of
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, ExtrapolationException, TransformException, TransformListener


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('label')
    parser.add_argument('--seconds', type=float, default=5.0)
    parser.add_argument('--max-error', type=float, default=0.10)
    parser.add_argument('--wait', type=float, default=30.0,
                        help='wall seconds to wait for map -> base_link')
    args = parser.parse_args()

    node = sim_node('sim_test_pose_error')
    buf = Buffer(cache_time=Duration(seconds=30))
    TransformListener(buf, node)
    truth = Truth(node)

    def tf_ready() -> bool:
        return truth.msg is not None and buf.can_transform('map', 'base_link', Time())

    if not spin_until(node, tf_ready, args.wait):
        print(f'{args.label} pose error: NO map -> base_link TF')
        return 1
    # Compare each /truth message once TF has caught up with its stamp (the
    # odometry TF comes at the controller rate, /truth at 20 Hz).
    pending = deque()
    node.create_subscription(PoseStamped, '/truth', lambda msg: pending.append(msg), 50)
    errors, yaw_errors = [], []
    end = time.monotonic() + args.seconds
    while time.monotonic() < end or (pending and time.monotonic() < end + 2.0):
        rclpy.spin_once(node, timeout_sec=0.05)
        while pending:
            msg = pending[0]
            stamp = Time.from_msg(msg.header.stamp)
            try:
                tf = buf.lookup_transform('map', 'base_link', stamp)
            except ExtrapolationException as e:
                if 'past' in str(e):
                    pending.popleft()
                    continue
                break   # TF not there yet, try again after spinning
            except TransformException:
                pending.popleft()
                continue
            pending.popleft()
            t, p = tf.transform.translation, msg.pose.position
            errors.append(math.hypot(t.x - p.x, t.y - p.y))
            yaw_errors.append(abs(angle_diff(yaw_of(tf.transform.rotation),
                                             yaw_of(msg.pose.orientation))))
    node.destroy_node()
    rclpy.try_shutdown()
    if not errors:
        print(f'{args.label} pose error: NO samples (no TF at the /truth stamps)')
        return 1
    worst = max(errors)
    print(f'{args.label} pose error: mean {sum(errors) / len(errors):.3f} max {worst:.3f} m, '
          f'yaw {math.degrees(max(yaw_errors)):.1f} deg ({len(errors)} samples)'
          + ('' if worst <= args.max_error else f'  > {args.max_error} m: FAIL'))
    return 0 if worst <= args.max_error else 1


if __name__ == '__main__':
    sys.exit(main())
