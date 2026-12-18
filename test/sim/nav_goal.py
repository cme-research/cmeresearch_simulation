#!/usr/bin/env python3
# Copyright 2026 CME Research
# SPDX-License-Identifier: GPL-3.0-only
"""
Send one Nav2 NavigateToPose goal and report how it ended.

usage: nav_goal.py <x> <y> [<yaw>] [--timeout 120]

Prints the result status (4 = succeeded) and where the robot really stopped
(ground truth), and exits 1 unless the goal succeeded.
"""
import argparse
import math
import sys

from action_msgs.msg import GoalStatus
from common import sim_node, spin_until, Truth
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('x', type=float)
    parser.add_argument('y', type=float)
    parser.add_argument('yaw', type=float, nargs='?', default=0.0)
    parser.add_argument('--timeout', type=float, default=120.0)
    args = parser.parse_args()

    node = sim_node('sim_test_nav_goal')
    truth = Truth(node)
    client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
    if not client.wait_for_server(timeout_sec=30.0):
        print('goal: navigate_to_pose not available')
        return 1
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.header.stamp = node.get_clock().now().to_msg()
    goal.pose.pose.position.x, goal.pose.pose.position.y = args.x, args.y
    goal.pose.pose.orientation.z = math.sin(args.yaw / 2.0)
    goal.pose.pose.orientation.w = math.cos(args.yaw / 2.0)
    sent = client.send_goal_async(goal)
    spin_until(node, sent.done, 10.0)
    handle = sent.result() if sent.done() else None
    if handle is None or not handle.accepted:
        print(f'goal ({args.x}, {args.y}): rejected')
        return 1
    result = handle.get_result_async()
    finished = spin_until(node, result.done, args.timeout)
    if not finished:
        handle.cancel_goal_async()
        spin_until(node, lambda: False, 2.0)
    status = result.result().status if finished else 'timeout'
    spin_until(node, lambda: truth.pose is not None, 2.0)
    where = ''
    if truth.pose is not None:
        x, y, _ = truth.pose
        where = f', robot at ({x:.2f}, {y:.2f}), {math.hypot(x - args.x, y - args.y):.3f} m ' \
                'from the goal'
    print(f'goal ({args.x}, {args.y}): status {status} (4=succeeded){where}')
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if status == GoalStatus.STATUS_SUCCEEDED else 1


if __name__ == '__main__':
    sys.exit(main())
