#!/usr/bin/env python3
# Copyright 2026 CME Research
# SPDX-License-Identifier: GPL-3.0-only
"""
Drive the simulated robot a loop through the room, like a person would.

usage: drive.py [--topic /teleop/cmd_vel] [--route mini_room]

Steers by the ground truth (/truth), so wheel slip does not change the route,
and sends TwistStamped to a twist_mux input (default the joystick's), which
forwards it to the drive controller as on the robot. Turns on the spot, then
drives straight to each waypoint; ends at the start, facing +x.
"""
import argparse
import math
import sys
import time

from common import angle_diff, sim_node, spin_until, Truth
from geometry_msgs.msg import TwistStamped
import rclpy

# Waypoints (x, y) in the map start frame, cmexamini world (8 x 6 m room).
ROUTES = {
    'mini_room': [(2.0, 0.0), (3.3, 0.1), (4.8, 0.1), (5.1, -1.0), (5.1, 0.3), (3.3, 0.9),
                  (1.4, 1.0), (0.0, 1.8), (-1.0, 0.8), (0.0, 0.0)],
}
SPEED = 0.25          # m/s
TURN_SPEED = 0.6      # rad/s
REACHED = 0.08        # m
ALIGNED = 0.08        # rad
LEG_TIMEOUT = 60.0    # wall seconds per waypoint


def clamp(value: float, limit: float) -> float:
    """Clamp value to [-limit, limit]."""
    return max(-limit, min(limit, value))


def command(pose, target, turning: bool):
    """
    Return (v, w, turning) to go from pose (x, y, yaw) towards target (x, y).

    Turns on the spot while the heading error is large, then drives with a
    small heading correction.
    """
    dx, dy = target[0] - pose[0], target[1] - pose[1]
    error = angle_diff(math.atan2(dy, dx), pose[2])
    if turning or abs(error) > 0.5:
        if abs(error) < ALIGNED:
            return 0.0, 0.0, False
        return 0.0, math.copysign(max(0.25, min(TURN_SPEED, 1.5 * abs(error))), error), True
    distance = math.hypot(dx, dy)
    return min(SPEED, 0.2 + distance), clamp(2.0 * error, TURN_SPEED), False


class Driver:
    """Publishes velocity commands following the truth pose."""

    def __init__(self, topic: str) -> None:
        self.node = sim_node('sim_test_drive')
        self.truth = Truth(self.node)
        self.pub = self.node.create_publisher(TwistStamped, topic, 10)

    def send(self, v: float, w: float) -> None:
        msg = TwistStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x, msg.twist.angular.z = float(v), float(w)
        self.pub.publish(msg)

    def go_to(self, target) -> bool:
        turning = True
        end = time.monotonic() + LEG_TIMEOUT
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            pose = self.truth.pose
            if math.hypot(target[0] - pose[0], target[1] - pose[1]) < REACHED:
                return True
            v, w, turning = command(pose, target, turning)
            self.send(v, w)
        return False

    def turn_to(self, yaw: float) -> bool:
        end = time.monotonic() + LEG_TIMEOUT
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            error = angle_diff(yaw, self.truth.pose[2])
            if abs(error) < ALIGNED:
                return True
            self.send(0.0, math.copysign(max(0.25, min(TURN_SPEED, 1.5 * abs(error))), error))
        return False

    def stop(self) -> None:
        for _ in range(5):
            self.send(0.0, 0.0)
            time.sleep(0.05)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('--topic', default='/teleop/cmd_vel')
    parser.add_argument('--route', default='mini_room', choices=sorted(ROUTES))
    args = parser.parse_args()
    driver = Driver(args.topic)
    ok = spin_until(driver.node, lambda: driver.truth.pose is not None, 20.0)
    if not ok:
        print('drive: no /truth')
        return 1
    start = time.monotonic()
    for target in ROUTES[args.route]:
        if not driver.go_to(target):
            print(f'drive: waypoint {target} not reached, truth {driver.truth.pose}')
            ok = False
            break
    ok = ok and driver.turn_to(0.0)
    driver.stop()
    x, y, yaw = driver.truth.pose
    print(f'drive: {"done" if ok else "FAILED"} in {time.monotonic() - start:.0f} s, '
          f'truth x {x:.3f} y {y:.3f} yaw {math.degrees(yaw):.1f} deg')
    driver.node.destroy_node()
    rclpy.try_shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
