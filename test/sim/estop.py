#!/usr/bin/env python3
# Copyright 2026 CME Research
# SPDX-License-Identifier: GPL-3.0-only
"""
Software e-stop checks against sm_robot, twist_mux and Nav2 in the simulation.

usage: estop.py stop <x> <y> [--via service|robot_cmd] [--drive 3] [--max-stop-time 1.0]
                     [--hold 10] [--limit 0.02]
       estop.py lock [--topic /teleop/cmd_vel] [--speed 0.2] [--seconds 2]
       estop.py reset-cmd
       estop.py state <state> [--e-stop true|false] [--timeout 5]
       estop.py still [--seconds 5]

stop       sends a Nav2 goal to (x, y), waits until the robot has driven
           --drive seconds, triggers the e-stop (/hardware/e_stop_trigger or
           /robot_cmd "emergency_stop"), then checks from /truth: linear speed
           below --limit within --max-stop-time and for --hold seconds after,
           the goal ends canceled or aborted, /robot_state is emergency_stop
           and /hardware/e_stop is true. Prints stop time and distance.
lock       publishes TwistStamped at --speed on --topic for --seconds (20 Hz)
           and checks that the robot does not move (e-stop lock in twist_mux)
reset-cmd  publishes "reset" on /robot_cmd
state      waits until /robot_state is <state> (and /hardware/e_stop as given)
still      checks that the robot does not move for --seconds
Exits 1 if a check fails. The software e-stop is a supplement to the hardware
e-stop, not a safety function; this tests the software chain only.

Movement limits of lock/still: 0.01 m and 1 degree.
"""
import argparse
import math
import sys
import time

from action_msgs.msg import GoalStatus
from cmeresearch_msgs.msg import RobotState
from common import sim_node, spin_until, yaw_of
from geometry_msgs.msg import PoseStamped, TwistStamped
from motion import analyse_stop, displacement
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

STATUS_NAMES = {GoalStatus.STATUS_SUCCEEDED: 'succeeded', GoalStatus.STATUS_CANCELED: 'canceled',
                GoalStatus.STATUS_ABORTED: 'aborted'}
MOVED = 0.01                   # m
TURNED = math.radians(1.0)     # rad
DRIVING = 0.05                 # m/s: the robot counts as driving above this


class Watch:
    """Collects /truth samples and the latest /robot_state and /hardware/e_stop."""

    def __init__(self, node: Node) -> None:
        self.node = node
        self.samples = []
        self.state = None
        self.e_stop = None
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(PoseStamped, '/truth', self._on_truth, 50)
        node.create_subscription(RobotState, '/robot_state', self._on_state, latched)
        node.create_subscription(Bool, '/hardware/e_stop', self._on_e_stop, latched)

    def _on_truth(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        self.samples.append((Time.from_msg(msg.header.stamp).nanoseconds * 1e-9,
                             p.x, p.y, yaw_of(msg.pose.orientation)))

    def _on_state(self, msg: RobotState) -> None:
        self.state = msg.state

    def _on_e_stop(self, msg: Bool) -> None:
        self.e_stop = msg.data

    def now(self) -> float:
        return self.node.get_clock().now().nanoseconds * 1e-9

    def spin(self, seconds: float) -> None:
        spin_until(self.node, lambda: False, seconds)

    def speed(self) -> float:
        """Linear speed over the last 0.2 s of /truth."""
        if len(self.samples) < 2:
            return 0.0
        t1, x1, y1, _ = self.samples[-1]
        old = [s for s in self.samples if t1 - s[0] >= 0.2]
        t0, x0, y0, _ = old[-1] if old else self.samples[0]
        return math.hypot(x1 - x0, y1 - y0) / (t1 - t0) if t1 > t0 else 0.0


def check_still(watch: Watch, seconds: float, label: str) -> bool:
    start = len(watch.samples)
    watch.spin(seconds)
    dist, turn = displacement(watch.samples[max(0, start - 1):])
    ok = dist < MOVED and turn < TURNED
    print(f'{label}: moved {dist:.4f} m, turned {math.degrees(turn):.2f} deg in {seconds:.0f} s'
          + ('' if ok else f'  > {MOVED} m / {math.degrees(TURNED):.0f} deg: FAIL'))
    return ok


def cmd_stop(args, node: Node, watch: Watch) -> bool:
    client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
    trigger = node.create_client(Trigger, '/hardware/e_stop_trigger')
    robot_cmd = node.create_publisher(String, '/robot_cmd', 10)
    if not client.wait_for_server(timeout_sec=30.0):
        print('e-stop: navigate_to_pose not available')
        return False
    if args.via == 'service' and not trigger.wait_for_service(timeout_sec=10.0):
        print('e-stop: /hardware/e_stop_trigger not available')
        return False
    spin_until(node, lambda: watch.state is not None, 5.0)
    if watch.state == RobotState.STATE_EMERGENCY_STOP:
        print('e-stop: robot is in emergency_stop before the test')
        return False
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.header.stamp = node.get_clock().now().to_msg()
    goal.pose.pose.position.x, goal.pose.pose.position.y = args.x, args.y
    goal.pose.pose.orientation.w = 1.0
    sent = client.send_goal_async(goal)
    spin_until(node, sent.done, 10.0)
    handle = sent.result() if sent.done() else None
    if handle is None or not handle.accepted:
        print(f'e-stop: goal ({args.x}, {args.y}) rejected')
        return False
    result = handle.get_result_async()
    # Wait until the robot drives, then let it drive --drive seconds.
    if not spin_until(node, lambda: watch.speed() > DRIVING, 30.0):
        print('e-stop: the robot did not start driving within 30 s')
        handle.cancel_goal_async()
        return False
    spin_until(node, result.done, args.drive)
    if result.done():
        print('e-stop: goal ended before the e-stop, choose one further away')
        return False

    t_trigger = watch.now()
    sent_wall = time.monotonic()
    if args.via == 'service':
        response = trigger.call_async(Trigger.Request())
        spin_until(node, response.done, 5.0)
        answer = response.result() if response.done() else None
        latency = time.monotonic() - sent_wall
        if answer is None or not answer.success:
            print(f'e-stop: /hardware/e_stop_trigger failed: {answer}')
            return False
        how = f'/hardware/e_stop_trigger (answered in {latency * 1000:.0f} ms)'
    else:
        robot_cmd.publish(String(data='emergency_stop'))
        how = '/robot_cmd "emergency_stop"'

    # Record until --hold seconds after the latest allowed stop (+ the speed window).
    record = args.max_stop_time + args.hold + 0.3
    finished = spin_until(node, result.done, record)
    remaining = record - (time.monotonic() - sent_wall)
    if remaining > 0:
        watch.spin(remaining)
    stop = analyse_stop(watch.samples, t_trigger, limit=args.limit)
    status = result.result().status if finished else None
    ok = True
    if stop.stop_time is None:
        print(f'e-stop via {how}: robot still moving after {record:.0f} s, '
              f'distance {stop.distance:.3f} m: FAIL')
        ok = False
    else:
        stop_ok = stop.stop_time <= args.max_stop_time
        hold_ok = stop.hold >= args.hold
        print(f'e-stop via {how}: speed at trigger {stop.speed_at_trigger:.3f} m/s, '
              f'below {args.limit} m/s after {stop.stop_time:.2f} s, '
              f'{stop.distance:.3f} m after the trigger'
              + ('' if stop_ok else f'  > {args.max_stop_time} s: FAIL'))
        print(f'e-stop hold: {stop.hold:.1f} s below {args.limit} m/s, max after the stop '
              f'{stop.max_speed_after:.4f} m/s, yaw rate {stop.max_yaw_rate_after:.4f} rad/s'
              + ('' if hold_ok else f'  < {args.hold} s: FAIL'))
        ok = stop_ok and hold_ok
    name = STATUS_NAMES.get(status, status) if finished else 'still running'
    goal_ok = status in (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED)
    print(f'e-stop goal ({args.x}, {args.y}): status {status} ({name})'
          + ('' if goal_ok else ', expected canceled (5) or aborted (6): FAIL'))
    watch.spin(0.5)
    state_ok = watch.state == RobotState.STATE_EMERGENCY_STOP and watch.e_stop is True
    print(f'e-stop state: /robot_state {watch.state}, /hardware/e_stop {watch.e_stop}'
          + ('' if state_ok else ': FAIL'))
    return ok and goal_ok and state_ok


def cmd_lock(args, node: Node, watch: Watch) -> bool:
    pub = node.create_publisher(TwistStamped, args.topic, 10)
    spin_until(node, lambda: len(watch.samples) > 2, 5.0)
    start = len(watch.samples)
    end = time.monotonic() + args.seconds
    while time.monotonic() < end:
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = args.speed
        pub.publish(msg)
        watch.spin(0.05)
    watch.spin(1.0)   # what the controller still does with the last command
    dist, turn = displacement(watch.samples[max(0, start - 1):])
    ok = dist < MOVED and turn < TURNED and watch.state == RobotState.STATE_EMERGENCY_STOP
    print(f'e-stop lock: {args.speed} m/s on {args.topic} for {args.seconds:.0f} s: moved '
          f'{dist:.4f} m, turned {math.degrees(turn):.2f} deg, /robot_state {watch.state}'
          + ('' if ok else ': FAIL'))
    return ok


def cmd_state(args, node: Node, watch: Watch) -> bool:
    want_e_stop = {'true': True, 'false': False}.get(args.e_stop)

    def reached() -> bool:
        return watch.state == args.state and (want_e_stop is None or watch.e_stop is want_e_stop)
    ok = spin_until(node, reached, args.timeout)
    print(f'state: /robot_state {watch.state}, /hardware/e_stop {watch.e_stop}'
          + ('' if ok else f', expected {args.state} / {args.e_stop}: FAIL'))
    return ok


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    sub = parser.add_subparsers(dest='command', required=True)
    p = sub.add_parser('stop')
    p.add_argument('x', type=float)
    p.add_argument('y', type=float)
    p.add_argument('--via', choices=('service', 'robot_cmd'), default='service')
    p.add_argument('--drive', type=float, default=3.0)
    p.add_argument('--max-stop-time', type=float, default=1.0)
    p.add_argument('--hold', type=float, default=10.0)
    p.add_argument('--limit', type=float, default=0.02)
    p = sub.add_parser('lock')
    p.add_argument('--topic', default='/teleop/cmd_vel')
    p.add_argument('--speed', type=float, default=0.2)
    p.add_argument('--seconds', type=float, default=2.0)
    sub.add_parser('reset-cmd')
    p = sub.add_parser('state')
    p.add_argument('state')
    p.add_argument('--e-stop', choices=('true', 'false'))
    p.add_argument('--timeout', type=float, default=5.0)
    p = sub.add_parser('still')
    p.add_argument('--seconds', type=float, default=5.0)
    args = parser.parse_args()

    node = sim_node('sim_test_estop')
    watch = Watch(node)
    if args.command == 'stop':
        ok = cmd_stop(args, node, watch)
    elif args.command == 'lock':
        ok = cmd_lock(args, node, watch)
    elif args.command == 'reset-cmd':
        pub = node.create_publisher(String, '/robot_cmd', 10)
        spin_until(node, lambda: pub.get_subscription_count() > 0, 5.0)
        pub.publish(String(data='reset'))
        watch.spin(0.5)
        print('reset: "reset" sent on /robot_cmd')
        ok = True
    elif args.command == 'state':
        ok = cmd_state(args, node, watch)
    else:
        spin_until(node, lambda: len(watch.samples) > 2, 5.0)
        ok = check_still(watch, args.seconds, 'still')
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
