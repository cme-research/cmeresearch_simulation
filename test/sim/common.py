# Copyright 2026 CME Research
# SPDX-License-Identifier: GPL-3.0-only
"""Shared parts of the simulation test helpers in this folder."""
import math
import time
from typing import Callable, Optional, Tuple

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

Pose2D = Tuple[float, float, float]


def yaw_of(q) -> float:
    """Return the yaw of a quaternion message (x, y, z, w)."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def angle_diff(a: float, b: float) -> float:
    """Return a - b wrapped to [-pi, pi]."""
    return math.atan2(math.sin(a - b), math.cos(a - b))


def sim_node(name: str) -> Node:
    """Create a node on the simulation clock."""
    rclpy.init()
    return rclpy.create_node(
        name, parameter_overrides=[Parameter('use_sim_time', value=True)])


class Truth:
    """Latest ground truth pose from /truth (TruthPublisher in Webots)."""

    def __init__(self, node: Node, topic: str = '/truth') -> None:
        self.msg: Optional[PoseStamped] = None
        node.create_subscription(PoseStamped, topic, self._on_msg, 10)

    def _on_msg(self, msg: PoseStamped) -> None:
        self.msg = msg

    @property
    def pose(self) -> Optional[Pose2D]:
        """Return (x, y, yaw), or None before the first message."""
        if self.msg is None:
            return None
        p = self.msg.pose.position
        return (p.x, p.y, yaw_of(self.msg.pose.orientation))


def spin_until(node: Node, done: Callable[[], bool], timeout: float) -> bool:
    """Spin node until done() is true or timeout (wall seconds) has passed."""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
        if done():
            return True
    return False
