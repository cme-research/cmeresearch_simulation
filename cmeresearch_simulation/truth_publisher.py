# Copyright 2026 CME Research
# SPDX-License-Identifier: GPL-3.0-only
"""
Ground truth for tests: the robot's true pose from Webots on /truth.

A webots_ros2_driver Python plugin, enabled in the robot's <webots> block:

  <plugin type="cmeresearch_simulation.truth_publisher.TruthPublisher">
    <topic>/truth</topic> <frameId>map</frameId> <rate>20</rate>
  </plugin>

The robot node needs `supervisor TRUE` in the world. The pose is given
relative to where the robot was when the simulation started, which is where
SLAM puts the origin of every map recorded from there (map = odom at start),
so it compares directly with map -> base_link. Stamped with the simulation
time, like /clock.
"""
import math
from typing import Dict, Sequence, Tuple

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node

Pose2D = Tuple[float, float, float]


def yaw_from_matrix(rotation: Sequence[float]) -> float:
    """Return the yaw of a row-major 3x3 rotation matrix (Webots getOrientation)."""
    return math.atan2(rotation[3], rotation[0])


def relative_pose(origin: Pose2D, pose: Pose2D) -> Pose2D:
    """Return pose (x, y, yaw) expressed in the frame of origin (x, y, yaw)."""
    dx, dy = pose[0] - origin[0], pose[1] - origin[1]
    c, s = math.cos(origin[2]), math.sin(origin[2])
    yaw = math.atan2(math.sin(pose[2] - origin[2]), math.cos(pose[2] - origin[2]))
    return (c * dx + s * dy, -s * dx + c * dy, yaw)


class TruthPublisher:
    """webots_ros2_driver plugin publishing the true robot pose."""

    def init(self, webots_node, properties: Dict[str, str]) -> None:
        """Set up the publisher (called by webots_ros2_driver)."""
        self._robot = webots_node.robot
        self._self_node = self._robot.getSelf()
        if self._self_node is None:
            raise RuntimeError('TruthPublisher needs "supervisor TRUE" on the robot')
        self._frame_id = properties.get('frameId', 'map')
        rate = float(properties.get('rate', '20'))
        self._period = 1.0 / rate if rate > 0 else 0.0
        if not rclpy.ok():
            rclpy.init(args=None)
        self._node = Node('truth_publisher')
        self._pub = self._node.create_publisher(
            PoseStamped, properties.get('topic', '/truth'), 10)
        self._origin = None
        self._next = 0.0

    def _pose(self) -> Pose2D:
        position = self._self_node.getPosition()
        return (position[0], position[1], yaw_from_matrix(self._self_node.getOrientation()))

    def step(self) -> None:
        """Publish the pose at the configured rate (called every Webots step)."""
        now = self._robot.getTime()
        if now < self._next:
            return
        self._next = now + self._period
        pose = self._pose()
        if self._origin is None:
            self._origin = pose
        x, y, yaw = relative_pose(self._origin, pose)
        msg = PoseStamped()
        msg.header.frame_id = self._frame_id
        msg.header.stamp.sec = int(now)
        msg.header.stamp.nanosec = int(round((now - int(now)) * 1e9)) % 1000000000
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.orientation.w = math.cos(yaw / 2.0)
        self._pub.publish(msg)
