# Copyright 2026 CME Research
# SPDX-License-Identifier: GPL-3.0-only
"""
LaserScan of a 360 degree Webots Lidar, counter-clockwise like a real scanner.

A webots_ros2_driver Python plugin, used instead of the driver's own Lidar
publisher (switch that off with <enabled>false</enabled> on the device):

  <plugin type="cmeresearch_simulation.laser_scan_publisher.LaserScanPublisher">
    <device>base_laser</device> <topic>/scan</topic>
    <frameId>base_laser</frameId> <rate>10</rate>
  </plugin>

The driver's own publisher (webots_ros2 2025.0.0) gives a 360 degree scan
from +pi to -pi with a negative angle_increment of 2*pi/(N-1). slam_toolbox
reads that scan mirrored and cannot correct the odometry, and the step is
also wrong: Webots' rays are 2*pi/N apart, ray i at pi - i*2*pi/N. This
plugin publishes the same rays in increasing angle with the right step.
"""
import math
from typing import Dict, List, Sequence, Tuple

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


def ccw_scan(ranges: Sequence[float]) -> Tuple[float, float, List[float]]:
    """
    Turn a full-circle Webots range image into a counter-clockwise scan.

    Webots ray i points at pi - i * 2pi/N (from the left, clockwise). Returns
    (angle_min, angle_increment, ranges) with the rays in increasing angle:
    angle_min = -pi + 2pi/N, the last ray at +pi.
    """
    n = len(ranges)
    increment = 2.0 * math.pi / n
    return -math.pi + increment, increment, [float(r) for r in reversed(ranges)]


class LaserScanPublisher:
    """webots_ros2_driver plugin publishing a Lidar as a CCW LaserScan."""

    def init(self, webots_node, properties: Dict[str, str]) -> None:
        """Set up the Lidar and the publisher (called by webots_ros2_driver)."""
        self._robot = webots_node.robot
        self._frame_id = properties.get('frameId', 'base_laser')
        rate = float(properties.get('rate', '10'))
        time_step = int(self._robot.getBasicTimeStep())
        period_ms = max(time_step, int(round(1000.0 / rate / time_step)) * time_step)
        self._lidar = self._robot.getDevice(properties.get('device', 'base_laser'))
        self._lidar.enable(period_ms)
        self._period = period_ms / 1000.0
        if abs(self._lidar.getFov() - 2.0 * math.pi) > 1e-3:
            raise RuntimeError('LaserScanPublisher handles 360 degree Lidars only')
        if not rclpy.ok():
            rclpy.init(args=None)
        self._node = Node('laser_scan_publisher')
        self._pub = self._node.create_publisher(
            LaserScan, properties.get('topic', '/scan'), 10)
        self._next = self._period

    def step(self) -> None:
        """Publish the newest scan once per sampling period."""
        now = self._robot.getTime()
        if now + 1e-6 < self._next:
            return
        self._next = now + self._period
        ranges = self._lidar.getRangeImage()
        if not ranges:
            return
        angle_min, increment, ccw = ccw_scan(ranges)
        msg = LaserScan()
        msg.header.frame_id = self._frame_id
        msg.header.stamp.sec = int(now)
        msg.header.stamp.nanosec = int(round((now - int(now)) * 1e9)) % 1000000000
        msg.angle_min = angle_min
        msg.angle_max = angle_min + increment * (len(ccw) - 1)
        msg.angle_increment = increment
        msg.scan_time = self._period
        msg.range_min = self._lidar.getMinRange()
        msg.range_max = self._lidar.getMaxRange()
        msg.ranges = ccw
        self._pub.publish(msg)
