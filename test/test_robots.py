# Copyright 2026 CME Research
# SPDX-License-Identifier: GPL-3.0-only
"""Tests of the robot table, the Webots URDF conversion and the truth pose math."""
import math
from pathlib import Path
import re
import xml.etree.ElementTree as ET

from cmeresearch_simulation.laser_scan_publisher import ccw_scan
from cmeresearch_simulation.robots import get_robot, ROBOTS, webots_urdf
from cmeresearch_simulation.truth_publisher import relative_pose, yaw_from_matrix
import pytest

PKG = Path(__file__).resolve().parents[1]

URDF = """<?xml version="1.0"?>
<robot name="r">
  <link name="base_link"/>
  <ros2_control name="cmexa_base" type="system">
    <hardware>
      <plugin>cmexa_base/CmexaBaseBotSystemHardware</plugin>
      <param name="wheel_radius">0.035</param>
    </hardware>
    <joint name="front_right_wheel_joint">
      <command_interface name="velocity"/>
    </joint>
  </ros2_control>
</robot>
"""


def test_webots_urdf_swaps_hardware_and_adds_devices():
    devices = '<!-- comment --><webots><plugin type="x"/></webots>'
    root = ET.fromstring(webots_urdf(URDF, devices).split('?>', 1)[1])
    plugins = [p.text for p in root.iter('plugin') if p.text]
    assert plugins == ['webots_ros2_control::Ros2ControlSystem']
    assert root.find('ros2_control/hardware/param') is None
    assert root.find('ros2_control/joint').get('name') == 'front_right_wheel_joint'
    assert root.find('webots/plugin').get('type') == 'x'


def test_webots_urdf_needs_hardware_block():
    with pytest.raises(ValueError):
        webots_urdf('<robot name="r"/>', '<webots/>')


def test_unknown_robot():
    with pytest.raises(ValueError, match='cmexamini'):
        get_robot('nope')


@pytest.mark.parametrize('name', sorted(ROBOTS))
def test_robot_files_exist(name):
    robot = get_robot(name)
    assert (PKG / robot.world).is_file()
    devices = (PKG / robot.webots_devices).read_text()
    assert ET.fromstring(devices).tag == 'webots'
    assert robot.cmd_vel == f'/{robot.controller}/cmd_vel'
    assert robot.driver_state_topics == tuple(
        f'/cmexa_base/{wheel}/state' for wheel in robot.driven_wheels)


def test_world_device_names_match_urdf_joints():
    """webots_ros2_control finds wheel motors and sensors by joint name."""
    world = (PKG / get_robot('cmexamini').world).read_text()
    motors = dict(re.findall(
        r'RotationalMotor \{\s*name "(\w+)"\s*maxVelocity [\d.]+\s*maxTorque ([\d.]+)', world))
    # All four take commands (diff_drive_controller drives four wheels), only
    # the two with a stepper driver on the real robot have torque.
    assert {name for name, torque in motors.items() if float(torque) > 0} == {
        'front_right_wheel_joint', 'rear_left_wheel_joint'}
    assert {name for name, torque in motors.items() if float(torque) == 0} == {
        'front_left_wheel_joint', 'rear_right_wheel_joint'}
    assert 'name "base_laser"' in world
    assert not re.search(r'^EXTERNPROTO', world, re.MULTILINE)


def test_relative_pose():
    origin = (1.0, 2.0, math.pi / 2)
    x, y, yaw = relative_pose(origin, (1.0, 3.0, math.pi))
    assert (x, y, yaw) == pytest.approx((1.0, 0.0, math.pi / 2))
    assert relative_pose(origin, origin) == pytest.approx((0.0, 0.0, 0.0))


def test_yaw_from_matrix():
    a = 0.3
    rotation = [math.cos(a), -math.sin(a), 0, math.sin(a), math.cos(a), 0, 0, 0, 1]
    assert yaw_from_matrix(rotation) == pytest.approx(a)


def test_ccw_scan():
    # Webots ray i points at pi - i * 2pi/N: [left-back, left, front, right]
    angle_min, increment, ranges = ccw_scan([1.0, 2.0, 3.0, 4.0])
    assert increment == pytest.approx(math.pi / 2)
    assert angle_min == pytest.approx(-math.pi / 2)
    # increasing angle: -pi/2 (right), 0 (front), pi/2 (left), pi (back)
    assert ranges == [4.0, 3.0, 2.0, 1.0]
