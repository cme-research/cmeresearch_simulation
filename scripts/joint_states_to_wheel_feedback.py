#!/usr/bin/env python3
# Copyright 2026 CME Research
# SPDX-License-Identifier: GPL-3.0-only
"""
Bridge /joint_states into the per-wheel TinkerStepperFeedback topics.

On the real robot <topic_prefix>/<wheel>/feedback is published by the
cmeresearch_stepper_driver nodes reading TinkerForge bricklets; the sim has
no bricklets, so this node synthesises the same messages from the
joint_state_broadcaster output in Webots:

  wheel_velocity    joint velocity in rad/s (command direction; the sim has
                    no mirrored motors, so there is nothing to undo)
  current_velocity  the same in motor microsteps/s
  current_position  joint position in motor microsteps
  input_voltage     held at the nominal 24 V the bricklets report

remaining_steps and current_consumption are zero.

Like a stepper driver that found its bricklet, it also reports
<topic_prefix>/<wheel>/state = "initialized" (std_msgs/String, transient
local) once /joint_states contains the wheel, so sm_robot leaves
Initializing with the same driver_topics as on the robot. Parameters:

  wheels             wheels with a driver (joint <wheel>_wheel_joint); default
                     all four of the CMEXA III, the CMEXA Mini has two
  topic_prefix       default /cmexaiii (cmexaiii_nav_stack.launch.py);
                     the robots use /cmexa_base (bringup, cmexa_base)
  steps_per_revolution, step_resolution, gear_ratio
                     drive constants; defaults match the CMEXA III drive
                     (cmeresearch_description urdf/cmexaiii/robot_properties.urdf.xacro)
"""
import math

from cmeresearch_msgs.msg import TinkerStepperFeedback
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String


DEFAULT_WHEELS = ['front_left', 'front_right', 'rear_left', 'rear_right']
DEFAULT_TOPIC_PREFIX = '/cmexaiii'
NOMINAL_INPUT_VOLTAGE_MV = 24000
# RobotState.DRIVER_INITIALIZED: what a stepper driver reports once its
# bricklet is configured; the sim's "bricklet" is there with /joint_states.
DRIVER_READY = 'initialized'

# CMEXA III drive (robot_properties.urdf.xacro): full steps per motor
# revolution, bricklet microstep mode and motor-to-wheel gear ratio.
DEFAULT_STEPS_PER_REVOLUTION = 200
DEFAULT_STEP_RESOLUTION = 8
DEFAULT_GEAR_RATIO = 5.0


def microsteps_per_radian(
    steps_per_revolution: int, step_resolution: int, gear_ratio: float
) -> float:
    """Return motor microsteps per radian of wheel rotation."""
    return steps_per_revolution * step_resolution * gear_ratio / (2.0 * math.pi)


class WheelFeedbackBridge(Node):
    """Publish TinkerStepperFeedback per wheel from /joint_states."""

    def __init__(self) -> None:
        super().__init__('joint_states_to_wheel_feedback')
        steps = self.declare_parameter(
            'steps_per_revolution', DEFAULT_STEPS_PER_REVOLUTION).value
        resolution = self.declare_parameter(
            'step_resolution', DEFAULT_STEP_RESOLUTION).value
        gear_ratio = self.declare_parameter('gear_ratio', DEFAULT_GEAR_RATIO).value
        wheels = self.declare_parameter('wheels', DEFAULT_WHEELS).value
        prefix = self.declare_parameter('topic_prefix', DEFAULT_TOPIC_PREFIX).value
        self._microsteps_per_rad = microsteps_per_radian(steps, resolution, gear_ratio)

        self._pubs = {
            wheel: self.create_publisher(
                TinkerStepperFeedback, f'{prefix}/{wheel}/feedback', 10
            )
            for wheel in wheels
        }
        # Same QoS as the stepper driver's state publisher.
        state_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._state_pubs = {
            wheel: self.create_publisher(String, f'{prefix}/{wheel}/state', state_qos)
            for wheel in wheels
        }
        self._ready = set()
        self._joint_to_wheel = {f'{wheel}_wheel_joint': wheel for wheel in wheels}
        self.create_subscription(JointState, '/joint_states', self._on_joint_state, 50)

    def _on_joint_state(self, msg: JointState) -> None:
        for idx, name in enumerate(msg.name):
            wheel = self._joint_to_wheel.get(name)
            if wheel is None:
                continue
            velocity = float(msg.velocity[idx]) if idx < len(msg.velocity) else 0.0
            position = float(msg.position[idx]) if idx < len(msg.position) else 0.0
            fb = TinkerStepperFeedback()
            fb.header.stamp = msg.header.stamp
            fb.header.frame_id = name
            fb.wheel_velocity = velocity
            fb.current_velocity = velocity * self._microsteps_per_rad
            fb.current_position = int(round(position * self._microsteps_per_rad))
            fb.remaining_steps = 0
            fb.input_voltage = NOMINAL_INPUT_VOLTAGE_MV
            fb.current_consumption = 0
            self._pubs[wheel].publish(fb)
            if wheel not in self._ready:
                self._ready.add(wheel)
                self._state_pubs[wheel].publish(String(data=DRIVER_READY))


def main() -> None:
    rclpy.init()
    node = WheelFeedbackBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
