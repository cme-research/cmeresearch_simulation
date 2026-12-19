# Copyright 2026 CME Research
# SPDX-License-Identifier: GPL-3.0-only
"""
What the generic Webots launch needs to know per robot.

Everything else (URDF, controller config, twist_mux, mqtt_bridge, Nav2,
slam_toolbox, map_manager) comes from cmeresearch_description and
cmeresearch_bringup, so the simulation runs the same files as the robot.
"""
from dataclasses import dataclass
import re
from typing import Tuple


@dataclass(frozen=True)
class SimRobot:
    """Simulation settings of one robot."""

    # Webots world, relative to this package's share directory.
    world: str
    # <webots> block added to the URDF, relative to the share directory.
    webots_devices: str
    # Drive controller and its config in cmeresearch_bringup config/<robot>/.
    controller: str
    controllers_config: str
    # Wheels that have a stepper driver on the real robot: the sim publishes
    # their /cmexa_base/<wheel>/feedback from /joint_states.
    driven_wheels: Tuple[str, ...]
    # Drive constants for that feedback (urdf/<robot>/robot_properties.urdf.xacro).
    steps_per_revolution: int
    step_resolution: int
    gear_ratio: float

    @property
    def cmd_vel(self) -> str:
        """Return the controller's velocity input, where twist_mux writes to."""
        return f'/{self.controller}/cmd_vel'

    @property
    def driver_state_topics(self) -> Tuple[str, ...]:
        """Return the driver state topics sm_robot waits for (driver_topics)."""
        return tuple(f'/cmexa_base/{wheel}/state' for wheel in self.driven_wheels)


ROBOTS = {
    'cmexamini': SimRobot(
        world='worlds/cmexamini/cmexamini.wbt',
        webots_devices='resource/cmexamini/webots.xml',
        controller='cmexa_base_diff_controller',
        controllers_config='cmexamini_base_diff_controllers.yaml',
        driven_wheels=('front_right', 'rear_left'),
        steps_per_revolution=200,
        step_resolution=8,
        gear_ratio=1.0,
    ),
}

NAV_MODES = ('none', 'mapping', 'localization')

WEBOTS_HARDWARE = (
    '<hardware>\n'
    '      <plugin>webots_ros2_control::Ros2ControlSystem</plugin>\n'
    '    </hardware>')
_HARDWARE_RE = re.compile(r'<hardware>.*?</hardware>', re.DOTALL)
_XML_DECL_RE = re.compile(r'^\s*<\?xml[^>]*\?>\s*')
_COMMENT_RE = re.compile(r'<!--.*?-->', re.DOTALL)


def get_robot(name: str) -> SimRobot:
    """Return the settings of robot name, or raise ValueError listing the known ones."""
    try:
        return ROBOTS[name]
    except KeyError:
        raise ValueError(
            f'No simulation for robot {name!r}; known: {", ".join(sorted(ROBOTS))}'
        ) from None


def webots_urdf(urdf: str, webots_devices: str) -> str:
    """
    Turn the robot's URDF into the one for Webots.

    Every ros2_control <hardware> block gets the Webots plugin instead of the
    real hardware (cmexa_base), and the <webots> block (devices, plugins) is
    added at the end of <robot>. Joints, links and the ros2_control interfaces
    stay as they are, so the controllers see the same joints as on the robot.
    """
    urdf, count = _HARDWARE_RE.subn(WEBOTS_HARDWARE, urdf)
    if count == 0:
        raise ValueError('URDF has no ros2_control <hardware> block')
    end = urdf.rfind('</robot>')
    if end < 0:
        raise ValueError('URDF has no </robot>')
    block = _COMMENT_RE.sub('', _XML_DECL_RE.sub('', webots_devices)).strip()
    return f'{urdf[:end]}  {block}\n{urdf[end:]}'
