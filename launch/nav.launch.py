# Copyright 2026 CME Research
# SPDX-License-Identifier: GPL-3.0-only
"""
Nav stack of a simulated robot: the robot's own bringup nav launch file.

  ros2 launch cmeresearch_simulation nav.launch.py robot:=cmexamini mode:=mapping
  ros2 launch cmeresearch_simulation nav.launch.py robot:=cmexamini \
      mode:=localization map_name:=hall maps_dir:=/tmp/maps

Includes cmeresearch_bringup <robot>_nav_<mode>.launch.py (Nav2 with
use_localization False, slam_toolbox, map_manager, rosbridge) unchanged,
only with use_sim_time. Started on its own, it can be stopped and restarted
while Webots (webots.launch.py nav:=none) keeps running, like the nav
container next to the hardware container on the robot.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _include_nav(context):
    robot = LaunchConfiguration('robot').perform(context)
    mode = LaunchConfiguration('mode').perform(context)
    if mode not in ('mapping', 'localization'):
        raise ValueError(f'mode must be mapping or localization, not {mode!r}')
    launch_file = os.path.join(
        get_package_share_directory('cmeresearch_bringup'), 'launch',
        f'{robot}_nav_{mode}.launch.py')
    if not os.path.isfile(launch_file):
        raise ValueError(f'cmeresearch_bringup has no {os.path.basename(launch_file)}')
    arguments = {
        'use_sim_time': 'True',
        'maps_dir': LaunchConfiguration('maps_dir').perform(context),
    }
    map_name = LaunchConfiguration('map_name').perform(context)
    if mode == 'localization' and map_name:
        arguments['map_name'] = map_name
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_file), launch_arguments=arguments.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'robot', default_value='cmexamini',
            description='Robot whose bringup nav launch file is used'),
        DeclareLaunchArgument(
            'mode', default_value='mapping', description='mapping or localization'),
        DeclareLaunchArgument(
            'maps_dir', default_value='/maps',
            description='Folder where map_manager saves and loads maps'),
        DeclareLaunchArgument(
            'map_name', default_value='',
            description='Map to load in localization (empty: bringup default, NAV_MAP)'),
        OpaqueFunction(function=_include_nav),
    ])
