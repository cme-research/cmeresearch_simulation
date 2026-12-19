# Copyright 2026 CME Research
# SPDX-License-Identifier: GPL-3.0-only
"""
Webots simulation of a CME Research robot on the real bringup stack.

  ros2 launch cmeresearch_simulation webots.launch.py robot:=cmexamini
  ros2 launch cmeresearch_simulation webots.launch.py robot:=cmexamini nav:=mapping

Starts only what replaces the hardware container's hardware: Webots with the
robot's world, Ros2Supervisor, webots_ros2_driver with webots_ros2_control,
robot_state_publisher with the robot's URDF from cmeresearch_description
(ros2_control hardware swapped for Webots), the controller spawners, the
wheel feedback bridge (feedback and driver state of the driven wheels) and
the ground truth on /truth.

Everything else is read from cmeresearch_bringup: the controller config,
twist_mux (with the e-stop lock on /hardware/e_stop) and mqtt_bridge with
config/<robot>/ (as in <robot>_hardware.launch.py), the state machine sm_robot
(cmeresearch_robot_state: /robot_state, software e-stop services), map_pose_node,
and with nav:=mapping|localization the nav launch file (see nav.launch.py,
which can also be started and stopped on its own).
"""
import os
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from cmeresearch_simulation.robots import get_robot, NAV_MODES, webots_urdf
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.webots_launcher import WebotsLauncher
import xacro
import yaml


def _robot_description(robot: str, sim_share: str) -> str:
    """Return the robot's URDF from cmeresearch_description, made for Webots."""
    xacro_file = os.path.join(
        get_package_share_directory('cmeresearch_description'), 'urdf', robot,
        'robot.urdf.xacro')
    urdf = xacro.process_file(xacro_file).toxml()
    with open(os.path.join(sim_share, get_robot(robot).webots_devices)) as f:
        return webots_urdf(urdf, f.read())


def _remove_files(paths) -> None:
    """Remove the temporary files of this launch."""
    for path in paths:
        if os.path.exists(path):
            os.remove(path)


def _controller_override(controller: str, parameters: dict) -> str:
    """Write parameters for controller into a temporary params file, return its path."""
    with tempfile.NamedTemporaryFile(
            'w', prefix=f'{controller}_override_', suffix='.yaml', delete=False) as f:
        yaml.safe_dump({controller: {'ros__parameters': parameters}}, f)
        return f.name


def _launch_setup(context):
    robot = LaunchConfiguration('robot').perform(context)
    nav = LaunchConfiguration('nav').perform(context)
    port = LaunchConfiguration('port').perform(context)
    if nav not in NAV_MODES:
        raise ValueError(f'nav must be one of {", ".join(NAV_MODES)}, not {nav!r}')
    sim = get_robot(robot)
    sim_share = get_package_share_directory('cmeresearch_simulation')
    bringup_config = os.path.join(
        get_package_share_directory('cmeresearch_bringup'), 'config', robot)
    controllers = os.path.join(bringup_config, sim.controllers_config)
    use_sim_time = {'use_sim_time': True}

    description = _robot_description(robot, sim_share)
    # webots_ros2_driver takes the robot description as a file path.
    with tempfile.NamedTemporaryFile(
            'w', prefix=f'{robot}_webots_', suffix='.urdf', delete=False) as f:
        f.write(description)
        driver_urdf = f.name

    webots = WebotsLauncher(
        world=os.path.join(sim_share, sim.world),
        gui=LaunchConfiguration('gui'),
        mode=LaunchConfiguration('mode'),
        ros2_supervisor=True,
        port=port,
    )
    # Ros2Supervisor (clock, spawning). webots_ros2's own launcher for it
    # always connects to port 1234 on a local machine, so it is started here.
    supervisor = Node(
        package='webots_ros2_driver',
        executable='ros2_supervisor.py',
        namespace='Ros2Supervisor',
        remappings=[('/Ros2Supervisor/clock', '/clock')],
        output='screen',
        respawn=True,
        additional_env={
            'WEBOTS_CONTROLLER_URL': f'ipc://{port}/Ros2Supervisor',
            'WEBOTS_HOME': get_package_prefix('webots_ros2_driver'),
        },
    )
    driver = WebotsController(
        robot_name=robot,
        port=port,
        parameters=[{'robot_description': driver_urdf, 'use_sim_time': True}, controllers],
    )
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': ParameterValue(description, value_type=str)},
                    use_sim_time],
    )
    # Same order as <robot>_hardware.launch.py: drive controller, then
    # joint_state_broadcaster.
    spawner_arguments = [sim.controller, '--param-file', controllers]
    wheel_separation = LaunchConfiguration('wheel_separation').perform(context)
    temp_files = [driver_urdf]
    if wheel_separation:
        # Sim-only test override of the bringup controller config, for
        # comparing odometry with the robot's geometry; off by default.
        temp_files.append(_controller_override(
            sim.controller, {'wheel_separation': float(wheel_separation)}))
        spawner_arguments += ['--param-file', temp_files[-1]]
    controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=spawner_arguments + ['--controller-manager-timeout', '120'],
        parameters=[use_sim_time],
    )
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager-timeout', '120'],
        parameters=[use_sim_time],
    )
    wheel_feedback = Node(
        package='cmeresearch_simulation',
        executable='joint_states_to_wheel_feedback.py',
        parameters=[use_sim_time, {
            'wheels': list(sim.driven_wheels),
            'topic_prefix': '/cmexa_base',
            'steps_per_revolution': sim.steps_per_revolution,
            'step_resolution': sim.step_resolution,
            'gear_ratio': sim.gear_ratio,
        }],
    )
    twist_mux = Node(
        package='twist_mux',
        executable='twist_mux',
        output='screen',
        remappings=[('/cmd_vel_out', sim.cmd_vel)],
        parameters=[use_sim_time,
                    os.path.join(bringup_config, 'twist_mux_locks.yaml'),
                    os.path.join(bringup_config, 'twist_mux_topics.yaml')],
    )
    mqtt_bridge = Node(
        package='mqtt_bridge',
        executable='mqtt_bridge_node',
        name='mqtt_bridge_node',
        output='screen',
        parameters=[os.path.join(bringup_config, 'mqtt_bridge_params.yaml')],
        condition=IfCondition(LaunchConfiguration('mqtt')),
    )
    # State machine with the software e-stop (/hardware/e_stop lock for
    # twist_mux, /hardware/e_stop_trigger and _reset, Nav2 goal cancel), set up
    # as in <robot>_hardware.launch.py: it waits for the driven wheels' driver
    # states, which the wheel feedback bridge reports for the simulated wheels.
    sm_robot = Node(
        package='cmeresearch_robot_state',
        executable='sm_robot_node',
        name='sm_robot',
        output='screen',
        parameters=[use_sim_time, {
            'driver_topics': list(sim.driver_state_topics),
            'init_timeout_sec': 30.0,
        }],
    )
    # map->base_link as /robot_pose; map_manager uses it for "save & navigate".
    map_pose = Node(
        package='cmeresearch_robot_state',
        executable='map_pose_node',
        name='map_pose',
        output='screen',
        parameters=[use_sim_time],
    )
    actions = [
        webots,
        supervisor,
        driver,
        robot_state_publisher,
        controller_spawner,
        RegisterEventHandler(OnProcessExit(
            target_action=controller_spawner, on_exit=[joint_state_broadcaster_spawner])),
        wheel_feedback,
        twist_mux,
        mqtt_bridge,
        sm_robot,
        map_pose,
        RegisterEventHandler(OnProcessExit(
            target_action=webots, on_exit=[EmitEvent(event=Shutdown())])),
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(
            function=lambda _: _remove_files(temp_files))])),
    ]
    if nav != 'none':
        actions.append(TimerAction(period=5.0, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(sim_share, 'launch', 'nav.launch.py')),
            launch_arguments={
                'robot': robot,
                'mode': nav,
                'maps_dir': LaunchConfiguration('maps_dir'),
                'map_name': LaunchConfiguration('map_name'),
            }.items())]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'robot', default_value='cmexamini',
            description='Robot to simulate (cmexamini)'),
        DeclareLaunchArgument(
            'nav', default_value='none',
            description='Also start the bringup nav stack: none, mapping or localization'),
        DeclareLaunchArgument(
            'maps_dir', default_value='/maps',
            description='Folder where map_manager saves and loads maps (with nav)'),
        DeclareLaunchArgument(
            'map_name', default_value='',
            description='Map to load with nav:=localization'),
        DeclareLaunchArgument(
            'gui', default_value='true', description='Open the Webots window'),
        DeclareLaunchArgument(
            'mode', default_value='realtime',
            description='Webots run mode: realtime or fast'),
        DeclareLaunchArgument(
            'port', default_value='1234',
            description='Webots port, change it to run two simulations side by side'),
        DeclareLaunchArgument(
            'wheel_separation', default_value='',
            description='Test only: override wheel_separation of the bringup drive '
                        'controller config (empty: use bringup as it is)'),
        DeclareLaunchArgument(
            'mqtt', default_value='true',
            description='Start mqtt_bridge (needs an MQTT broker on localhost:1883)'),
        OpaqueFunction(function=_launch_setup),
    ])
