#!/usr/bin/env python3
"""Hardware-integration launch: the cac_sim autonomy stack on the physical robot.

    ros2 launch cac_sim cac_hardware.launch.py                       # description + EKF + markers
    ros2 launch cac_sim cac_hardware.launch.py localization:=slam_toolbox use_rviz:=true
    ros2 launch cac_sim cac_hardware.launch.py drivers_launch:=/path/to/team_drivers.launch.py \
        navigation:=true

Starts NO Gazebo, no spawn, no ros_gz_bridge, no world generation, no ground truth
and no material visualizer. Every node runs on wall-clock time (use_sim_time false,
including the values written in ekf.yaml / nav2_params.yaml).

What this file provides:
  robot_state_publisher  the robot description (robot:=cac_bot by default) with the
                         Gazebo systems removed (xacro sim:=false)
  localization           markers (EKF + start-zone ArUco localizer, the competition
                         setup) | slam_toolbox (EKF + slam_toolbox online_async) |
                         external (EKF only, map->odom from a team node) | none
  navigation:=true       wall filter, arena boundary, crater detector, perception, Nav2
  mission:=true          mission_state_machine (only for robots whose config/robots.yaml
                         entry has mission: true). Its autonomy flag stays false
                         unless autonomy:=true is given explicitly.

What the HARDWARE TEAM must supply (docs/hardware_interfaces.md has the contract):
  - drivers publishing /scan, /imu, /camera/image, /camera/camera_info,
    /camera/points, /odom_raw and /joint_states with the frame ids of the URDF;
  - a base driver consuming /cmd_vel, and actuator drivers for the topics listed under
    `actuators` in config/robots.yaml;
  - optionally a <ros2_control> xacro block (ros2_control:=<file>) plus their own
    controller_manager launch. controller_manager is not installed on the simulation
    machine and nothing here starts it.
Pass the team's driver launch file with drivers_launch:=<path>; it is included as-is.
No driver package names are assumed here.
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from cac_sim import bringup


def _bool(context, name):
    return LaunchConfiguration(name).perform(context).lower() == 'true'


def launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory('cac_sim')
    arena_yaml = os.path.join(pkg_share, 'config', 'arena_params.yaml')
    robot = LaunchConfiguration('robot').perform(context)
    robot_cfg = bringup.robot_config(pkg_share, robot)
    localization = LaunchConfiguration('localization').perform(context)
    drivers_launch = LaunchConfiguration('drivers_launch').perform(context)
    ros2_control = LaunchConfiguration('ros2_control').perform(context)
    navigation = _bool(context, 'navigation')
    mission = _bool(context, 'mission')
    autonomy = _bool(context, 'autonomy')
    out_dir = LaunchConfiguration('run_dir').perform(context) or os.path.join(
        tempfile.gettempdir(), 'cac_hardware_runs')

    for path, arg in ((drivers_launch, 'drivers_launch'), (ros2_control, 'ros2_control')):
        if path and not os.path.isfile(path):
            raise FileNotFoundError(f'{arg}:={path} does not exist')

    actions = [LogInfo(msg=f'[cac_hardware] robot={robot} localization={localization} '
                           f'navigation={navigation} mission={mission} autonomy={autonomy} '
                           f'drivers_launch={drivers_launch or "(none: start drivers separately)"}')]
    if drivers_launch:
        actions.append(IncludeLaunchDescription(AnyLaunchDescriptionSource(drivers_launch)))

    description = bringup.robot_description(pkg_share, robot_cfg, sim=False, ros2_control=ros2_control)
    actions.append(bringup.robot_state_publisher(description, use_sim_time=False))
    actions += bringup.localization_nodes(pkg_share, arena_yaml, use_sim_time=False, mode=localization)

    if navigation:
        nav2_params = bringup.nav2_params_file(pkg_share, robot_cfg, out_dir, use_sim_time=False)
        actions += bringup.navigation_nodes(pkg_share, arena_yaml, nav2_params, use_sim_time=False)
    if mission:
        if not robot_cfg['mission']:
            raise RuntimeError(f'mission:=true is not available for robot:={robot}. '
                               f'{robot_cfg.get("mission_note", "")}')
        actions.append(bringup.mission_node(pkg_share, arena_yaml, autonomy, use_sim_time=False))
    elif autonomy:
        raise RuntimeError('autonomy:=true needs mission:=true')
    actions.append(bringup.rviz_node(pkg_share, use_sim_time=False,
                                     condition=IfCondition(LaunchConfiguration('use_rviz'))))
    if _bool(context, 'joint_state_gui'):
        # Bench testing without joint drivers: GUI sliders publish /joint_states.
        actions.append(Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='cac_bot',
                              description='Robot model from config/robots.yaml (cac_bot = the CAD model)'),
        DeclareLaunchArgument('localization', default_value='markers',
                              description='markers | slam_toolbox | external | none (see cac_sim/bringup.py)'),
        DeclareLaunchArgument('navigation', default_value='false',
                              description='true: wall filter, boundary, crater detector, perception and Nav2'),
        DeclareLaunchArgument('mission', default_value='false',
                              description='true: start mission_state_machine (rover model only for now)'),
        DeclareLaunchArgument('autonomy', default_value='false',
                              description='true: the mission runs on its own (needs mission:=true)'),
        DeclareLaunchArgument('drivers_launch', default_value='',
                              description='Absolute path of a team-supplied launch file with the sensor/'
                                          'actuator drivers (included as-is)'),
        DeclareLaunchArgument('ros2_control', default_value='',
                              description='Absolute path of a team-supplied xacro file with a <ros2_control> '
                                          'block, merged into the robot description'),
        DeclareLaunchArgument('joint_state_gui', default_value='false',
                              description='true: joint_state_publisher_gui instead of joint drivers (bench test)'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument('run_dir', default_value='',
                              description='Where the resolved nav2_params.yaml is written '
                                          '(default <tmp>/cac_hardware_runs)'),
        OpaqueFunction(function=launch_setup),
    ])
