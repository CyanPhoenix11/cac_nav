#!/usr/bin/env python3
"""Robot model only: robot_state_publisher, joint sliders and RViz. No Gazebo, no drivers.

    ros2 launch cac_sim robot_description.launch.py robot:=cac_bot
    ros2 launch cac_sim robot_description.launch.py robot:=rover gui:=false use_rviz:=false

For checking a model's frames, joint axes and limits (joint_state_publisher_gui
sliders) without the simulation or the robot. RViz uses rviz/cac_sim.rviz: set its
fixed frame to base_footprint, since map/odom do not exist here.
"""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from cac_sim import bringup


def launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory('cac_sim')
    cfg = bringup.robot_config(pkg_share, LaunchConfiguration('robot').perform(context))
    sim = LaunchConfiguration('sim').perform(context).lower() == 'true'
    description = bringup.robot_description(pkg_share, cfg, sim=sim)
    return [
        bringup.robot_state_publisher(description, use_sim_time=False),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             condition=IfCondition(LaunchConfiguration('gui'))),
        Node(package='joint_state_publisher', executable='joint_state_publisher',
             condition=UnlessCondition(LaunchConfiguration('gui'))),
        bringup.rviz_node(pkg_share, use_sim_time=False, condition=IfCondition(LaunchConfiguration('use_rviz'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='cac_bot', description='Model from config/robots.yaml'),
        DeclareLaunchArgument('sim', default_value='false',
                              description='true: keep the Gazebo <plugin> blocks in the description'),
        DeclareLaunchArgument('gui', default_value='true', description='joint_state_publisher_gui sliders'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])
