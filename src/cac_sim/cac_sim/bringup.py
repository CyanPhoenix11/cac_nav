"""Launch building blocks shared by the simulation and hardware entry points.

    launch/cac_sim.launch.py        Gazebo world + simulated robot + this stack
    launch/cac_hardware.launch.py   the same stack on the physical robot (no Gazebo)
    launch/robot_description.launch.py   model only (robot_state_publisher [+ RViz])

Each function returns launch actions with the parameters both entry points share.
The simulation-only pieces (world generation, Gazebo, spawn, ros_gz_bridge, ground
truth, material visualizer) stay in cac_sim.launch.py. Nothing here knows the seed,
the generated layout or the spawn pose (test/test_eval_isolation.py).

Robot models are listed in config/robots.yaml (robot:=rover | cac_bot).
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ROVER_FOOTPRINT = '"[[0.66, 0.37], [0.66, -0.37], [-0.47, -0.37], [-0.47, 0.37]]"'
LOCALIZATION_MODES = ('markers', 'slam_toolbox', 'external', 'none')


def load_robots(pkg_share: str) -> dict:
    with open(os.path.join(pkg_share, 'config', 'robots.yaml')) as f:
        return yaml.safe_load(f)


def robot_config(pkg_share: str, robot: str) -> dict:
    robots = load_robots(pkg_share)
    if robot not in robots:
        raise ValueError(f"robot:='{robot}' is not in config/robots.yaml (known: {', '.join(robots)})")
    return robots[robot]


def robot_description(pkg_share: str, cfg: dict, sim: bool, ros2_control: str = '') -> ParameterValue:
    """xacro -> URDF string. sim:=false drops the Gazebo systems; ros2_control merges a
    hardware-team <ros2_control> xacro file into the description."""
    cmd = ['xacro ', os.path.join(pkg_share, cfg['xacro']), f" sim:={'true' if sim else 'false'}"]
    if ros2_control:
        cmd.append(f' ros2_control:={ros2_control}')
    return ParameterValue(Command(cmd), value_type=str)


def robot_state_publisher(description: ParameterValue, use_sim_time: bool) -> Node:
    return Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': description, 'use_sim_time': use_sim_time}],
    )


def nav2_params_file(pkg_share: str, cfg: dict, out_dir: str, use_sim_time: bool) -> str:
    """Resolve config/nav2_params.yaml for this install and robot; return the written path.

    Fills the lattice-primitive / package paths, swaps in the robot's footprint and,
    for hardware, turns every `use_sim_time: true` off (nav2_bringup also rewrites it,
    this keeps the written file truthful)."""
    with open(os.path.join(pkg_share, 'config', 'nav2_params.yaml')) as f:
        text = f.read().replace('<NAV2_SMAC_SHARE>', get_package_share_directory('nav2_smac_planner')) \
            .replace('<CAC_SIM_SHARE>', pkg_share)
    if cfg.get('nav2_footprint'):
        if text.count(ROVER_FOOTPRINT) != 2:
            raise RuntimeError('nav2_params.yaml footprint changed; update bringup.ROVER_FOOTPRINT')
        text = text.replace(ROVER_FOOTPRINT, f'"{cfg["nav2_footprint"]}"')
    if not use_sim_time:
        text = text.replace('use_sim_time: true', 'use_sim_time: false')
    os.makedirs(out_dir, exist_ok=True)
    path = os.path.join(out_dir, 'nav2_params.yaml')
    with open(path, 'w') as f:
        f.write(text)
    return path


def bridge_entries(pkg_share: str, cfg: dict) -> list:
    """Shared ros_gz_bridge topics + this robot's actuator command topics."""
    with open(os.path.join(pkg_share, 'config', 'ros_gz_bridge.yaml')) as f:
        entries = yaml.safe_load(f)
    entries += [{'topic_name': t, 'ros_type_name': 'std_msgs/msg/Float64', 'gz_type_name': 'gz.msgs.Double',
                 'direction': 'ROS_TO_GZ'} for t in cfg.get('actuators', [])]
    return entries


def bridge_config_file(pkg_share: str, cfg: dict, out_dir: str) -> str:
    os.makedirs(out_dir, exist_ok=True)
    path = os.path.join(out_dir, 'ros_gz_bridge.yaml')
    with open(path, 'w') as f:
        yaml.safe_dump(bridge_entries(pkg_share, cfg), f, sort_keys=False)
    return path


def localization_nodes(pkg_share: str, arena_yaml: str, use_sim_time: bool, mode: str = 'markers') -> list:
    """odom->base_footprint (EKF) and the map->odom source.

    markers       EKF + marker_localizer (start-zone ArUco; the competition setup)
    slam_toolbox  EKF + slam_toolbox online_async (config/slam_toolbox_params.yaml).
                  For SLAM-team experiments: it scan-matches /scan, and the arena
                  walls must not be used for mapping in a competition run
                  (rulebook Autonomy Rule 3).
    external      EKF only: map->odom comes from a team-supplied node
    none          nothing (a driver or another stack publishes odom->base_footprint)
    """
    if mode not in LOCALIZATION_MODES:
        raise ValueError(f"localization:='{mode}' (expected one of {', '.join(LOCALIZATION_MODES)})")
    if mode == 'none':
        return []
    nodes = [Node(
        package='robot_localization', executable='ekf_node', name='ekf_filter_node',
        parameters=[os.path.join(pkg_share, 'config', 'ekf.yaml'), {'use_sim_time': use_sim_time}],
    )]
    if mode == 'markers':
        nodes.append(Node(
            package='cac_sim', executable='marker_localizer', output='screen',
            parameters=[arena_yaml, {'use_sim_time': use_sim_time}],
        ))
    elif mode == 'slam_toolbox':
        nodes.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource([get_package_share_directory('slam_toolbox'),
                                           '/launch/online_async_launch.py']),
            launch_arguments={'slam_params_file': os.path.join(pkg_share, 'config', 'slam_toolbox_params.yaml'),
                              'use_sim_time': str(use_sim_time).lower(), 'autostart': 'true'}.items(),
        ))
    return nodes


def navigation_nodes(pkg_share: str, arena_yaml: str, nav2_params: str, use_sim_time: bool) -> list:
    """Wall filter, a-priori arena boundary, crater/obstacle perception and Nav2."""
    return [
        Node(package='cac_sim', executable='wall_filter', output='screen',
             parameters=[arena_yaml, {'use_sim_time': use_sim_time}]),
        Node(package='cac_sim', executable='arena_boundary_publisher', output='screen',
             parameters=[arena_yaml, {'use_sim_time': use_sim_time}]),
        Node(package='cac_sim', executable='crater_detector', output='screen',
             parameters=[{'use_sim_time': use_sim_time}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([get_package_share_directory('nav2_bringup'),
                                           '/launch/navigation_launch.py']),
            launch_arguments={'use_sim_time': str(use_sim_time).lower(), 'params_file': nav2_params,
                              'autostart': 'true'}.items(),
        ),
        Node(package='cac_sim', executable='perception_node', output='screen',
             parameters=[{'use_sim_time': use_sim_time}]),
    ]


def mission_node(pkg_share: str, arena_yaml: str, autonomy: bool, use_sim_time: bool) -> Node:
    """The mission state machine. Never given the seed, layout or spawn pose."""
    return Node(
        package='cac_sim', executable='mission_state_machine', output='screen',
        parameters=[arena_yaml, os.path.join(pkg_share, 'config', 'arm_params.yaml'),
                    {'autonomy': autonomy, 'use_sim_time': use_sim_time}],
    )


def marker_search_node(use_sim_time: bool) -> Node:
    """The mission's LOCALIZE step on its own (cac_sim/marker_search.py), for a robot
    started without mission_state_machine: turns in place until marker_localizer has
    its first fix, then stops and exits. Simulation only."""
    return Node(package='cac_sim', executable='marker_search', output='screen',
                parameters=[{'use_sim_time': use_sim_time}])


def rviz_node(pkg_share: str, use_sim_time: bool, condition=None) -> Node:
    return Node(
        package='rviz2', executable='rviz2', condition=condition,
        arguments=['-d', os.path.join(pkg_share, 'rviz', 'cac_sim.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
    )
