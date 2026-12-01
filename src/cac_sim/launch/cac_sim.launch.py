#!/usr/bin/env python3
"""Main launch file for the CAC simulation.

    ros2 launch cac_sim cac_sim.launch.py seed:=42 randomize:=true autonomy:=true use_rviz:=true

Per run, BEFORE Gazebo starts, cac_sim/arena_layout.py generates (from `seed`):
the rover start pose (N/S/E/W heading, room to turn in place), the boulders and
crater depressions (resampled until the real footprint can reach every mission
goal), and a world file with the sand bed tiled around the crater meshes plus
the start-zone ArUco markers. Everything is written to the run directory
(<tmp>/cac_sim_runs/seed_<seed>/) and the layout is printed.

The spawn pose goes ONLY to Gazebo (`create`) and the layout generator -- never
to the autonomy stack, which localizes itself from the markers. The obstacle
ground-truth publisher (obstacle_spawner, RViz/evaluation only) starts only with
eval:=true, so a production graph contains no oracle (test/test_eval_isolation.py).

Only the simulation pieces live here (world generation, Gazebo, spawn, ros_gz_bridge,
ground truth, material visualizer). The robot description, localization, navigation
and mission nodes come from cac_sim/bringup.py, which launch/cac_hardware.launch.py
uses for the physical robot. robot:=rover (default) is the model the mission is
validated on; robot:=cac_bot is the team's CAD model (config/robots.yaml), which can
drive and navigate but has no mission workflow yet.
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from cac_sim import arena_layout, bringup


def _bool(context, name):
    return LaunchConfiguration(name).perform(context).lower() == 'true'


def launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory('cac_sim')
    arena_yaml = f'{pkg_share}/config/arena_params.yaml'
    params = arena_layout.load_params(arena_yaml)

    seed = int(LaunchConfiguration('seed').perform(context))
    randomize = _bool(context, 'randomize')
    autonomy = _bool(context, 'autonomy')
    use_rviz = _bool(context, 'use_rviz')
    headless = _bool(context, 'headless')
    egl = _bool(context, 'egl')
    material_visual = _bool(context, 'material_visual')
    evaluation = _bool(context, 'eval')
    robot = LaunchConfiguration('robot').perform(context)
    robot_cfg = bringup.robot_config(pkg_share, robot)
    world_file = LaunchConfiguration('world').perform(context)
    run_dir = LaunchConfiguration('run_dir').perform(context) or os.path.join(
        tempfile.gettempdir(), 'cac_sim_runs', f'seed_{seed}')

    layout = arena_layout.generate_layout(params, seed, randomize)
    world_path = arena_layout.generate_world(params, f'{pkg_share}/worlds/{world_file}', run_dir, layout)
    robot_x, robot_y, robot_yaw = layout.start
    fp = arena_layout.Footprint.from_params(params)
    xs = [c[0] for c in fp.corners(*layout.start)]
    ys = [c[1] for c in fp.corners(*layout.start)]
    print(f'[cac_sim] robot={robot} seed={seed} randomize={randomize} run_dir={run_dir}\n'
          f'[cac_sim] {arena_layout.describe(layout)}\n'
          f'[cac_sim] start footprint x=[{min(xs):.2f}, {max(xs):.2f}] y=[{min(ys):.2f}, {max(ys):.2f}]')

    nav2_params = bringup.nav2_params_file(pkg_share, robot_cfg, run_dir, use_sim_time=True)
    bridge_config = bringup.bridge_config_file(pkg_share, robot_cfg, run_dir)
    robot_description = bringup.robot_description(pkg_share, robot_cfg, sim=True)

    # headless:=true -> server only (no GUI client). Rendering sensors (camera,
    # gpu_lidar) still need a display; egl:=true adds --headless-rendering, which
    # segfaults the RGB-D camera on some Ogre2/driver combinations (README).
    gz_flags = '-r' + (' -s' if headless else '') + (' --headless-rendering' if egl else '')
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([get_package_share_directory('ros_gz_sim'), '/launch/gz_sim.launch.py']),
        launch_arguments={'gz_args': f'{world_path} {gz_flags}'}.items(),
    )

    robot_state_publisher = bringup.robot_state_publisher(robot_description, use_sim_time=True)
    spawn_robot = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-world', 'cac_arena', '-name', 'cac_rover', '-topic', 'robot_description',
                   '-x', str(robot_x), '-y', str(robot_y), '-z', str(robot_cfg['spawn_z']),
                   '-Y', str(robot_yaw)],
    )
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        parameters=[{'config_file': bridge_config, 'use_sim_time': True}],
    )
    ground_truth = Node(
        package='cac_sim', executable='obstacle_spawner', output='screen',
        condition=IfCondition(str(evaluation)),
        parameters=[{'random_seed': seed, 'randomize': randomize, 'arena_params_file': arena_yaml,
                     'use_sim_time': True}],
    )
    localization = bringup.localization_nodes(pkg_share, arena_yaml, use_sim_time=True, mode='markers')
    navigation = bringup.navigation_nodes(pkg_share, arena_yaml, nav2_params, use_sim_time=True)
    mission = []
    if robot_cfg['mission']:
        mission = [bringup.mission_node(pkg_share, arena_yaml, autonomy, use_sim_time=True)]
    else:
        # Without the mission node nothing performs its LOCALIZE turn, and map -> odom
        # (marker_localizer) never appears when the robot spawns facing away from the
        # start-zone markers. marker_search runs that same step and then exits.
        if autonomy:
            mission = [bringup.marker_search_node(use_sim_time=True)]
        print(f'[cac_sim] robot={robot}: mission_state_machine NOT started. '
              f'{robot_cfg.get("mission_note", "")} '
              + ('marker_search turns the robot in place until the markers give the map frame; then '
                 'drive with /cmd_vel or Nav2 goals.' if autonomy else
                 'autonomy:=false: nothing turns the robot, so the map frame appears only once the camera '
                 'sees the start-zone markers (drive with /cmd_vel).'))
    material_visualizer = Node(
        package='cac_sim', executable='material_visualizer', output='screen',
        condition=IfCondition(str(material_visual)),
        parameters=[{'world': 'cac_arena', 'use_sim_time': True}],
    )
    rviz = bringup.rviz_node(pkg_share, use_sim_time=True, condition=IfCondition(str(use_rviz)))
    return [gz_sim, robot_state_publisher, spawn_robot, bridge, ground_truth, *localization, *navigation,
            *mission, material_visualizer, rviz]


def _localhost_env(context, *args, **kwargs):
    """Keep Gazebo transport and ROS discovery on loopback (localhost_only:=true).

    Found by testing: on a flaky Wi-Fi interface gz-transport logged thousands of
    "multicast: Network is unreachable" errors, the ROS bridge stopped receiving
    /clock, sim time froze, TF lookups blocked and Nav2's bond watchdog shut the
    whole navigation stack down mid-mission. Tools run from another shell need
    the same two variables (README).
    """
    if not _bool(context, 'localhost_only'):
        return []
    return [SetEnvironmentVariable('GZ_IP', '127.0.0.1'),
            SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='rover',
                              description='Robot model from config/robots.yaml: rover (mission-validated) '
                                          'or cac_bot (CAD model; drive/navigation only)'),
        DeclareLaunchArgument('seed', default_value='42',
                              description='RNG seed for the obstacle layout and the rover start pose'),
        DeclareLaunchArgument('randomize', default_value='true',
                              description='false: no obstacles and a fixed start pose'),
        DeclareLaunchArgument('autonomy', default_value='true',
                              description='false: mission state machine idles (manual/teleop testing)'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('world', default_value='cac_arena.sdf',
                              description='Base world in share/cac_sim/worlds (the sand bed is regenerated)'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='Gazebo server only, no GUI (needs a display for sensors)'),
        DeclareLaunchArgument('egl', default_value='false',
                              description='Add --headless-rendering (known RGB-D camera segfault on some setups)'),
        DeclareLaunchArgument('material_visual', default_value='true',
                              description='Show the SIMULATED sand accounting in Gazebo (visual-only pile/dig marks)'),
        DeclareLaunchArgument('run_dir', default_value='',
                              description='Where generated world/meshes/params go (default <tmp>/cac_sim_runs/seed_N)'),
        DeclareLaunchArgument('eval', default_value='false',
                              description='true: also publish obstacle ground truth (/arena/ground_truth_obstacles) '
                                          'for RViz/evaluation; never consumed by the autonomy stack'),
        DeclareLaunchArgument('localhost_only', default_value='true',
                              description='Keep gz-transport and ROS 2 discovery on 127.0.0.1'),
        OpaqueFunction(function=_localhost_env),
        OpaqueFunction(function=launch_setup),
    ])
