"""Simulation vs hardware launch: which processes each entry point would start.

The launch files are evaluated (arguments, OpaqueFunctions) against the source tree
without starting anything. Included launch files are recorded by path, not expanded.
"""
import importlib.util
import os
import re

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.utilities import perform_substitutions
from launch_ros.actions import Node

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))


def _share(name):
    return ROOT if name == 'cac_sim' else get_package_share_directory(name)


def evaluate(launch_file, tmp_path, **args):
    """-> (nodes as {'pkg/exe': [params...]}, included launch file basenames)."""
    spec = importlib.util.spec_from_file_location('lf_' + launch_file.replace('.', '_'),
                                                  os.path.join(ROOT, 'launch', launch_file))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    mod.get_package_share_directory = _share
    from cac_sim import bringup
    bringup_share, bringup.get_package_share_directory = bringup.get_package_share_directory, _share
    ctx = LaunchContext()
    args.setdefault('run_dir', str(tmp_path))
    ctx.launch_configurations.update(args)
    nodes, includes = {}, []

    def text(x):
        if isinstance(x, str):
            return x
        return ''.join(text(p) for p in x) if isinstance(x, (list, tuple)) else x.perform(ctx)

    def visit(entities):
        for e in entities:
            if isinstance(e, DeclareLaunchArgument):
                ctx.launch_configurations.setdefault(e.name, perform_substitutions(ctx, e.default_value))
            elif isinstance(e, OpaqueFunction):
                visit(e.execute(ctx) or [])
            elif isinstance(e, GroupAction):
                visit(e.get_sub_entities())
            elif isinstance(e, Node):
                if e.condition is not None and not e.condition.evaluate(ctx):
                    continue
                key = text(e._Node__package) + '/' + text(e._Node__node_executable)
                nodes.setdefault(key, []).append(e._Node__parameters)
            elif isinstance(e, IncludeLaunchDescription):
                includes.append(os.path.basename(text(e.launch_description_source._LaunchDescriptionSource__location)))
    try:
        visit(mod.generate_launch_description().entities)
    finally:
        bringup.get_package_share_directory = bringup_share
    return nodes, includes


SIM_ONLY = {'ros_gz_sim/create', 'ros_gz_bridge/parameter_bridge', 'cac_sim/obstacle_spawner',
            'cac_sim/material_visualizer'}
STACK = {'robot_state_publisher/robot_state_publisher', 'robot_localization/ekf_node', 'cac_sim/marker_localizer',
         'cac_sim/wall_filter', 'cac_sim/arena_boundary_publisher', 'cac_sim/crater_detector',
         'cac_sim/perception_node'}


def _dicts(plist):
    """The inline parameter dicts of one node, keys as plain strings (launch_ros
    normalizes them to tuples of TextSubstitution); parameter files are skipped."""
    key = lambda k: k if isinstance(k, str) else ''.join(t.text for t in k)
    return [{key(k): v for k, v in p.items()} for p in plist or [] if isinstance(p, dict)]


def _sim_time_values(params):
    return [d['use_sim_time'] for plist in params for d in _dicts(plist) if 'use_sim_time' in d]


def test_simulation_rover_starts_the_full_validated_graph(tmp_path):
    nodes, includes = evaluate('cac_sim.launch.py', tmp_path, randomize='false', use_rviz='false')
    assert set(nodes) == STACK | {'ros_gz_sim/create', 'ros_gz_bridge/parameter_bridge',
                                  'cac_sim/material_visualizer', 'cac_sim/mission_state_machine'}
    assert includes == ['gz_sim.launch.py', 'navigation_launch.py']
    for key, params in nodes.items():
        if key != 'ros_gz_sim/create':
            assert _sim_time_values(params), key


def test_simulation_cac_bot_spawns_the_cad_model_without_mission(tmp_path):
    nodes, includes = evaluate('cac_sim.launch.py', tmp_path, robot='cac_bot', randomize='false',
                               use_rviz='false')
    assert 'gz_sim.launch.py' in includes and 'ros_gz_sim/create' in nodes
    assert 'cac_sim/mission_state_machine' not in nodes
    # nothing else would turn it toward the markers -> no map -> odom (marker_search.py)
    assert 'cac_sim/marker_search' in nodes and _sim_time_values(nodes['cac_sim/marker_search']) == [True]
    with open(tmp_path / 'ros_gz_bridge.yaml') as f:
        bridge = f.read()
    assert '/arm/arm_joint/cmd' in bridge and '/arm/boom_joint/cmd' not in bridge


@pytest.mark.parametrize('extra', [{}, {'navigation': 'true'}, {'localization': 'slam_toolbox'},
                                   {'robot': 'rover', 'navigation': 'true', 'mission': 'true'}])
def test_hardware_launch_starts_no_simulation(tmp_path, extra):
    nodes, includes = evaluate('cac_hardware.launch.py', tmp_path, **extra)
    assert not set(nodes) & SIM_ONLY
    assert 'gz_sim.launch.py' not in includes
    assert 'robot_state_publisher/robot_state_publisher' in nodes
    for key, params in nodes.items():
        assert all(v is False for v in _sim_time_values(params)), key
    if extra.get('navigation') == 'true':
        assert 'navigation_launch.py' in includes and STACK - {'cac_sim/marker_localizer'} <= set(nodes)
        with open(tmp_path / 'nav2_params.yaml') as f:
            assert 'use_sim_time: true' not in f.read()
    if extra.get('localization') == 'slam_toolbox':
        assert 'online_async_launch.py' in includes and 'cac_sim/marker_localizer' not in nodes
    if extra.get('mission') == 'true':
        assert {'autonomy': False, 'use_sim_time': False} in _dicts(nodes['cac_sim/mission_state_machine'][0])


def test_hardware_launch_refuses_unsupported_combinations(tmp_path):
    with pytest.raises(RuntimeError, match='mission:=true is not available'):
        evaluate('cac_hardware.launch.py', tmp_path, mission='true')          # cac_bot
    with pytest.raises(RuntimeError, match='needs mission:=true'):
        evaluate('cac_hardware.launch.py', tmp_path, autonomy='true')
    with pytest.raises(FileNotFoundError):
        evaluate('cac_hardware.launch.py', tmp_path, drivers_launch='/nonexistent/drivers.launch.py')
    with pytest.raises(ValueError, match='localization'):
        evaluate('cac_hardware.launch.py', tmp_path, localization='gps')


def test_hardware_launch_includes_team_drivers(tmp_path):
    drivers = tmp_path / 'team_drivers.launch.py'
    drivers.write_text('from launch import LaunchDescription\n'
                       'def generate_launch_description():\n    return LaunchDescription([])\n')
    _, includes = evaluate('cac_hardware.launch.py', tmp_path, drivers_launch=str(drivers))
    assert includes == ['team_drivers.launch.py']


def test_robot_description_launch_is_model_only(tmp_path):
    nodes, includes = evaluate('robot_description.launch.py', tmp_path, use_rviz='false')
    assert set(nodes) == {'robot_state_publisher/robot_state_publisher',
                          'joint_state_publisher_gui/joint_state_publisher_gui'}
    assert includes == []


def test_simulation_cac_bot_autonomy_off_does_not_move_the_robot(tmp_path):
    nodes, _ = evaluate('cac_sim.launch.py', tmp_path, robot='cac_bot', randomize='false', use_rviz='false',
                        autonomy='false')
    assert 'cac_sim/marker_search' not in nodes


def test_rover_launch_has_no_marker_search(tmp_path):
    nodes, _ = evaluate('cac_sim.launch.py', tmp_path, randomize='false', use_rviz='false')
    assert 'cac_sim/marker_search' not in nodes


@pytest.mark.parametrize('extra', [{}, {'robot': 'cac_bot', 'navigation': 'true'}])
def test_hardware_launch_never_starts_marker_search(tmp_path, extra):
    nodes, _ = evaluate('cac_hardware.launch.py', tmp_path, **extra)
    assert 'cac_sim/marker_search' not in nodes


def test_marker_search_matches_mission_localize_step():
    """marker_search must stay the mission LOCALIZE step: same parameter defaults
    and the same rotate/hold timing."""
    import inspect
    from cac_sim import marker_search, mission_state_machine as msm
    src = inspect.getsource(msm)
    for name in ('localize_spin_rate', 'localize_timeout_sec', 'localize_max_rot_rad'):
        mission_default = re.search(rf"dp\('{name}', ([0-9.]+)\)", src).group(1)
        search_default = re.search(rf"declare_parameter\('{name}', ([0-9.]+)\)",
                                   inspect.getsource(marker_search)).group(1)
        assert float(mission_default) == float(search_default), name
    step = inspect.getsource(msm.MissionStateMachine._handle_localize)
    assert f'% {marker_search.PERIOD_SEC} < {marker_search.ROTATE_SEC}' in step
