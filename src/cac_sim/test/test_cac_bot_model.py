"""CAC_Bot (team CAD model) adapter: faithful to the export, REP-103 frames, drivable,
consistent with the launch configuration.

The export (urdf/cac_bot/source/CAC_Bot_fusion_export.urdf) is the reference: every
mass, inertia, joint origin, limit and mesh must survive the adaptation unchanged except
for the documented changes (names, base_footprint/base_link frames, wheel-axis sign,
simulation collisions/plugins, placeholder sensors).
"""
import hashlib
import os
import shutil
import struct
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

from cac_sim import arm_geometry as ag
from cac_sim import bringup

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
XACRO = os.path.join(ROOT, 'urdf', 'cac_bot', 'cac_bot.urdf.xacro')
SOURCE = os.path.join(ROOT, 'urdf', 'cac_bot', 'source', 'CAC_Bot_fusion_export.urdf')
MESHES = os.path.join(ROOT, 'meshes', 'cac_bot')
CFG = bringup.robot_config(ROOT, 'cac_bot')
RENAMED = {   # export name -> adapter name
    'Revolute 11': 'front_left_wheel_joint', 'Revolute 9': 'front_right_wheel_joint',
    'Revolute 10': 'rear_left_wheel_joint', 'Revolute 8': 'rear_right_wheel_joint',
    'Revolute 14': 'arm_joint', 'Slider 13': 'gate_slide_joint',
    'base_link': 'chassis_link', 'Wheels__3__1': 'front_left_wheel_link', 'Wheels_1': 'front_right_wheel_link',
    'Wheels__2__1': 'rear_left_wheel_link', 'Wheels__1__1': 'rear_right_wheel_link',
    'Arm_1': 'arm_link', 'Gate_1': 'gate_link',
}
ARM_UPPER = 2.408554


def _expand(*args):
    return ET.fromstring(ag.expand_xacro(XACRO) if not args else
                         subprocess.run(['xacro', XACRO, *args], capture_output=True, text=True,
                                        check=True).stdout)


@pytest.fixture(scope='module')
def urdf():
    return _expand()


@pytest.fixture(scope='module')
def source():
    return ET.parse(SOURCE).getroot()


def _vec(s):
    return np.array([float(v) for v in s.split()])


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _origin(el):
    T = np.eye(4)
    o = el.find('origin')
    if o is not None:
        T[:3, :3] = _rpy(*_vec(o.get('rpy', '0 0 0')))
        T[:3, 3] = _vec(o.get('xyz', '0 0 0'))
    return T


def _axis_rot(axis, q):
    a = axis / np.linalg.norm(axis)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    T = np.eye(4)
    T[:3, :3] = np.eye(3) + np.sin(q) * K + (1 - np.cos(q)) * K @ K
    return T


def fk(urdf, link, q=None):
    """base_footprint -> link transform for joint values q (dict, default 0)."""
    q = q or {}
    by_child = {j.find('child').get('link'): j for j in urdf.findall('joint')}
    T = np.eye(4)
    while link != 'base_footprint':
        j = by_child[link]
        Tj = _origin(j)
        if j.get('type') in ('revolute', 'continuous'):
            Tj = Tj @ _axis_rot(_vec(j.find('axis').get('xyz')), q.get(j.get('name'), 0.0))
        elif j.get('type') == 'prismatic':
            Tj = Tj.copy()
            Tj[:3, 3] += Tj[:3, :3] @ (_vec(j.find('axis').get('xyz')) * q.get(j.get('name'), 0.0))
        T = Tj @ T
        link = j.find('parent').get('link')
    return T


def _stl(path):
    d = open(path, 'rb').read()
    n = struct.unpack('<I', d[80:84])[0]
    a = np.frombuffer(d[84:84 + n * 50], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
    return a['v'].reshape(-1, 3).astype(float)


def _mesh_points(urdf, link, q=None):
    """Visual mesh vertices of `link` in base_footprint."""
    el = urdf.find(f"link[@name='{link}']")
    pts = []
    for vis in el.findall('visual'):
        mesh = vis.find('geometry/mesh')
        if mesh is None:
            continue
        v = _stl(os.path.join(MESHES, os.path.basename(mesh.get('filename')))) * _vec(mesh.get('scale'))
        T = fk(urdf, link, q) @ _origin(vis)
        pts.append(v @ T[:3, :3].T + T[:3, 3])
    return np.vstack(pts)


MESH_LINKS = ['chassis_link', 'arm_link', 'gate_link', 'front_left_wheel_link', 'front_right_wheel_link',
              'rear_left_wheel_link', 'rear_right_wheel_link']


def test_meshes_are_the_unmodified_export():
    sums = dict(reversed(line.split()) for line in
                open(os.path.join(ROOT, 'urdf', 'cac_bot', 'source', 'SHA256SUMS')).read().splitlines())
    for f in sorted(os.listdir(MESHES)):
        assert hashlib.sha256(open(os.path.join(MESHES, f), 'rb').read()).hexdigest() == sums[f]
    assert len(sums) == len(os.listdir(MESHES)) == 7


def test_names_are_ros2_safe_and_the_tree_is_rep103(urdf):
    import re
    names = [e.get('name') for e in urdf.findall('link') + urdf.findall('joint')]
    assert all(re.fullmatch(r'[a-z][a-z0-9_]*', n) for n in names), names
    children = {j.find('child').get('link') for j in urdf.findall('joint')}
    roots = [l.get('name') for l in urdf.findall('link') if l.get('name') not in children]
    assert roots == ['base_footprint']
    for frame in ('base_link', 'lidar_link', 'imu_link', 'camera_link', 'camera_optical_link'):
        assert frame in names


def test_export_data_preserved(urdf, source):
    """Masses, inertias, joint origins/limits and mesh offsets are the export's numbers."""
    for sl in source.findall('link'):
        al = urdf.find(f"link[@name='{RENAMED[sl.get('name')]}']")
        si, ai = sl.find('inertial'), al.find('inertial')
        assert float(si.find('mass').get('value')) == pytest.approx(float(ai.find('mass').get('value')))
        for k in ('ixx', 'iyy', 'izz', 'ixy', 'ixz', 'iyz'):
            assert float(si.find('inertia').get(k)) == pytest.approx(float(ai.find('inertia').get(k)), abs=1e-12)
        assert np.allclose(_vec(si.find('origin').get('xyz')), _vec(ai.find('origin').get('xyz')), atol=1e-9)
        sv = sl.find('visual')
        av = al.find('visual')
        assert np.allclose(_origin(sv), _origin(av))
        assert os.path.basename(sv.find('geometry/mesh').get('filename')) == \
            os.path.basename(av.find('geometry/mesh').get('filename'))
    for sj in source.findall('joint'):
        aj = urdf.find(f"joint[@name='{RENAMED[sj.get('name')]}']")
        assert aj.get('type') == sj.get('type')
        assert RENAMED[sj.find('child').get('link')] == aj.find('child').get('link')
        assert np.allclose(_origin(sj), _origin(aj))
        # wheel axes may only change sign (ADAPTATION 3)
        assert np.allclose(np.abs(_vec(sj.find('axis').get('xyz'))), np.abs(_vec(aj.find('axis').get('xyz'))))
        if sj.find('limit') is not None:
            for k in ('lower', 'upper', 'effort', 'velocity'):
                assert float(sj.find('limit').get(k)) == float(aj.find('limit').get(k))
    total = sum(float(m.get('value')) for m in source.iter('mass'))
    assert total == pytest.approx(260.458, abs=0.01)   # FLAGGED: > 80 kg rule limit, kept as supplied


def test_wheels_rep103_and_drive_forward(urdf):
    """Wheel centres symmetric about base_footprint, contact at z = 0, and +velocity on
    every wheel rolls the robot forward (+x): the contact point moves backward."""
    r = 0.0845
    expect = {'front_left': (0.15, 0.2131), 'front_right': (0.15, -0.2131),
              'rear_left': (-0.15, 0.2131), 'rear_right': (-0.15, -0.2131)}
    for w, (x, y) in expect.items():
        link = urdf.find(f"link[@name='{w}_wheel_link']")
        T = fk(urdf, f'{w}_wheel_link')
        hub = T @ _origin(link.find('collision'))
        assert np.allclose(hub[:3, 3], [x, y, r], atol=2e-3), (w, hub[:3, 3])
        j = urdf.find(f"joint[@name='{w}_wheel_joint']")
        axis = T[:3, :3] @ _vec(j.find('axis').get('xyz'))
        assert np.allclose(axis, [0, 1, 0], atol=1e-9), (w, axis)
        contact_velocity = np.cross(axis, [0, 0, -r])     # for +1 rad/s
        assert contact_velocity[0] < 0
        pts = _mesh_points(urdf, f'{w}_wheel_link')
        assert pts[:, 2].min() == pytest.approx(0.0, abs=1e-3)
    plug = next(p for p in urdf.iter('plugin') if p.get('name') == 'gz::sim::systems::DiffDrive')
    assert float(plug.find('wheel_separation').text) == pytest.approx(0.4262)
    assert float(plug.find('wheel_radius').text) == pytest.approx(r)


def test_arm_sweep_footprint_height_and_hold(urdf):
    """robots.yaml footprint contains the model over the whole arm range; the arm stays
    under 1.75 m; the spawn hold pose keeps the bucket off the ground; the stowed
    robot fits the 1.5 x 0.75 x 0.75 m envelope."""
    fp = np.array(yaml.safe_load(CFG['nav2_footprint']))
    x0, x1, y0, y1 = fp[:, 0].min(), fp[:, 0].max(), fp[:, 1].min(), fp[:, 1].max()
    body = np.vstack([_mesh_points(urdf, l) for l in MESH_LINKS if l != 'arm_link'])
    hold = [p for p in urdf.iter('plugin') if p.findtext('joint_name') == 'arm_joint'][0]
    q_hold = float(hold.findtext('initial_position'))
    for q in list(np.linspace(0.0, ARM_UPPER, 60)) + [q_hold]:
        pts = np.vstack([body, _mesh_points(urdf, 'arm_link', {'arm_joint': q})])
        assert x0 <= pts[:, 0].min() and pts[:, 0].max() <= x1, q
        assert y0 <= pts[:, 1].min() and pts[:, 1].max() <= y1, q
        assert pts[:, 2].max() <= 1.75
    stowed = np.vstack([body, _mesh_points(urdf, 'arm_link', {'arm_joint': q_hold})])
    ext = sorted(stowed.max(0) - stowed.min(0))      # any orientation may be chosen (rulebook)
    assert all(a <= b for a, b in zip(ext, [0.75, 0.75, 1.5])), ext
    assert _mesh_points(urdf, 'arm_link', {'arm_joint': q_hold})[:, 2].min() > 0.03
    # documented: at the CAD zero the bucket is below the contact plane
    assert _mesh_points(urdf, 'arm_link', {'arm_joint': 0.0})[:, 2].min() < 0.0
    # positive arm motion raises the bucket
    assert _mesh_points(urdf, 'arm_link', {'arm_joint': 1.0})[:, 2].max() > \
        _mesh_points(urdf, 'arm_link', {'arm_joint': 0.2})[:, 2].max()
    # the gate slides straight up
    g0, g1 = fk(urdf, 'gate_link'), fk(urdf, 'gate_link', {'gate_slide_joint': 0.13})
    assert np.allclose(g1[:3, 3] - g0[:3, 3], [0, 0, 0.13], atol=1e-9)


def test_lidar_plane_matches_wall_filter(urdf):
    import inspect
    from cac_sim import wall_filter
    assert "'lidar_height', 0.10" in inspect.getsource(wall_filter)
    assert fk(urdf, 'lidar_link')[2, 3] == pytest.approx(0.10)


def test_controllers_match_robots_yaml_and_bridge(urdf):
    topics = sorted(p.findtext('topic') for p in urdf.iter('plugin')
                    if p.get('name') == 'gz::sim::systems::JointPositionController')
    assert topics == sorted(CFG['actuators'])
    for name in ('rover', 'cac_bot'):
        cfg = bringup.robot_config(ROOT, name)
        bridged = {b['topic_name']: b for b in bringup.bridge_entries(ROOT, cfg)}
        for t in cfg['actuators']:
            assert bridged[t]['direction'] == 'ROS_TO_GZ' and bridged[t]['gz_type_name'] == 'gz.msgs.Double'
        for t in ('/clock', '/cmd_vel', '/odom_raw', '/imu', '/scan', '/joint_states', '/camera/points'):
            assert t in bridged
    # cac_bot's gate is prismatic (m): its topic must not reuse the rover's revolute gate topic (rad)
    assert '/container/gate_joint/cmd' not in CFG['actuators']


def test_hardware_variant_has_no_gazebo_systems_and_merges_ros2_control(tmp_path):
    hw = _expand('sim:=false')
    assert not list(hw.iter('plugin'))
    assert {j.get('name') for j in hw.findall('joint')} == {j.get('name') for j in _expand().findall('joint')}
    block = tmp_path / 'rc.xacro'
    block.write_text('<robot xmlns:xacro="http://www.ros.org/wiki/xacro"><ros2_control name="team_hw" '
                     'type="system"><hardware><plugin>team_pkg/TeamSystem</plugin></hardware>'
                     '<joint name="arm_joint"><command_interface name="position"/></joint>'
                     '</ros2_control></robot>')
    merged = _expand('sim:=false', f'ros2_control:={block}')
    assert merged.find('ros2_control').get('name') == 'team_hw'
    rover = ET.fromstring(subprocess.run(['xacro', os.path.join(ROOT, 'urdf', 'rover.urdf.xacro'), 'sim:=false',
                                          f'ros2_control:={block}'], capture_output=True, text=True,
                                         check=True).stdout)
    assert not rover.findall('gazebo/plugin') and rover.find('ros2_control') is not None


def test_nav2_params_per_robot_and_clock(tmp_path):
    with open(bringup.nav2_params_file(ROOT, CFG, str(tmp_path / 'b'), use_sim_time=False)) as f:
        text = f.read()
    assert text.count(CFG['nav2_footprint']) == 2 and bringup.ROVER_FOOTPRINT not in text
    assert 'use_sim_time: true' not in text and 'use_sim_time: false' in text
    with open(bringup.nav2_params_file(ROOT, bringup.robot_config(ROOT, 'rover'), str(tmp_path / 'r'),
                                       use_sim_time=True)) as f:
        assert f.read().count(bringup.ROVER_FOOTPRINT) == 2


@pytest.mark.skipif(shutil.which('check_urdf') is None, reason='check_urdf not installed')
@pytest.mark.parametrize('args', [(), ('sim:=false',)])
def test_check_urdf(tmp_path, args):
    path = tmp_path / 'cac_bot.urdf'
    path.write_text(ET.tostring(_expand(*args), encoding='unicode'))
    subprocess.run(['check_urdf', str(path)], capture_output=True, text=True, check=True)


@pytest.mark.skipif(shutil.which('gz') is None, reason='gz CLI not available')
def test_sdf_conversion_keeps_joints_sensors_and_plugins(tmp_path):
    path = tmp_path / 'cac_bot.urdf'
    path.write_text(ag.expand_xacro(XACRO))
    sdf = ET.fromstring(subprocess.run(['gz', 'sdf', '-p', str(path)], capture_output=True, text=True,
                                       check=True).stdout)
    joints = {j.get('name') for j in sdf.iter('joint')}
    assert {'arm_joint', 'gate_slide_joint', 'front_left_wheel_joint', 'rear_right_wheel_joint'} <= joints
    assert {s.findtext('topic') for s in sdf.iter('sensor')} == {'/scan', '/imu', '/camera'}
    assert {s.findtext('gz_frame_id') for s in sdf.iter('sensor')} == {'lidar_link', 'imu_link', 'camera_link'}
