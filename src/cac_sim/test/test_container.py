"""Onboard container, rear gate and push plate: geometry, interlocks and the consistency of
the URDF joints, Gazebo controllers, ros_gz_bridge topics and mission parameters.

The gate and plate are SIMULATED mechanisms: they move in Gazebo, but no sand does. What
these tests establish is that the mechanisms fit (no part sweeps through another), that
the commands reach them, and that the bookkeeping numbers match the geometry.
"""
import os
import re
import shutil
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

from cac_sim import arena_layout
from cac_sim import arm_geometry as ag
from cac_sim import bringup

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
P = arena_layout.load_params(os.path.join(ROOT, 'config', 'arena_params.yaml'))
with open(os.path.join(ROOT, 'config', 'arm_params.yaml')) as f:
    ARMP = yaml.safe_load(f)['/**']['ros__parameters']
CONT = ARMP['container']


@pytest.fixture(scope='module')
def geo():
    return ag.load(os.path.join(ROOT, 'urdf', 'rover.urdf.xacro'))


@pytest.fixture(scope='module')
def urdf_xml():
    return ag.expand_xacro(os.path.join(ROOT, 'urdf', 'rover.urdf.xacro'))


def test_gate_swing_clears_the_rover(geo):
    g, _ = geo
    lo, hi = g.limits['gate_joint']
    assert lo == 0.0 and CONT['gate_closed_max'] < CONT['gate_open_min'] < CONT['gate_open'] <= hi
    for q in np.arange(lo, hi + 1e-9, 0.02):
        assert g.contacts({'gate_joint': q}, movers=ag.MECH_LINKS) == [], q


def test_plate_stroke_clears_the_rover_with_the_gate_open(geo):
    g, _ = geo
    assert g.limits['pusher_joint'] == (0.0, pytest.approx(CONT['pusher_stroke']))
    for q in np.arange(0.0, CONT['pusher_stroke'] + 1e-9, 0.01):
        assert g.contacts({'gate_joint': CONT['gate_open_min'], 'pusher_joint': q}, movers=ag.MECH_LINKS) == [], q


def test_plate_would_hit_a_closed_gate_hence_the_interlock(geo):
    """The mission moves the plate only with the gate measured open and closes the gate
    only with the plate measured home (mission_state_machine DISCHARGE)."""
    g, _ = geo
    hits = [q for q in np.arange(0.0, CONT['pusher_stroke'] + 1e-9, 0.01)
            if 'gate_link/pusher_link' in g.contacts({'pusher_joint': q}, movers=ag.MECH_LINKS)]
    assert hits and min(hits) > CONT['pusher_stroke'] - 0.05      # only near the end of the stroke
    assert CONT['pusher_tolerance'] < min(hits)                    # "home" is far from it


def test_plate_end_of_stroke_is_at_the_rear_edge(geo):
    g, _ = geo
    rear = g.points('pusher_link', {'pusher_joint': CONT['pusher_stroke'], 'gate_joint': 1.4})[:, 0].min()
    hinge = g.T('gate_link', {})[0, 3]
    assert hinge == pytest.approx(-0.45) and 0.0 < rear - hinge <= 0.02


def test_open_gate_stays_clear_of_the_ground_and_wheels(geo):
    g, _ = geo
    pts = g.points('gate_link', {'gate_joint': CONT['gate_open']})
    assert pts[:, 2].min() > 0.40                       # swings up, never down toward the berm
    assert pts[:, 0].min() > -0.60                      # 13 cm behind the rear edge at most


def test_container_capacity_matches_material_params(geo):
    g, _ = geo
    c = g.container
    plate_face = g.points('pusher_link', {})[:, 0].min()       # rear face of the plate at home
    usable = (plate_face - c.x0) * 2 * c.half_width * (c.rim - c.floor)
    assert P['material']['container_capacity_l'] / 1000.0 == pytest.approx(usable, rel=0.01)
    assert P['material']['pusher_stroke'] == CONT['pusher_stroke']


def test_arm_never_reaches_the_container_parts(geo):
    """Within the joint limits the arm cannot sweep into the container walls, gate or plate
    (coarse grid over the whole joint space)."""
    g, _ = geo
    lim = [g.limits[j] for j in ag.ARM_JOINTS]
    for b in np.linspace(*lim[0], 8):
        for s in np.linspace(*lim[1], 6):
            for k in np.linspace(*lim[2], 6):
                hit = g.contacts(dict(zip(ag.ARM_JOINTS, (b, s, k))), step=0.02)
                assert not any(x for x in hit if re.search('bin_link|gate_link|pusher_link', x)), (b, s, k, hit)


def test_controllers_and_bridge_cover_the_mechanisms(urdf_xml):
    root = ET.fromstring(urdf_xml)
    topics = {}
    for plug in root.iter('plugin'):
        if plug.get('name') == 'gz::sim::systems::JointPositionController':
            topics[plug.find('joint_name').text] = plug.find('topic').text
    joints = {j.get('name'): j.get('type') for j in root.findall('joint')}
    assert joints['gate_joint'] == 'revolute' and joints['pusher_joint'] == 'prismatic'
    assert topics['gate_joint'] == '/container/gate_joint/cmd'
    assert topics['pusher_joint'] == '/container/pusher_joint/cmd'
    for j in ag.ARM_JOINTS:
        assert topics[j] == f'/arm/{j}/cmd'
    # what the simulation launch bridges: shared topics + the rover's actuators
    bridged = {b['topic_name']: b for b in bringup.bridge_entries(ROOT, bringup.robot_config(ROOT, 'rover'))}
    for t in topics.values():
        assert t in bridged and bridged[t]['direction'] == 'ROS_TO_GZ' and bridged[t]['gz_type_name'] == 'gz.msgs.Double'
    src = open(os.path.join(ROOT, 'cac_sim', 'mission_state_machine.py')).read()
    assert "f'/container/{j}/cmd'" in src and "f'/arm/{j}/cmd'" in src


def test_sdf_conversion_keeps_the_mechanism_joints(urdf_xml, tmp_path):
    if shutil.which('gz') is None:
        pytest.skip('gz CLI not available')
    path = tmp_path / 'rover.urdf'
    path.write_text(urdf_xml)
    sdf = ET.fromstring(subprocess.run(['gz', 'sdf', '-p', str(path)], capture_output=True, text=True,
                                       check=True).stdout)
    joints = {j.get('name'): j for j in sdf.iter('joint')}
    for name, kind in (('gate_joint', 'revolute'), ('pusher_joint', 'prismatic')):
        assert name in joints and joints[name].get('type') == kind
        # bin_link (fixed) is lumped into the chassis body, like the arm pedestal
        assert joints[name].find('parent').text == joints['boom_joint'].find('parent').text


def _plate_controller(urdf_xml):
    root = ET.fromstring(urdf_xml)
    for plug in root.iter('plugin'):
        if plug.get('name') == 'gz::sim::systems::JointPositionController' and \
                plug.find('joint_name').text == 'pusher_joint':
            return {k: float(plug.find(k).text) for k in ('p_gain', 'i_gain', 'd_gain', 'i_max', 'i_min', 'cmd_max')}
    raise AssertionError('no pusher_joint controller')


def _simulate_plate(gains, mass, damping, stroke, vmax, sequence, dt=0.001):
    """1-D plate on the prismatic joint with hard stops at 0 and the stroke, driven by
    gz-math's PID as gz JointPositionController uses it (error = measured - target;
    iErr += i*dt*error clamped to [i_min, i_max] in force units; force = -(p*e + iErr + d*de/dt),
    clamped to cmd_max). The joint's velocity limit is enforced as DART does (measured in the
    mechanism test: a 0.65 m retract took 3.1 s at the 0.2 m/s limit -- long enough to
    saturate the integral). sequence: [(duration_s, setpoint_fn(t, x))]. Returns x at the
    end of each step of the sequence."""
    x = v = i_err = 0.0
    e_last = None
    out = []
    for duration, setpoint in sequence:
        t = 0.0
        while t < duration:
            target = setpoint(t, x)
            e = x - target
            i_err = min(gains['i_max'], max(gains['i_min'], i_err + gains['i_gain'] * dt * e))
            de = 0.0 if e_last is None else (e - e_last) / dt
            e_last = e
            f = -(gains['p_gain'] * e + i_err + gains['d_gain'] * de)
            f = min(gains['cmd_max'], max(-gains['cmd_max'], f)) - damping * v
            v = min(vmax, max(-vmax, v + f / mass * dt))
            x += v * dt
            if x <= 0.0 or x >= stroke:          # inelastic hard stop (joint limit)
                x = min(stroke, max(0.0, x))
                v = 0.0
            t += dt
        out.append(x)
    return out


def test_plate_reaches_full_stroke_on_every_discharge(urdf_xml):
    """Regression (mechanism-only Gazebo test, 2026-10-19): with an integral term the
    retract to home -- which is also the joint's lower limit -- wound the integral to its
    -i_max cap; the hard stop then held the plate at zero error, so it never unwound, and
    every later push lagged i_max/p (5 cm) and ended 1.4-2.2 cm short of the stroke.
    The plate runs the mission's sequence twice: stream to the stroke, dwell, step home,
    hold; both pushes must end within pusher_tolerance of the stroke."""
    root = ET.fromstring(urdf_xml)
    joint = next(j for j in root.findall('joint') if j.get('name') == 'pusher_joint')
    link = next(lk for lk in root.findall('link') if lk.get('name') == 'pusher_link')
    mass = float(link.find('inertial/mass').get('value'))
    damping = float(joint.find('dynamics').get('damping'))
    stroke, speed, lag_max = CONT['pusher_stroke'], CONT['pusher_speed'], CONT['pusher_lag_max']
    state = {}

    def stream(t, x):                       # the mission's setpoint stream (waits while lagging)
        s = state.setdefault('set', 0.0)
        if s - x <= lag_max:
            state['set'] = min(stroke, s + speed * 0.001)
        return state['set']

    def push():
        def fn(t, x):
            if t == 0.0:
                state.clear()
            return stream(t, x)
        return (stroke / speed * 1.5, fn)
    dwell = (CONT['pusher_dwell_sec'], lambda t, x: stroke)
    home = (5.0, lambda t, x: 0.0)
    vmax = float(joint.find('limit').get('velocity'))
    ends = _simulate_plate(_plate_controller(urdf_xml), mass, damping, stroke, vmax,
                           [push(), dwell, home, push(), dwell, home, push(), dwell])
    pushes = [ends[1], ends[4], ends[7]]
    assert all(p >= stroke - CONT['pusher_tolerance'] for p in pushes), pushes
    assert ends[2] <= CONT['pusher_tolerance'] and ends[5] <= CONT['pusher_tolerance']
