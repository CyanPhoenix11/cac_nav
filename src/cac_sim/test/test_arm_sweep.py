"""Excavator arm: the mission's arm motions (config/arm_params.yaml) checked with
cac_sim/arm_geometry against the expanded URDF.

Every motion is the linear joint-space path the mission streams (all joints in step),
sampled every 0.01 rad, with the arm's collision volume sampled every 1 cm:
  - 1 cm clearance from every non-adjacent rover part (chassis, container walls, gate,
    push plate, wheels, rockers, sensors, pedestal, other arm links);
  - the arm stays 2 cm above the sand, except the bucket, which may cut 3 cm into it
    between the cut and curl poses;
  - while loaded (curl -> pour), the bucket holds the design scoop (material.scoop_fill_l)
    at every sample unless everything it releases falls into the container;
  - the pour pose releases into the container and keeps at most transfer_residue_max.

Gazebo does not self-collide the links of one model, so an intersection would not be
stopped by physics -- the bucket would just pass through the container. These checks are
what keep the poses honest. The retention model is static geometry (arm_geometry docstring).
"""
import math
import os

import numpy as np
import pytest
import yaml

from cac_sim import arena_layout
from cac_sim import arm_geometry as ag

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, '..')
P = arena_layout.load_params(os.path.join(ROOT, 'config', 'arena_params.yaml'))
LOAD = P['material']['scoop_fill_l'] / 1000.0


@pytest.fixture(scope='module')
def geo():
    return ag.load(os.path.join(ROOT, 'urdf', 'rover.urdf.xacro'))


def _arm():
    with open(os.path.join(ROOT, 'config', 'arm_params.yaml')) as f:
        arm = yaml.safe_load(f)['/**']['ros__parameters']['arm']
    n = len(arm['joints'])
    assert tuple(arm['joints']) == ag.ARM_JOINTS
    seqs = {k: [tuple(arm[k][i:i + n]) for i in range(0, len(arm[k]), n)]
            for k in ('dig_sequence', 'verify_sequence', 'transfer_sequence', 'pour_sequence', 'stow_sequence')}
    return arm, tuple(arm['stow']), seqs


def _q(q3):
    return dict(zip(ag.ARM_JOINTS, q3))


def _report(r):
    return f'{len(r.contacts)} contacts {r.contacts[:2]}, {len(r.ground)} ground {r.ground[:2]}, ' \
           f'{len(r.spills)} spills {r.spills[:2]}'


def test_fk_matches_the_documented_poses(geo):
    g, b = geo
    arm, stow, s = _arm()
    cut, curl = s['dig_sequence'][1], s['dig_sequence'][2]
    lip = g.lip(_q(cut))
    assert lip[0] == pytest.approx(arm['dig_lip_forward'], abs=0.01)   # mission repositioning uses it
    assert 0.0 < lip[2] < P['material']['max_cut_height']               # the scoop's cut-height rule
    assert b.capacity(g.T('bucket_link', _q(stow))) == 0.0              # stowed bucket opening faces down
    assert b.capacity(g.T('bucket_link', _q(curl))) >= LOAD             # the curl pose holds the design scoop


def test_bucket_interior_matches_the_urdf_plates(geo):
    g, b = geo
    # urdf/arm.xacro: 1 cm plates; back plate at x=0, floor at z=-0.035, sides at y=+-0.075,
    # 0.14 m long, 0.07 m high: interior x 0.005..0.14, |y| <= 0.07, z -0.030..0.035
    assert (b.x0, b.x1, b.y1, b.z0, b.z1) == pytest.approx((0.005, 0.14, 0.07, -0.030, 0.035), abs=1e-9)
    # the 5 mm cell model reproduces the struck volume
    assert len(b.cells) * b.cell_volume == pytest.approx(b.struck_volume_m3, rel=0.02)
    # holding capacity: 0 upside down, never above the struck volume, at most ~half of it
    # (open on top AND front, 30 deg repose)
    caps = [b.capacity(g.T('bucket_link', _q((0.30, -1.0, k)))) for k in np.arange(-0.1, 4.7, 0.1)]
    assert min(caps) == 0.0 and max(caps) < 0.55 * b.struck_volume_m3


def test_joint_limits_cover_every_mission_pose(geo):
    g, _ = geo
    _, stow, seqs = _arm()
    for pose in [stow] + [p for s in seqs.values() for p in s]:
        for j, v in zip(ag.ARM_JOINTS, pose):
            lo, hi = g.limits[j]
            assert lo <= v <= hi, (j, v, (lo, hi))


def test_dig_motion_clears_rover_and_ground(geo):
    g, b = geo
    _, stow, s = _arm()
    path = [stow] + s['dig_sequence']                     # stow -> approach -> cut -> curl
    r = ag.check_path(g, path, dig_segments=(1, 2))         # approach -> cut, cut -> curl may cut the sand
    assert r.ok, _report(r)


def test_loaded_lift_and_pour_hold_the_scoop_and_clear_the_rover(geo):
    g, b = geo
    _, _, s = _arm()
    curl = s['dig_sequence'][-1]
    path = [curl] + s['verify_sequence'] + s['transfer_sequence'] + s['pour_sequence']
    r = ag.check_path(g, path, b, LOAD)
    assert r.ok, _report(r)
    assert r.min_hold_m3 >= LOAD * 1.25          # margin to the design scoop while not over the container
    assert r.min_ground_z > 0.05


def test_pour_releases_into_the_container(geo):
    g, b = geo
    _, _, s = _arm()
    T = g.T('bucket_link', _q(s['pour_sequence'][-1]))
    assert b.releases_into(T, g.container)
    assert b.capacity(T) <= P['material']['transfer_residue_max'] * LOAD
    ow = b.open_points(T)
    c = g.container
    assert c.x0 + 0.05 < ow[:, 0].min() and ow[:, 0].max() < c.x1 - 0.05      # well inside, not at a wall
    # W4 (just before the pour) still holds the load: nothing leaves before the bucket is over the container
    assert b.capacity(g.T('bucket_link', _q(s['transfer_sequence'][-1]))) >= LOAD


def test_return_to_stow_clears_rover_and_ground(geo):
    g, _ = geo
    _, stow, s = _arm()
    path = s['pour_sequence'] + s['stow_sequence']
    assert path[-1] == stow
    r = ag.check_path(g, path)
    assert r.ok, _report(r)


def test_retract_after_a_failed_dig_clears(geo):
    g, _ = geo
    _, stow, s = _arm()
    r = ag.check_path(g, [s['dig_sequence'][-1]] + s['verify_sequence'] + [stow])
    assert r.ok, _report(r)


def test_transfer_path_keeps_a_2cm_margin_over_the_container(geo):
    """Tracking margin: from the lifted bucket to the pour and back, every part keeps 2 cm
    (twice the check clearance) -- the streamed motion may lag its setpoint by up to
    arm.tracking_tolerance (0.03 rad) before the stream waits."""
    g, _ = geo
    _, _, s = _arm()
    path = s['verify_sequence'] + s['transfer_sequence'] + s['pour_sequence'] + s['stow_sequence']
    r = ag.check_path(g, path, clearance=0.02, max_dq=0.02)
    assert not r.contacts, r.contacts[:3]


def test_stowed_arm_outside_camera_view(geo):
    g, _ = geo
    _, stow, _ = _arm()
    q = _q(stow)
    T_cam = g.T('camera_link', q)
    hfov = 1.15
    vfov = 2 * math.atan(math.tan(hfov / 2) * 480 / 640)
    for link in ag.ARM_LINKS:
        p = g.points(link, q)
        loc = (p - T_cam[:3, 3]) @ T_cam[:3, :3]          # camera_link: x forward, y left, z up
        ahead = loc[:, 0] > 0.05
        in_view = ahead & (np.abs(np.arctan2(loc[:, 1], loc[:, 0])) < hfov / 2) \
            & (np.abs(np.arctan2(loc[:, 2], loc[:, 0])) < vfov / 2)
        assert not in_view.any(), f'{link} occludes the camera when stowed'


def test_arm_envelope_and_stability_over_the_cycle(geo):
    """Deploy-time height (rulebook: up to 1.75 m after the start) and the CoG staying
    between the axles with the design load in the bucket."""
    g, _ = geo
    _, stow, s = _arm()
    path = [stow] + s['dig_sequence'] + s['verify_sequence'] + s['transfer_sequence'] + s['pour_sequence']
    kg = LOAD * P['material']['bulk_density_kg_m3']
    wx = P['robot']['wheel_x_offset']
    for a, c in zip(path, path[1:]):
        for q3 in ag.interpolate(a, c, 0.05):
            q = _q(q3)
            assert g.top_z(q) <= 1.75
            T = g.T('bucket_link', q)
            _, cog = g.center_of_mass(q, [(kg, T[:3, 3])])
            assert -wx + 0.2 < cog[0] < wx - 0.2 and cog[2] < 0.4
