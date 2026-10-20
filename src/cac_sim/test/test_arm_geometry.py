"""Unit tests for cac_sim.arm_geometry: the checks the mission and test_arm_sweep rely on
must agree with an independent FK and must actually catch contacts and spills."""
import math
import os

import numpy as np
import pytest

from cac_sim import arm_geometry as ag

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')


@pytest.fixture(scope='module')
def geo():
    return ag.load(os.path.join(ROOT, 'urdf', 'rover.urdf.xacro'))


def _q(q3, **extra):
    return dict(zip(ag.ARM_JOINTS, q3), **extra)


def _planar_lip(q3):
    """Independent planar FK (x forward, z up) from the xacro numbers: boom pivot at
    (0.38, 0.45); link pitches add up, positive = nose-down; stow offsets -0.7854 /
    2.4034 / 2.5832 rad; boom 0.36 m, stick 0.32 m; lip (0.14, -0.035) in the bucket."""
    t1 = -0.7854 + q3[0]
    t2 = t1 + 2.4034 + q3[1]
    t3 = t2 + 2.5832 + q3[2]

    def rot(t, x, z):            # pitch t about +y applied to (x, z)
        return x * math.cos(t) + z * math.sin(t), -x * math.sin(t) + z * math.cos(t)
    x, z = 0.38, 0.45
    dx, dz = rot(t1, 0.36, 0.0)
    x, z = x + dx, z + dz
    dx, dz = rot(t2, 0.32, 0.0)
    x, z = x + dx, z + dz
    dx, dz = rot(t3, 0.14, -0.035)
    return x + dx, z + dz


@pytest.mark.parametrize('q3', [(0, 0, 0), (0.30, -1.0, 2.10), (0.85, -1.25, 3.10), (-1.414, -1.864, 4.648),
                                (-1.0, -0.5, 1.0)])
def test_fk_matches_an_independent_planar_model(geo, q3):
    g, _ = geo
    lip = g.lip(_q(q3))
    assert lip[1] == pytest.approx(0.0, abs=1e-9)
    assert (lip[0], lip[2]) == pytest.approx(_planar_lip(q3), abs=1e-3)


def test_container_interior_matches_the_xacro(geo):
    g, _ = geo
    c = g.container
    # bin x -0.45..0.25, 1 cm walls, gate panel inside the rear edge, deck z 0.40, walls 0.10 m
    assert (c.x0, c.x1, c.half_width, c.floor, c.rim) == pytest.approx((-0.44, 0.24, 0.21, 0.40, 0.50), abs=1e-9)


def test_contacts_are_detected(geo):
    g, _ = geo
    assert g.contacts(_q((0, 0, 0))) == []                     # stowed: clear
    assert any('bucket_link' in h for h in g.contacts(_q((1.3, 0.05, 0.0))))   # bucket driven into the chassis
    # (within the joint limits the stick cannot point back and down, so no arm pose reaches
    # the container walls or the plate; the transfer's tight spot is the boom passing the
    # chassis front, checked in test_arm_sweep)
    # plate driven into the closed gate
    assert 'gate_link/pusher_link' in g.contacts({'pusher_joint': 0.65}, movers=ag.MECH_LINKS)
    assert g.contacts({'pusher_joint': 0.65, 'gate_joint': 1.4}, movers=ag.MECH_LINKS) == []


def test_check_path_reports_contacts_ground_and_spills(geo):
    g, b = geo
    r = ag.check_path(g, [(0, 0, 0), (1.3, 0.05, 0.0)], max_dq=0.05)
    assert r.contacts and not r.ok
    r = ag.check_path(g, [(0.30, -1.0, 2.10), (0.85, -1.25, 3.10)], max_dq=0.05)       # cut pose, no dig allowance
    assert r.ground and all(link == 'bucket_link' for _, link, _ in r.ground)
    r = ag.check_path(g, [(0.30, -1.0, 2.10), (0.85, -1.25, 3.10)], max_dq=0.05, dig_segments=(0,))
    assert not r.ground
    # the old dump pose (bucket inverted in front of the rover) spills any load, outside the container
    r = ag.check_path(g, [(0.30, -1.0, 2.10), (0.30, -1.35, 0.90)], b, 0.35e-3, max_dq=0.05)
    assert r.spills and r.min_hold_m3 == 0.0
    T = g.T('bucket_link', _q((0.30, -1.35, 0.90)))
    assert not b.releases_into(T, g.container)


def test_retention_model_behaves_physically(geo):
    g, b = geo
    up = np.eye(4)
    up[:3, 3] = (0.0, 0.0, 1.0)                                # level, open side up
    level = b.capacity(up)
    # level: sand surface may rise to the lip line; with the open front the repose plane
    # through the front-bottom edge limits it well below the struck volume
    assert 0.2 * b.struck_volume_m3 < level < 0.6 * b.struck_volume_m3
    flip = up.copy()
    flip[:3, :3] = np.diag([1.0, -1.0, -1.0])                 # upside down
    assert b.capacity(flip) == 0.0
    # tilting the open front down loses sand monotonically
    caps = []
    for a in np.radians([0, 10, 20, 40, 60]):
        T = up.copy()
        T[:3, :3] = [[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]]
        caps.append(b.capacity(T))
    assert all(x >= y - 1e-12 for x, y in zip(caps, caps[1:])) and caps[-1] < caps[0]


def test_interpolate_moves_joints_in_step():
    pts = ag.interpolate((0.0, 0.0, 0.0), (0.1, -0.5, 0.2), 0.01)
    assert len(pts) == 50 and pts[-1] == pytest.approx((0.1, -0.5, 0.2))
    for k, p in enumerate(pts, 1):            # every joint at the same fraction of its move
        assert p == pytest.approx((0.1 * k / 50, -0.5 * k / 50, 0.2 * k / 50))
