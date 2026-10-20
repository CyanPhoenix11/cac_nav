"""Unit tests for cac_sim.material_model: sand accounting for dig -> container -> rear-gate discharge.

Invariant everywhere: collected == bucket + container + delivered (in / outside the target)
+ spilled, every quantity >= 0, and no event of kind 'conservation' (a recorded violation).
"""
import math
import os
import random

import pytest

from cac_sim import arena_layout
from cac_sim import material_model as mm

P = arena_layout.load_params(os.path.join(os.path.dirname(__file__), '..', 'config', 'arena_params.yaml'))
DIG = (3.30, 0.0, 0.017)        # cut-pose lip (arm_params.yaml: 0.94 m ahead of x = 2.35)
DROP = (4.00, 0.0)              # gate drop point at the discharge pose (berm target centre)
HOLD = 0.473e-3                 # what the bucket holds at the measured curl pose (arm_geometry)
SCOOP = mm.MaterialParams().scoop_fill_m3
STROKE = mm.MaterialParams().pusher_stroke_m


def conserved(m):
    q = (m.collected_m3, m.in_bucket_m3, m.in_container_m3, m.deposited_in_target_m3,
         m.deposited_outside_target_m3, *m.spilled_m3.values())
    return abs(m.conservation_error()) <= 1e-12 and min(q) >= -1e-15 and \
        not any(e.kind == 'conservation' for e in m.events)


def load_container(m, n=1, tag='c'):
    """n scoops, each lifted and poured into the container."""
    for k in range(n):
        assert m.scoop(f'{tag}{k}', (3.30, 0.3 * k, 0.017), True, HOLD).accepted
        m.bucket_update(f'{tag}{k}', HOLD, False, 'excavation')        # lifted: holds it all
        m.bucket_update(f'{tag}{k}', 0.0, True, 'excavation')          # poured over the container


def discharge(m, aid='d', gate_open=True, drop=DROP, upto=STROKE, steps=20):
    m.discharge_start(aid)
    for k in range(steps + 1):
        m.discharge_update(gate_open, upto * k / steps, drop)
    return m.discharge_end()


def test_defaults_match_arena_config():
    p = mm.MaterialParams.from_params(P)
    d = mm.MaterialParams()
    for k in ('scoop_fill_m3', 'container_capacity_m3', 'bulk_density_kg_m3', 'max_cut_height_m', 'dig_cell_m',
              'max_dig_depth_m', 'discharge_efficiency', 'discharge_onset_m', 'pusher_stroke_m', 'arena_half_width',
              'berm_target_xy', 'berm_target_size'):
        assert getattr(p, k) == pytest.approx(getattr(d, k)), k
    assert p.zones_x == d.zones_x


def test_zone_and_target_geometry():
    m = mm.MaterialModel()
    assert [m.zone_of(x, 0) for x in (-3.0, 0.0, 3.0, 4.2, 4.6)] == \
        ['start', 'obstacle', 'excavation', 'construction', 'outside']
    assert m.zone_of(3.0, 2.6) == 'outside'
    assert m.in_berm_target(4.0, 0.0) and m.target_margin(4.0, 0.0) == pytest.approx(0.45)
    assert m.in_berm_target(4.44, 0.6) and not m.in_berm_target(4.46, 0.0) and not m.in_berm_target(4.0, 0.63)


def test_scoop_is_limited_by_the_measured_hold_and_the_design_fill():
    m = mm.MaterialModel()
    ev = m.scoop('a', DIG, True, HOLD)
    assert ev.accepted and ev.volume_m3 == pytest.approx(SCOOP)            # design fill < hold
    m2 = mm.MaterialModel()
    ev = m2.scoop('a', DIG, True, 0.2e-3)                                  # badly curled: holds less
    assert ev.accepted and ev.volume_m3 == pytest.approx(0.2e-3)
    ev = mm.MaterialModel().scoop('a', DIG, True, 0.0)                     # bucket upside down
    assert not ev.accepted and 'holds only' in ev.reason
    assert conserved(m) and conserved(m2)


@pytest.mark.parametrize('lip,why', [
    ((1.80, 0.0, 0.017), 'outside the excavation zone'),     # obstacle zone
    ((-3.5, 0.0, 0.017), 'outside the excavation zone'),     # start zone
    ((3.80, 0.0, 0.017), 'outside the excavation zone'),     # construction zone
    ((3.30, 2.70, 0.017), 'outside the excavation zone'),    # beyond the wall
    ((3.30, 0.0, 0.20), 'above the sand'),                   # bucket in the air
])
def test_scoop_rejected_at_invalid_location(lip, why):
    m = mm.MaterialModel()
    ev = m.scoop('x', lip, True, HOLD)
    assert not ev.accepted and why in ev.reason
    assert m.collected_m3 == 0.0 and conserved(m)


def test_scoop_needs_the_measured_pose_and_is_credited_once():
    m = mm.MaterialModel()
    assert not m.scoop('x', DIG, False, HOLD).accepted
    assert m.scoop('x', DIG, True, HOLD).accepted                 # a rejected id may be retried
    ev = m.scoop('x', DIG, True, 1.0)
    assert not ev.accepted and 'duplicate' in ev.reason
    assert m.collected_m3 == pytest.approx(SCOOP) and conserved(m)


def test_dig_site_is_exhausted():
    m = mm.MaterialModel()
    n = 0
    while True:
        ev = m.scoop(f's{n}', DIG, True, HOLD)
        if not ev.accepted:
            break
        m.bucket_update(f's{n}', 0.0, True, 'excavation')
        n += 1
        assert n < 200
    assert 'exhausted' in ev.reason
    assert m.collected_m3 == pytest.approx(m.site_capacity_m3())
    assert n == math.ceil(m.site_capacity_m3() / SCOOP)
    assert m.scoop('other', (3.30, 0.80, 0.017), True, HOLD).accepted
    assert conserved(m)


def test_lifting_within_the_hold_moves_nothing_and_tilting_spills_in_the_zone():
    m = mm.MaterialModel()
    m.scoop('a', DIG, True, HOLD)
    assert m.bucket_update('a', 0.5e-3, False, 'excavation') == {'transferred': 0.0, 'overflow': 0.0, 'spilled': 0.0}
    moved = m.bucket_update('a', 0.30e-3, False, 'excavation')            # tracking error tipped it
    assert moved['spilled'] == pytest.approx(0.05e-3) and m.in_bucket_m3 == pytest.approx(0.30e-3)
    assert m.spilled_m3 == {'excavation': pytest.approx(0.05e-3)}
    assert m.in_container_m3 == 0.0 and conserved(m)


def test_transfer_only_when_everything_falls_into_the_container():
    m = mm.MaterialModel()
    m.scoop('a', DIG, True, HOLD)
    m.bucket_update('a', 0.30e-3, True, 'excavation')                     # partial pour over the container
    assert m.in_container_m3 == pytest.approx(0.05e-3) and m.in_bucket_m3 == pytest.approx(0.30e-3)
    m.bucket_update('a', 0.02e-3, True, 'excavation')                     # rolled further: most of it
    assert m.in_container_m3 == pytest.approx(0.33e-3) and m.in_bucket_m3 == pytest.approx(0.02e-3)
    m.bucket_update('a', 0.0, False, 'excavation')                        # residue spills while stowing
    assert m.in_bucket_m3 == 0.0 and m.spilled_m3['excavation'] == pytest.approx(0.02e-3)
    assert m.transferred_m3 == pytest.approx(0.33e-3) and conserved(m)
    kinds = [e.kind for e in m.events]
    assert kinds == ['scoop', 'transfer', 'spill']                        # per-tick increments merged


def test_overflow_when_the_container_is_full():
    m = mm.MaterialModel(mm.MaterialParams(container_capacity_m3=0.5e-3))
    load_container(m, 1, 'a')
    m.scoop('b', (3.3, 0.5, 0.017), True, HOLD)
    moved = m.bucket_update('b', 0.0, True, 'excavation')
    assert m.in_container_m3 == pytest.approx(0.5e-3)
    assert moved['overflow'] == pytest.approx(0.2e-3) and m.spilled_m3['robot'] == pytest.approx(0.2e-3)
    assert any(e.kind == 'overflow' for e in m.events) and conserved(m)


def test_discharge_needs_the_gate_measured_open():
    m = mm.MaterialModel()
    load_container(m)
    res = discharge(m, gate_open=False)
    assert res['out'] == 0.0 and m.in_container_m3 == pytest.approx(SCOOP)
    assert any(e.kind == 'blocked' for e in m.events) and conserved(m)


def test_discharge_follows_the_measured_plate_travel():
    m = mm.MaterialModel()
    load_container(m, 2)
    base = m.in_container_m3
    m.discharge_start('d')
    assert m.discharge_update(True, STROKE - 0.16, DROP) == 0.0           # before the onset: nothing leaves
    m.discharge_update(True, STROKE - 0.075, DROP)                         # half way through the onset
    assert m.deposited_in_target_m3 == pytest.approx(base * 0.97 * 0.5)
    m.discharge_update(True, STROKE - 0.10, DROP)                          # measured travel went back: no change
    assert m.deposited_in_target_m3 == pytest.approx(base * 0.97 * 0.5)
    m.discharge_update(True, STROKE, DROP)
    res = m.discharge_end()
    assert res['out'] == pytest.approx(base * 0.97) and res['residue'] == pytest.approx(base * 0.03)
    assert m.in_container_m3 == pytest.approx(base * 0.03) and conserved(m)
    assert [e.kind for e in m.events].count('discharge') == 1             # merged into one event
    ev = [e for e in m.events if e.kind == 'discharge'][0]
    assert ev.detail['in_target'] and ev.lip == pytest.approx(DROP)


def test_stalled_plate_books_only_the_partial_stroke():
    m = mm.MaterialModel()
    load_container(m)
    res = discharge(m, upto=STROKE - 0.12)                    # stalled 0.12 m short
    assert res['out'] == pytest.approx(SCOOP * 0.97 * 0.2)
    assert m.in_container_m3 == pytest.approx(SCOOP - res['out']) and conserved(m)


def test_discharge_location_classification():
    for drop, field in (((4.0, 0.0), 'deposited_in_target_m3'), ((4.0, 1.5), 'deposited_outside_target_m3')):
        m = mm.MaterialModel()
        load_container(m)
        discharge(m, drop=drop)
        assert getattr(m, field) == pytest.approx(SCOOP * 0.97) and conserved(m)
    m = mm.MaterialModel()
    load_container(m)
    discharge(m, drop=(3.2, 0.0))                             # still over the excavation zone
    assert m.spilled_m3['excavation'] == pytest.approx(SCOOP * 0.97)
    assert m.deposited_in_target_m3 == m.deposited_outside_target_m3 == 0.0 and conserved(m)


def test_arriving_or_posing_books_nothing():
    """No method credits material without the measured conditions: a fresh model with a
    discharge opened and the plate never moved delivers nothing; without discharge_start
    plate travel is ignored."""
    m = mm.MaterialModel()
    load_container(m)
    assert m.discharge_update(True, STROKE, DROP) == 0.0          # no discharge opened
    m.discharge_start('d')
    assert m.discharge_end()['out'] == 0.0
    assert m.deposited_in_target_m3 == 0.0 and conserved(m)


def test_repeated_cycles_with_residue_carry_over():
    m = mm.MaterialModel()
    for c in range(4):
        load_container(m, 2, f'c{c}-')
        discharge(m, f'c{c}')
        assert conserved(m)
    s = m.summary()
    assert s['scoops_ok'] == 8 and s['discharges'] == 4 and s['conservation_ok']
    assert m.deposited_in_target_m3 + m.in_container_m3 == pytest.approx(8 * SCOOP)
    assert m.in_container_m3 < 2 * SCOOP * 0.04                    # the residue does not pile up


def test_randomized_event_sequences_conserve_material():
    rng = random.Random(3)
    for trial in range(200):
        m = mm.MaterialModel(mm.MaterialParams(container_capacity_m3=rng.choice([0.4e-3, 1e-3, 27.5e-3])))
        for k in range(rng.randint(1, 40)):
            r = rng.random()
            if r < 0.3:
                m.scoop(f's{trial}-{k}', (rng.uniform(1.8, 3.7), rng.uniform(-2.6, 2.6), rng.uniform(0, 0.1)),
                        rng.random() < 0.9, rng.uniform(0, 0.6e-3))
            elif r < 0.6:
                m.bucket_update(f'b{k}', rng.uniform(0, 0.6e-3), rng.random() < 0.5,
                                rng.choice(['excavation', 'obstacle', 'construction']))
            elif r < 0.7:
                m.discharge_start(f'd{k}')
            elif r < 0.9:
                m.discharge_update(rng.random() < 0.8, rng.uniform(0, STROKE), (rng.uniform(3, 4.6), rng.uniform(-1, 1)))
            else:
                m.discharge_end()
            assert conserved(m), (trial, k, m.summary())


def test_reset_clears_everything():
    m = mm.MaterialModel()
    load_container(m)
    discharge(m)
    m.reset()
    assert (m.collected_m3, m.in_bucket_m3, m.in_container_m3, m.deposited_in_target_m3, m.events,
            m.spilled_m3) == (0.0, 0.0, 0.0, 0.0, [], {})
    assert m.scoop('c0', DIG, True, HOLD).accepted          # ids are forgotten too


def test_summary_reports_every_compartment():
    m = mm.MaterialModel()
    load_container(m, 2)
    m.scoop('x', (3.3, -0.5, 0.017), True, HOLD)
    m.bucket_update('x', 0.1e-3, False, 'excavation')
    discharge(m)
    s = m.summary()
    total = (s['in_bucket_l'] + s['in_container_l'] + s['deposited_in_target_l'] + s['deposited_outside_target_l']
             + s['spilled_total_l'])
    assert s['collected_l'] == pytest.approx(total, abs=1e-3) and s['conservation_ok']
    assert 'SIMULATED' in s['note']


def test_bcp_mass_formula():
    # rulebook: volume within target (cm^3) / (run minutes * robot kg)
    assert math.isclose(mm.bcp_mass(1000.0, 10.0, 50.0), 2.0)
    with pytest.raises(ValueError):
        mm.bcp_mass(1000.0, 0.0, 50.0)


def test_pile_shape_volume_grows_monotonically():
    prev = (0.0, 0.0)
    for v in (1e-4, 1e-3, 5e-3, 2e-2):
        r, h = mm.pile_shape(v)
        assert math.isclose(math.pi * r * r * h / 3.0, v, rel_tol=1e-6)
        assert r > prev[0] and h > prev[1]
        prev = (r, h)
    assert mm.pile_shape(0.0) == (0.0, 0.0)
