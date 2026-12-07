"""mission_state_machine: the dig -> container -> rear-gate workflow, driven with stubbed
measurements (no Gazebo).

The handlers are called directly. What the arm/gate/plate MEASURE is scripted:
  node.bucket = [holding capacity m^3, releases into the container, lip in base_footprint]
              = what arm_geometry would report at the measured arm pose;
  node._joint_pos['gate_joint' / 'pusher_joint'] follow their commands (sim_mech) unless a
              test holds them (stuck gate, stalled plate).
Arm motions complete instantly (_arm_start stubbed) except in the streaming tests, which
run the real in-step streamer against a simulated joint follower.
"""
import math
from types import SimpleNamespace

import pytest
import rclpy
from rclpy.parameter import Parameter

from cac_sim.mission_state_machine import MissionStateMachine, State

DIG_LIP = ((3.29, 0.0, 0.017), (0.94, 0.0, 0.017))      # cut-pose lip (map, base_footprint)
HOLD_CURL = 0.473e-3        # bucket holding capacity at the measured curl pose (arm_geometry)
HOLD_LIFT = 0.567e-3        # at the approach pose / along the lift
SCOOP = 0.35e-3
EXC_POSE = (2.35, 0.0, 0.0)
DIS_POSE = (3.50, 0.0, math.pi)


class _Pub:
    def __init__(self):
        self.msgs = []

    def publish(self, m):
        self.msgs.append(m)


@pytest.fixture
def node():
    rclpy.init()
    n = MissionStateMachine()
    n.set_parameters([Parameter('autonomy', value=False), Parameter('mission.num_cycles', value=5),
                      Parameter('mission.time_budget_sec', value=600.0),
                      Parameter('mission.return_reserve_sec', value=150.0),
                      Parameter('mission.first_cycle_estimate_sec', value=90.0),
                      Parameter('mission.scoops_per_trip', value=1)])
    n._max_cycles = 5
    n._t = 100.0
    n._mission_elapsed = lambda: n._t
    n._now = 1000.0
    n._now_s = lambda: n._now
    n._legs = []
    n._start_leg = lambda state, reverse_first=False: n._legs.append((state, reverse_first))
    n._run_leg = lambda on_success: on_success()
    n._leg = {'cand': 0}
    n._cmd_vel_pub = _Pub()
    n._arm_pubs = {j: _Pub() for j in n._arm_pubs}
    n._mech_pubs = {j: _Pub() for j in n._mech_pubs}
    n._joint_pos = {'boom_joint': 0.0, 'stick_joint': 0.0, 'bucket_joint': 0.0, 'gate_joint': 0.0,
                    'pusher_joint': 0.0}
    n.pose = EXC_POSE
    n._pose = lambda: n.pose
    n.bucket = [0.0, False, (0.58, 0.0, 0.52)]
    n._bucket_state = lambda: tuple(n.bucket)
    n._lip = lambda frame: DIG_LIP[0] if frame == 'map' else DIG_LIP[1]
    n.arm_calls = []

    def arm_start(poses, tag=''):
        n.arm_calls.append(tag)
        # (the node has no arm_params.yaml here: report every waypoint of the real sequence reached)
        n._arm = {'status': 'done', 'absent': False, 'reached': 99, 'tag': tag, 'max_err': 0.0}
    n._arm_start = arm_start
    yield n
    n.destroy_node()
    rclpy.shutdown()


def sim_mech(node, gate_stuck=False, plate_max=None):
    """Gate and plate reach their commanded positions (unless held)."""
    if not gate_stuck and 'gate_joint' in node._mech_set:
        node._joint_pos['gate_joint'] = node._mech_set['gate_joint']
    if 'pusher_joint' in node._mech_set:
        p = node._mech_set['pusher_joint']
        node._joint_pos['pusher_joint'] = p if plate_max is None else min(p, plate_max)


def arrive_excavation(node):
    node.pose = EXC_POSE
    node._handle_travel_to_excavation()
    assert node._state == State.POSITION_ARM


def dig_and_transfer(node, hold_curl=HOLD_CURL, lift_hold=HOLD_LIFT, pour_into=True, pour_hold=0.0):
    """POSITION_ARM -> ... -> STOW_ARM done, with the scripted measured bucket states."""
    node._handle_position_arm()
    assert node._state == State.EXCAVATE
    node.bucket = [hold_curl, False, (0.98, 0.0, 0.07)]
    node._material_tick()
    node._handle_excavate()
    if node._state != State.VERIFY_BUCKET_PAYLOAD:
        return
    node.bucket = [lift_hold, False, (1.02, 0.0, 0.43)]
    node._material_tick()
    node._handle_verify_bucket_payload()
    if node._state != State.MOVE_TO_TRANSFER:
        return
    node._material_tick()
    node._handle_move_to_transfer()
    assert node._state == State.RELEASE_TO_CONTAINER
    node.bucket = [pour_hold, pour_into, (0.11, 0.0, 1.2)]
    node._material_tick()
    node._handle_release_to_container()              # starts the pour hold
    node._now += 2.0
    node._material_tick()
    node._handle_release_to_container()              # -> VERIFY_TRANSFER -> STOW_ARM
    assert node._state == State.STOW_ARM
    node.bucket = [0.0, False, (0.58, 0.0, 0.52)]    # stowed: holds nothing
    node._material_tick()
    node._handle_stow_arm()


def discharge(node, gate_stuck=False, plate_max=None, pose=DIS_POSE):
    node.pose = pose
    node._handle_travel_to_construction()
    assert node._state == State.POSITION_FOR_DISCHARGE
    node._handle_position_for_discharge()
    for _ in range(2000):
        if node._state != State.DISCHARGE:
            break
        node._now += 0.1
        node._handle_discharge()
        sim_mech(node, gate_stuck, plate_max)


def full_cycle(node):
    arrive_excavation(node)
    dig_and_transfer(node)
    assert node._legs[-1] == (State.TRAVEL_TO_CONSTRUCTION, True)
    discharge(node)


def conserved(node):
    m = node._material
    return abs(m.conservation_error()) < 1e-12 and node._run_summary()['material']['conservation_ok']


# ------------------------------------------------------------------ happy path

def test_one_full_cycle_moves_sand_through_every_compartment(node):
    arrive_excavation(node)
    dig_and_transfer(node)
    m = node._material
    assert m.in_bucket_m3 == 0.0 and m.in_container_m3 == pytest.approx(SCOOP)    # transferred, verified
    assert node.arm_calls == ['dig', 'verify', 'transfer', 'pour', 'stow']
    assert node._legs[-1] == (State.TRAVEL_TO_CONSTRUCTION, True)                  # turn + back up first
    assert m.deposited_in_target_m3 == 0.0                                         # nothing delivered yet
    node._t = 160.0
    discharge(node)
    c = node._cycles[0]
    assert c['ok'] and c['in_target'] and c['delivered_in_target_l'] == pytest.approx(SCOOP * 0.97 * 1e3)
    assert m.in_container_m3 == pytest.approx(SCOOP * 0.03)                        # residue stays on board
    assert node._joint_pos['gate_joint'] == 0.0 and node._joint_pos['pusher_joint'] == 0.0   # closed, home
    assert node._legs[-1] == (State.TRAVEL_TO_EXCAVATION, True)                    # another cycle
    s = node._run_summary()
    assert s['cycles_ok'] == 1 and s['material']['discharges'] == 1 and s['bcp_mass_estimate'] > 0
    assert conserved(node)
    assert [h[1] for h in node._history if h[0] in ('transfer', 'discharge')] == \
        ['payload_verified', 'verified', 'positioned', 'delivered']


def test_discharge_order_and_interlocks(node):
    """Gate opened (measured) before the plate moves; plate home (measured) before the
    gate closes."""
    arrive_excavation(node)
    dig_and_transfer(node)
    node.pose = DIS_POSE
    node._handle_travel_to_construction()
    node._handle_position_for_discharge()
    log = []
    for _ in range(2000):
        if node._state != State.DISCHARGE:
            break
        node._now += 0.1
        node._handle_discharge()
        sim_mech(node)
        log.append((node._dis['phase'], node._joint_pos['gate_joint'], node._joint_pos['pusher_joint']))
    gate_open_min = node.get_parameter('container.gate_open_min').value
    for phase, gate, plate in log:
        if plate > 0.0:
            assert gate >= gate_open_min or phase in ('retract', 'close'), (phase, gate, plate)
        if phase == 'close' and gate < gate_open_min:
            assert plate <= 0.01
    phases = [p for k, (p, _, _) in enumerate(log) if k == 0 or log[k - 1][0] != p]
    assert phases == ['open', 'push', 'retract', 'close']


def test_two_scoops_per_trip(node):
    node.set_parameters([Parameter('mission.scoops_per_trip', value=2)])
    arrive_excavation(node)
    dig_and_transfer(node)
    assert node._state == State.POSITION_ARM                     # dig again before driving off
    assert any(h[1] == 'another_scoop' for h in node._history)
    dig_and_transfer(node)
    assert node._legs[-1] == (State.TRAVEL_TO_CONSTRUCTION, True)
    assert node._material.in_container_m3 == pytest.approx(2 * SCOOP)
    discharge(node)
    assert node._cycles[0]['delivered_in_target_l'] == pytest.approx(2 * SCOOP * 0.97 * 1e3)
    assert conserved(node)


def test_cycles_stop_at_the_time_budget(node):
    node._max_cycles = 10
    for k in range(10):
        node._t += 30.0                 # drive back + re-approach
        full_cycle(node)
        node._t += 70.0
        if node._legs[-1][0] == State.RETURN:
            break
    s = node._run_summary()
    assert node._legs[-1][0] == State.RETURN
    assert s['cycles_ok'] == len(node._cycles) >= 2
    assert node._t + 150.0 <= 600.0 + 70.0
    assert any(h[0] == 'cycle' and h[1] == 'stop' and 'budget' in h[2] for h in node._history)
    assert conserved(node)


# ---------------------------------------------------- no credit without evidence

def test_pour_pose_not_over_the_container_books_a_spill_not_a_transfer(node):
    arrive_excavation(node)
    dig_and_transfer(node, pour_into=False)
    m = node._material
    assert m.in_container_m3 == 0.0 and m.spilled_m3['excavation'] == pytest.approx(SCOOP)
    assert any('no sand reached the container' in f[2] for f in node._failed_actions)
    assert node._state == State.POSITION_ARM and node._cycle['dig_attempts'] == 2   # counted as a failed pass
    dig_and_transfer(node, pour_into=False)
    assert m.spilled_m3['excavation'] == pytest.approx(2 * SCOOP)
    assert node._legs[-1] == (State.RETURN, False)               # nothing on board: cycle failed
    assert not node._cycles[0]['ok'] and conserved(node)


def test_partial_transfer_residue_spills_while_stowing(node):
    arrive_excavation(node)
    dig_and_transfer(node, pour_hold=0.1e-3)                     # bucket still holds 0.1 L at the pour
    m = node._material
    assert m.in_container_m3 == pytest.approx(SCOOP - 0.1e-3)
    assert m.spilled_m3['excavation'] == pytest.approx(0.1e-3)   # fell out on the way to stow
    assert any(h[:2] == ['transfer', 'partial'] for h in node._history)
    assert node._legs[-1] == (State.TRAVEL_TO_CONSTRUCTION, True) and conserved(node)


def test_empty_dig_retracts_and_digs_again_then_fails_the_cycle(node):
    arrive_excavation(node)
    dig_and_transfer(node, hold_curl=0.0)                       # bucket cannot hold anything at the curl
    assert node._state == State.STOW_ARM and node._stow_next == 'redig'
    assert node.arm_calls[-1] == 'stow'                          # out of the sand before anything moves
    node._handle_stow_arm()
    assert node._state == State.POSITION_ARM and node._cycle['dig_attempts'] == 2
    dig_and_transfer(node, hold_curl=0.0)
    node._handle_stow_arm()
    assert node._legs[-1] == (State.RETURN, False)
    assert node._material.collected_m3 == 0.0 and len(node._failed_actions) == 2
    assert not node._cycles[0]['ok']


def test_spill_during_the_lift_fails_payload_verification(node):
    arrive_excavation(node)
    dig_and_transfer(node, lift_hold=0.05e-3)                    # tipped while lifting: 0.05 L left
    assert node._state == State.STOW_ARM and node._stow_next == 'redig'
    m = node._material
    assert m.spilled_m3['excavation'] == pytest.approx(SCOOP - 0.05e-3)
    assert m.in_container_m3 == 0.0 and conserved(node)


def test_missing_tf_at_the_cut_pose_is_not_credited(node):
    arrive_excavation(node)
    node._lip = lambda frame: None
    node._handle_position_arm()
    node.bucket = [HOLD_CURL, False, (0.98, 0.0, 0.07)]
    node._handle_excavate()
    assert node._material.collected_m3 == 0.0
    assert 'TF' in node._failed_actions[-1][2]


def test_arriving_at_the_berm_delivers_nothing_without_a_discharge(node):
    arrive_excavation(node)
    dig_and_transfer(node)
    node.pose = DIS_POSE
    node._handle_travel_to_construction()
    assert node._material.deposited_in_target_m3 == 0.0
    assert node._material.in_container_m3 == pytest.approx(SCOOP)


def test_drop_point_off_target_is_corrected_restaged_then_cycling_stops(node):
    arrive_excavation(node)
    dig_and_transfer(node)
    node.pose = (3.50, 1.2, math.pi)              # drop point (4.0, 1.2): beside the target
    node._handle_travel_to_construction()
    node._handle_position_for_discharge()         # no straight drive fixes a sideways error -> re-stage
    assert node._legs[-1] == (State.TRAVEL_TO_CONSTRUCTION, False)
    node._handle_travel_to_construction()
    node._handle_position_for_discharge()
    assert node._legs[-1] == (State.RETURN, False)
    assert node._material.in_container_m3 == pytest.approx(SCOOP)      # load kept, nothing booked
    assert 'not positioned for discharge' in node._cycles[0]['result']


def test_drop_point_short_of_target_is_corrected_by_a_straight_drive(node):
    arrive_excavation(node)
    dig_and_transfer(node)
    res, w, h = 0.05, 200, 120
    info = SimpleNamespace(resolution=res, width=w, height=h,
                           origin=SimpleNamespace(position=SimpleNamespace(x=-0.5, y=-3.0)))
    node._costmap = SimpleNamespace(info=info, data=[0] * (w * h))
    node.pose = (3.10, 0.0, math.pi)              # drop (3.60, 0): 5 cm inside the target edge
    node._handle_travel_to_construction()
    node._handle_position_for_discharge()
    assert node._pos['move'] is not None and node._pos['move']['dist'] == pytest.approx(-0.40)
    node._drive_straight_step = lambda r: True
    node.pose = DIS_POSE
    node._handle_position_for_discharge()
    assert node._state == State.DISCHARGE


def test_gate_that_does_not_open_discharges_nothing(node):
    arrive_excavation(node)
    dig_and_transfer(node)
    discharge(node, gate_stuck=True)
    c, m = node._cycles[0], node._material
    assert m.deposited_in_target_m3 == 0.0 and m.in_container_m3 == pytest.approx(SCOOP)
    assert not c['ok'] and 'gate did not open' in c['result']
    assert node._joint_pos['pusher_joint'] == 0.0                # the plate never moved
    assert node._legs[-1] == (State.RETURN, False) and conserved(node)


def test_stalled_plate_books_only_the_partial_stroke(node):
    arrive_excavation(node)
    dig_and_transfer(node)
    discharge(node, plate_max=0.56)                              # stalls 9 cm short of the 0.65 m stroke
    c, m = node._cycles[0], node._material
    assert m.deposited_in_target_m3 == pytest.approx(SCOOP * 0.97 * (0.56 - 0.50) / 0.15, rel=0.02)
    assert not c['ok'] and 'stalled' in c['result']
    assert node._joint_pos['gate_joint'] == 0.0 and node._joint_pos['pusher_joint'] == 0.0
    assert conserved(node)


def test_plate_that_will_not_return_home_aborts_with_the_gate_open(node):
    arrive_excavation(node)
    dig_and_transfer(node)
    node.pose = DIS_POSE
    node._handle_travel_to_construction()
    node._handle_position_for_discharge()
    for _ in range(3000):
        if node._state != State.DISCHARGE:
            break
        node._now += 0.1
        node._handle_discharge()
        sim_mech(node)
        if node._dis['phase'] in ('retract', 'close'):
            node._joint_pos['pusher_joint'] = 0.4                # jammed out
    assert node._state == State.FAILED and 'plate did not return home' in node._fail_reason
    assert node._mech_set['gate_joint'] > 1.0                    # never closed onto the plate


def test_arm_fault_holds_everything_and_fails(node):
    arrive_excavation(node)
    node._handle_position_arm()
    node._arm = {'status': 'error:arm tracking error 0.2 rad', 'reached': 1, 'absent': False}
    node._handle_excavate()
    assert node._state == State.FAILED and 'tracking' in node._fail_reason
    assert all(p.msgs for p in node._arm_pubs.values())         # held at the measured position


def test_geometry_monitor_stops_a_colliding_motion(node):
    node._set_state(State.MOVE_TO_TRANSFER)
    node._arm = {'status': 'running', 'reached': 0, 'absent': False}
    node._joint_pos.update({'boom_joint': 1.3, 'stick_joint': 0.05, 'bucket_joint': 0.0})   # bucket in the chassis
    node._tick()
    assert node._state == State.FAILED and 'geometry monitor' in node._fail_reason


def test_leg_waits_for_a_closed_gate_and_the_plate_home(node):
    from cac_sim.mission_state_machine import MissionStateMachine as M
    node._start_leg = lambda state, reverse_first=False: M._start_leg(node, state, reverse_first)
    node._run_leg = lambda on_success: M._run_leg(node, on_success)
    node._joint_pos.update({'gate_joint': 1.3, 'pusher_joint': 0.3})
    node._start_leg(State.TRAVEL_TO_EXCAVATION)
    node._run_leg(lambda: None)
    assert node._leg['phase'] == 'stow'                          # not driving yet
    assert node._mech_set['pusher_joint'] == 0.0 and 'gate_joint' not in node._mech_set   # plate first
    sim_mech(node)
    node._run_leg(lambda: None)
    assert node._mech_set['gate_joint'] == 0.0
    sim_mech(node)
    node._run_leg(lambda: None)
    assert node._leg['phase'] != 'stow'


# ------------------------------------------------------------- arm streaming

def _stream(node, follow=1.0, lag=0.0, steps=4000, dt=0.05):
    """Run the real streamer; the joints move `follow` of the way to the setpoint each step,
    minus a constant `lag` (rad) on every joint."""
    from cac_sim.mission_state_machine import MissionStateMachine as M
    node._arm_start = lambda poses, tag='': M._arm_start(node, poses, tag)
    trace = []
    for _ in range(steps):
        node._now += dt
        M._arm_stream_tick(node, dt)
        a = node._arm
        if a['status'] != 'running':
            break
        for j, s in zip(node._arm_pubs, a['set']):
            q = node._joint_pos[j]
            node._joint_pos[j] = q + follow * (s - q) - math.copysign(min(lag, abs(s - q)), s - q)
        trace.append((a['set'], tuple(node._joint_pos[j] for j in node._arm_pubs)))
    return trace


def test_streamed_motion_moves_joints_in_step_and_reaches_every_waypoint(node):
    from cac_sim.mission_state_machine import MissionStateMachine as M
    M._arm_start(node, [(0.30, -1.00, 2.10), (0.85, -1.25, 3.10)], 'test')
    trace = _stream(node)
    assert node._arm['status'] == 'done' and node._arm['reached'] == 2
    for (sp, _), (sp2, _) in zip(trace, trace[1:]):
        d = [b - a for a, b in zip(sp, sp2)]
        assert max(abs(v) for v in d) <= 0.5 * 0.05 + 1e-9          # stream_speed x dt on the furthest joint
    # in step: on the first segment every joint is at the same fraction of its move
    for sp, _ in trace[:20]:
        fr = [s / t for s, t in zip(sp, (0.30, -1.00, 2.10)) if t]
        assert max(fr) - min(fr) < 1e-9


def test_stream_waits_for_a_lagging_joint(node):
    from cac_sim.mission_state_machine import MissionStateMachine as M
    M._arm_start(node, [(0.30, -1.00, 2.10)], 'test')
    trace = _stream(node, follow=0.2)                             # slow actuators
    assert node._arm['status'] == 'done'
    assert max(max(abs(a - b) for a, b in zip(sp, q)) for sp, q in trace) <= 0.03 + 0.025 + 1e-9
    assert node._arm['lag_sec'] > 0


def test_stream_aborts_when_a_joint_cannot_follow(node):
    from cac_sim.mission_state_machine import MissionStateMachine as M
    M._arm_start(node, [(0.30, -1.00, 2.10)], 'test')
    _stream(node, follow=0.0, steps=50)                           # joints frozen
    st = node._arm['status']
    # a frozen arm never lags beyond the tolerance (the stream waits), so the budget ends it
    node._now += 1000.0
    M._arm_stream_tick(node, 0.05)
    assert st == 'running' and node._arm['status'].startswith('error') and 'budget' in node._arm['status']
    node._joint_pos['boom_joint'] = 0.5                           # a joint jumps away from its setpoint
    M._arm_start(node, [(0.30, -1.00, 2.10)], 'test2')
    node._joint_pos['boom_joint'] = 1.0
    M._arm_stream_tick(node, 0.05)
    assert 'tracking error' in node._arm['status']


# ----------------------------------------------- legs and cycles (unchanged logic)

def test_dig_repositions_when_the_lip_would_leave_the_zone(node):
    res, w, h = 0.05, 200, 120
    info = SimpleNamespace(resolution=res, width=w, height=h,
                           origin=SimpleNamespace(position=SimpleNamespace(x=-0.5, y=-3.0)))
    node._costmap = SimpleNamespace(info=info, data=[0] * (w * h))
    node.pose = (2.56, 0.04, math.radians(2))                 # seed 10, E1: lip would land at x = 3.50
    node._handle_travel_to_excavation()
    assert node._dig_move is not None and node._dig_move['dist'] < -0.15
    assert any(hh[1] == 'reposition' for hh in node._history)
    node._drive_straight_step = lambda r: True                  # drive finished
    node._handle_position_arm()
    assert node._dig_move is None and node._state == State.EXCAVATE and node.arm_calls == ['dig']


def _fail_leg(node, name):
    """Run the real leg logic once with Nav2's last allowed attempt aborted (PATIENCE_EXCEEDED)."""
    from action_msgs.msg import GoalStatus
    from cac_sim.mission_state_machine import MissionStateMachine as M
    node._leg = {'name': name, 'candidates': [(2.35, 0.0, 0.0)], 'cand': 0, 'attempt': 3, 'phase': 'navigating',
                 'sent_at': node._now_s(), 'next_block_check': node._now_s() + 100.0, 'blocked_checks': 0,
                 'final_turn_done': True}
    node.pose = (1.0, 0.0, 0.0)
    node._nav_result = (GoalStatus.STATUS_ABORTED, 104)
    M._run_leg(node, lambda: None)


def test_later_cycle_leg_failure_returns_instead_of_failing(node):
    full_cycle(node)
    assert node._cycles[0]['ok']
    _fail_leg(node, 'excavation')                       # cycle 2 never reaches the excavation zone
    assert node._state != State.FAILED
    assert node._legs[-1] == (State.RETURN, False)
    assert node._run_summary()['cycles_ok'] == 1        # the delivered cycle still counts
    assert any(h[:2] == ['cycle', 'failed'] for h in node._history)
    assert node._failed_actions and 'PATIENCE_EXCEEDED' in node._failed_actions[-1][2]


def test_first_excavation_leg_failure_still_fails_the_mission(node):
    _fail_leg(node, 'excavation')
    assert node._state == State.FAILED


def test_scan_stop_turns_both_ways_and_resumes_without_using_an_attempt(node):
    from cac_sim.mission_state_machine import MissionStateMachine as M
    res, w, h = 0.05, 200, 120
    info = SimpleNamespace(resolution=res, width=w, height=h,
                           origin=SimpleNamespace(position=SimpleNamespace(x=-5.0, y=-3.0)))
    node._costmap = SimpleNamespace(info=info, data=[0] * (w * h))
    yaw = [0.0]
    node._pose = lambda: (-0.5, 0.0, yaw[0])
    node._leg = {'name': 'excavation', 'candidates': [(2.35, 0.0, 0.0)], 'cand': 0, 'attempt': 1,
                 'phase': 'navigating', 'sent_at': node._now_s(), 'next_block_check': node._now_s() + 100.0,
                 'blocked_checks': 0, 'final_turn_done': True}
    node._nav_result = None
    M._run_leg(node, lambda: None)
    assert node._leg['phase'] == 'scan'
    visited = []
    for _ in range(200):                                 # simulate the turns: jump to each target heading
        sc = node._leg.get('scan')
        if node._leg['phase'] != 'scan':
            break
        if sc['k'] < len(sc['heads']):
            yaw[0] = sc['heads'][sc['k']]
            if not visited or abs(visited[-1] - yaw[0]) > 1e-6:
                visited.append(yaw[0])
            sc['hold_since'] = (sc['hold_since'] or 0.0) - 10.0 if sc['hold_since'] is not None else None
        node._scan_step(node._leg)
    assert node._leg['phase'] == 'send' and node._leg['attempt'] == 0       # next send makes it attempt 1 again
    assert [round(math.degrees(v)) for v in visited] == [-50, 50, 0]
    node._leg['phase'] = 'navigating'
    assert not node._start_scan(node._leg)               # same place: no second scan


def test_direct_drives_between_the_excavation_and_discharge_poses(node):
    """Excavation -> discharge pose: turn to face away, then back up 1.15 m. Discharge ->
    excavation: drive forward 1.15 m (the leg's final turn sets the heading)."""
    res, w, h = 0.05, 200, 120
    info = SimpleNamespace(resolution=res, width=w, height=h,
                           origin=SimpleNamespace(position=SimpleNamespace(x=-0.5, y=-3.0)))
    node._costmap = SimpleNamespace(info=info, data=[0] * (w * h))
    leg = {'name': 'construction', 'candidates': [DIS_POSE], 'cand': 0}
    node.pose = EXC_POSE
    node._start_reverse(leg)                       # forward to the discharge position, then turn
    assert leg['phase'] == 'reverse' and leg['reverse']['dist'] == pytest.approx(1.15)
    leg = {'name': 'excavation', 'candidates': [EXC_POSE], 'cand': 0}
    node.pose = DIS_POSE
    node._start_reverse(leg)
    assert leg['phase'] == 'reverse' and leg['reverse']['dist'] == pytest.approx(1.15)
    # an obstacle between the two poses blocks both the forward and the back-up sweep: Nav2 does it
    node._costmap.data = [0] * (w * h)
    for i in range(int((3.0 + 0.5) / res), int((3.2 + 0.5) / res)):
        for j in range(int((-0.2 + 3.0) / res), int((0.2 + 3.0) / res)):
            node._costmap.data[j * w + i] = 100
    leg = {'name': 'construction', 'candidates': [DIS_POSE], 'cand': 0}
    node.pose = (2.35, 0.0, 0.0)
    node._goal_blocked = lambda goal: False
    node._start_reverse(leg)
    assert leg['phase'] == 'send' and node._history[-1][1] == 'direct_drive_skipped'


class _Nav:
    """navigate_to_pose client stub: records the goals sent."""
    def __init__(self):
        self.goals = []

    def wait_for_server(self, timeout_sec=None):
        return True

    def send_goal_async(self, goal):
        self.goals.append(goal)
        return SimpleNamespace(add_done_callback=lambda cb: None)


def _leg_world(node, lethal=()):
    """Free costmap (map x -0.5..9.5, y -3..3) with lethal boxes [(x0, x1, y0, y1)], Nav2 active."""
    res, w, h = 0.05, 200, 120
    info = SimpleNamespace(resolution=res, width=w, height=h,
                           origin=SimpleNamespace(position=SimpleNamespace(x=-0.5, y=-3.0)))
    data = [0] * (w * h)
    for x0, x1, y0, y1 in lethal:
        for i in range(int((x0 + 0.5) / res), int((x1 + 0.5) / res)):
            for j in range(int((y0 + 3.0) / res), int((y1 + 3.0) / res)):
                data[j * w + i] = 100
    node._costmap = SimpleNamespace(info=info, data=data)
    node._nav_client = _Nav()
    node._nav2_ready = lambda: True


def _drive_leg(node, state, start, turn=True, until=None, steps=600, dt=0.1):
    """Real leg logic from _start_leg(reverse_first=True): each tick runs _run_leg and then
    moves the pose by the velocity the node published (turns stop if turn=False).
    Returns (phases entered in order, leg succeeded)."""
    from cac_sim.mission_state_machine import MissionStateMachine as M
    node.pose = start
    M._start_leg(node, state, reverse_first=True)
    phases, ok = [node._leg['phase']], []
    for _ in range(steps):
        n_msgs = len(node._cmd_vel_pub.msgs)
        M._run_leg(node, lambda: ok.append(True))
        if node._leg['phase'] != phases[-1]:
            phases.append(node._leg['phase'])
        if ok or (until and until(node)):
            break
        tw = node._cmd_vel_pub.msgs[-1] if len(node._cmd_vel_pub.msgs) > n_msgs else None
        x, y, yaw = node.pose
        if tw is not None:
            v, wz = tw.linear.x, (tw.angular.z if turn else 0.0)
            node.pose = (x + v * dt * math.cos(yaw), y + v * dt * math.sin(yaw), yaw + wz * dt)
        node._now += dt
    return phases, bool(ok)


@pytest.mark.parametrize('state,start,goal', [(State.TRAVEL_TO_CONSTRUCTION, EXC_POSE, DIS_POSE),
                                              (State.TRAVEL_TO_EXCAVATION, DIS_POSE, EXC_POSE)])
def test_forward_drive_then_final_turn_completes_the_leg_without_nav2(node, state, start, goal):
    """Excavation <-> discharge pose: drive forward 1.15 m, turn in place 180 deg, and the
    normal arrival + zone check accepts the leg -- no Nav2 goal sent (and none to cancel)."""
    _leg_world(node)
    phases, ok = _drive_leg(node, state, start)
    assert ok, phases
    assert phases == ['stow', 'reverse', 'final_turn', 'navigating']
    assert node._nav_client.goals == []
    assert node._leg['attempt'] == 0                   # a direct drive is not a Nav2 attempt
    assert node.pose[0] == pytest.approx(goal[0], abs=0.03)
    assert abs(math.remainder(node.pose[2] - goal[2], 2 * math.pi)) < math.radians(3.5)
    steps = [h[1] for h in node._history if h[0] == node._leg['name']]
    assert steps == ['forward', 'final_turn', 'arrived']


def test_direct_drive_then_turn_not_clear_goes_to_nav2(node):
    """A boulder beside the discharge pose: the forward drive is clear but the 180 deg turn
    would sweep it, so the leg goes to Nav2 exactly as before (timing fields set by the send)."""
    _leg_world(node, lethal=[(3.45, 3.55, 0.60, 0.70)])
    phases, ok = _drive_leg(node, State.TRAVEL_TO_CONSTRUCTION, EXC_POSE, until=lambda n: n._nav_client.goals)
    assert not ok and phases == ['stow', 'reverse', 'send', 'navigating']
    assert len(node._nav_client.goals) == 1 and node._leg['attempt'] == 1
    assert node._leg['sent_at'] == node._now and not node._leg['final_turn_done']
    assert 'final_turn' not in [h[1] for h in node._history]


def test_direct_drive_then_blocked_goal_goes_to_nav2(node):
    """The goal became blocked during the drive: no turn there; Nav2 (with the alternate-goal
    logic in _send_leg_goal) takes over."""
    _leg_world(node)
    blocked = []
    node._goal_blocked = lambda goal: bool(blocked)

    def until(n):
        if n._leg['phase'] == 'reverse':        # free when the drive started, blocked since
            blocked.append(1)
        return n._nav_client.goals
    phases, ok = _drive_leg(node, State.TRAVEL_TO_CONSTRUCTION, EXC_POSE, until=until)
    assert not ok and phases[-2:] == ['send', 'navigating'] and 'final_turn' not in phases
    assert len(node._nav_client.goals) == 1


def test_back_up_with_heading_already_right_goes_to_nav2(node):
    """Goal straight behind at the same heading: back up; no final turn is needed, so Nav2
    confirms the goal as before."""
    _leg_world(node)
    phases, ok = _drive_leg(node, State.TRAVEL_TO_CONSTRUCTION, (2.35, 0.0, math.pi),
                            until=lambda n: n._nav_client.goals)
    assert phases == ['stow', 'reverse', 'send', 'navigating']
    assert node._history[-1][1:] == ['reverse', '-1.15 m'] and len(node._nav_client.goals) == 1


def test_final_turn_that_does_not_turn_retries_with_nav2_then_succeeds(node):
    """The final turn times out (wheels slip, the pose never turns): the arrival check fails
    and the leg retries through Nav2 -- every navigating-phase field is in place on the way
    (this sequence raised KeyError: 'sent_at' in the faster branch). Nav2 then succeeds."""
    from action_msgs.msg import GoalStatus
    from cac_sim.mission_state_machine import MissionStateMachine as M
    _leg_world(node)
    phases, ok = _drive_leg(node, State.TRAVEL_TO_CONSTRUCTION, EXC_POSE, turn=False,
                            until=lambda n: n._nav_client.goals)
    assert not ok
    assert phases == ['stow', 'reverse', 'final_turn', 'navigating', 'wait_retry', 'send', 'navigating']
    assert [h[1] for h in node._history if h[0] == 'construction'] == ['forward', 'final_turn', 'retry']
    assert node._leg['attempt'] == 1 and len(node._nav_client.goals) == 1
    node.pose = DIS_POSE                       # Nav2 turned the rover and reports success
    node._nav_result = (GoalStatus.STATUS_SUCCEEDED, 0)
    done = []
    M._run_leg(node, lambda: done.append(True))
    assert done and node._history[-1][1] == 'arrived'


def _seed12_crater2(node):
    """Seed 12, cycle 2 (integrated R3 and instrumented run d1, 2026-12-06): crater_2's
    mapped cells end just inside the padded turn-in-place circle of the rover standing at
    the excavation goal, but clear of its footprint. As a lethal box for this node's
    footprint and padding: (x0, x1, y0, y1)."""
    fp, pad = node._fp, node.get_parameter('mission.footprint_padding').value
    x1 = EXC_POSE[0] - math.hypot(fp.front + pad, fp.half_width + pad) + 0.04
    assert x1 < EXC_POSE[0] - (fp.front + pad) - 0.03      # the footprint itself stays clear
    return (x1 - 0.25, x1, -0.15, 0.10)


def test_seed12_turn_refused_after_forward_drive_then_start_occupied_retries(node):
    """R3's sequence: forward drive, final turn refused (crater cells in the sweep), Nav2
    goal, START_OCCUPIED. Each retry is a fresh Nav2 attempt with its timing fields set,
    an escape motion runs between attempts, and the leg ends only through the normal
    arrival check or after the bounded attempts -- a later-cycle failure returns home."""
    from action_msgs.msg import GoalStatus
    from cac_sim import mission_logic as ml
    from cac_sim.mission_state_machine import MissionStateMachine as M
    _leg_world(node, lethal=[_seed12_crater2(node)])
    node._cycles = [{'cycle': 1, 'ok': True}]             # a later cycle: failure returns home
    phases, ok = _drive_leg(node, State.TRAVEL_TO_EXCAVATION, (3.50, -0.08, math.radians(177)),
                            until=lambda n: n._nav_client.goals)
    assert not ok and phases == ['stow', 'reverse', 'send', 'navigating']
    assert [h[1] for h in node._history if h[0] == 'excavation'] == ['forward']   # no final turn
    seen = []
    for attempt in (1, 2, 3):
        leg = node._leg
        assert leg['attempt'] == attempt and leg['phase'] == 'navigating'
        assert leg['sent_at'] == node._now and not leg['final_turn_done'] and leg['blocked_checks'] == 0
        n_goals = len(node._nav_client.goals)
        node._nav_result = (GoalStatus.STATUS_ABORTED, ml.START_OCCUPIED)
        for _ in range(600):
            n_msgs = len(node._cmd_vel_pub.msgs)
            M._run_leg(node, lambda: seen.append('arrived'))
            if seen or node._legs or len(node._nav_client.goals) > n_goals:
                break
            if len(node._cmd_vel_pub.msgs) > n_msgs:          # move by the velocity just published
                tw, (x, y, yaw) = node._cmd_vel_pub.msgs[-1], node.pose
                node.pose = (x + tw.linear.x * 0.1 * math.cos(yaw), y + tw.linear.x * 0.1 * math.sin(yaw),
                             yaw + tw.angular.z * 0.1)
            node._now += 0.1
        if seen or node._legs:
            break
    steps = [h[1] for h in node._history if h[0] == 'excavation']
    assert steps[0] == 'forward' and 'retry' in steps
    assert all(s in ('forward', 'retry', 'escape', 'final_turn', 'arrived', 'fail') for s in steps)
    if seen:      # an escape cleared the turn: the leg still had to pass the arrival + zone check
        assert steps[-1] == 'arrived'
    else:         # three refusals: the attempt bound holds and the later cycle returns home
        assert steps[-1] == 'fail' and node._legs[-1] == (State.RETURN, False)
        assert node._state != State.FAILED


def test_align_then_back_up_then_nav2_confirms(node):
    """Goal straight behind but 17 deg off its heading: turn in place to the goal heading,
    back up, then (heading already right) Nav2 confirms the goal with a fresh attempt."""
    _leg_world(node)
    start = (2.35, 0.0, math.pi + math.radians(17))
    phases, ok = _drive_leg(node, State.TRAVEL_TO_CONSTRUCTION, start, until=lambda n: n._nav_client.goals)
    assert phases == ['stow', 'reverse_align', 'reverse', 'send', 'navigating']
    assert [h[1] for h in node._history if h[0] == 'construction'][:2] == ['align', 'reverse']
    assert len(node._nav_client.goals) == 1 and node._leg['attempt'] == 1
    assert node._leg['sent_at'] == node._now and not node._leg['final_turn_done']
    assert node.pose[0] == pytest.approx(DIS_POSE[0], abs=0.05)


def _run_cycles(node, rot_per_cycle):
    node._max_cycles = 10
    node._rot_since_fix = 13.0                     # after crossing the obstacle zone with scan stops
    for k in range(10):
        node._t += 20.0
        arrive_excavation(node)
        if node._rot_base is None:
            node._rot_base = node._rot_since_fix
        node._rot_since_fix += rot_per_cycle / 2
        dig_and_transfer(node)
        node._t += 10.0
        discharge(node)
        if node._legs[-1][0] == State.RETURN:
            break
        node._rot_since_fix += rot_per_cycle / 2


def test_drift_budget_stops_looping_cycles(node):
    _run_cycles(node, 9.0)                         # Nav2 loops on top of the two half turns
    stop = [h for h in node._history if h[:2] == ['cycle', 'stop']]
    assert stop and 'drift' in stop[-1][2]
    assert len(node._cycles) <= 2


def test_drift_budget_with_two_half_turns_per_cycle(node):
    """Turn-around + back-up + forward + turn: ~2 pi rad per cycle. At 0.0136 m/rad that is
    0.085 m of predicted drift per cycle, so with drift_max 0.15 m the budget allows the
    second cycle and stops before the third (rulebook Full Autonomy needs >= 2)."""
    _run_cycles(node, 2 * math.pi)
    assert len(node._cycles) == 2
    assert any(h[:2] == ['cycle', 'stop'] and 'drift' in h[2] for h in node._history)


def test_marker_fix_resets_the_drift_estimate(node):
    from std_msgs.msg import String
    import json
    node._rot_since_fix = 20.0
    node._on_loc_status(String(data=json.dumps({'initialized': True, 'fixes': 3})))
    assert node._rot_since_fix == 0.0


def test_nav_spot_rotation_limit_escapes_linearly_and_aborts_on_repeat(node):
    """If Nav2 spins in the same spot without translating, cancel it, force a linear escape
    (no turn), and fail the leg if it spins in the same spot a second time."""
    from cac_sim.mission_state_machine import MissionStateMachine as M
    _leg_world(node)
    node.pose = (2.0, 0.0, 0.0)
    M._start_leg(node, State.TRAVEL_TO_EXCAVATION, reverse_first=False)
    # advance stow -> send -> navigating
    for _ in range(3):
        M._run_leg(node, lambda: None)
    assert node._leg['phase'] == 'navigating' and len(node._nav_client.goals) == 1
    # Spin in place at (2.0, 0) in 0.5 rad steps until the first spot-rotation trip fires
    for k in range(1, 20):
        node.pose = (2.0, 0.0, 0.5 * k)
        M._run_leg(node, lambda: None)
        if node._leg['phase'] != 'navigating':
            break
    assert any(h[1] == 'spot_rotation_limit' for h in node._history)
    # Trip 1 must escape linearly (never a turn in place)
    assert node._leg['phase'] == 'escape' and node._leg['escape']['kind'] == 'drive'
    # Suppose the rover still ends up back at (2.0, 0) on retry and spins again -> trip 2 fails the leg
    node._leg['phase'] = 'navigating'
    node._leg['attempt'] = 2
    node._nav_result = None
    for k in range(20, 40):
        node.pose = (2.0, 0.0, 0.5 * k)
        M._run_leg(node, lambda: None)
        if node._state == State.FAILED:
            break
    assert node._state == State.FAILED and 'same spot' in node._fail_reason


def test_escape_only_turns_once_per_spot(node):
    """Repeated START_OCCUPIED in the same spot may turn at most once, then must drive out."""
    from cac_sim.mission_state_machine import MissionStateMachine as M
    # South-edge keep-out band only at y < -2.35; rover nose corner clipped 1 cm inside
    _leg_world(node, lethal=[(-0.5, 9.5, -3.0, -2.35)])
    th = math.radians(20)
    y_pose = -2.35 + 0.37 * math.cos(th) + 0.02 + 0.66 * math.sin(th) - 0.01
    pose = (2.0, y_pose, -th)
    leg = {'name': 'excavation', 'candidates': [EXC_POSE], 'cand': 0}
    M._start_escape(node, leg, pose)
    assert leg['escape']['kind'] == 'turn'
    M._start_escape(node, leg, pose)
    assert leg['escape']['kind'] == 'drive'


def test_scan_skipped_when_spot_already_rotated(node):
    from cac_sim.mission_state_machine import MissionStateMachine as M
    _leg_world(node)
    node.pose = (-0.5, 0.0, 0.0)
    node._spot_tracker.update(-0.5, 0.0, 0.0)
    node._spot_tracker.spot_rot_rad = node.get_parameter('mission.max_scan_spot_rotation_rad').value
    leg = {'name': 'excavation', 'candidates': [EXC_POSE], 'cand': 0}
    assert not M._start_scan(node, leg)


def test_localize_and_survey_stop_after_max_rotation(node):
    from cac_sim.mission_state_machine import MissionStateMachine as M
    node._set_state(State.LOCALIZE)
    node._rot_since_fix = node.get_parameter('localize_max_rot_rad').value
    M._handle_localize(node)
    assert node._state == State.FAILED and 'localize_max_rot_rad' in node._fail_reason

    node._set_state(State.LOCALIZE)
    node.pose = (-3.5, 0.0, 0.0)
    M._start_survey(node, node.pose)
    assert node._state == State.SURVEY
    node._survey['rot'] = node.get_parameter('mission.survey_max_rot_rad').value
    M._handle_survey(node)
    assert node._legs[-1] == (State.TRAVEL_TO_EXCAVATION, False)
