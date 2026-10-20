"""mission_state_machine global guards: stop requests and the run deadline.

Rulebook Construction Protocol 12: end operations immediately on the power-off command.
Mission Conclusion 1: when the timer expires inhibit every autonomous action, except a
sand dump already in progress, which may finish.

No Gazebo: the node's tick is called directly with stubbed publishers, clock and Nav2 handle.
"""
import pytest
import rclpy
from rclpy.parameter import Parameter
from std_srvs.srv import Trigger

from cac_sim.mission_state_machine import MissionStateMachine, State


class _Pub:
    def __init__(self):
        self.msgs = []

    def publish(self, m):
        self.msgs.append(m)


class _Handle:
    def __init__(self):
        self.cancels = 0
        self.accepted = True

    def cancel_goal_async(self):
        self.cancels += 1


@pytest.fixture
def node():
    rclpy.init()
    n = MissionStateMachine()
    n.set_parameters([Parameter('autonomy', value=True), Parameter('mission.time_budget_sec', value=600.0),
                      Parameter('mission.deadline_dump_grace_sec', value=45.0)])
    n._enabled = True
    n._t = 0.0
    n._mission_t0 = 0.0
    n._mission_elapsed = lambda: n._t
    n._cmd_vel_pub = _Pub()
    n._arm_pubs = {j: _Pub() for j in n._arm_pubs}
    n._mech_pubs = {j: _Pub() for j in n._mech_pubs}
    n._joint_pos = {'boom_joint': 0.31, 'stick_joint': -0.98, 'bucket_joint': 2.07,
                    'gate_joint': 0.7, 'pusher_joint': 0.2}
    n.handled = []
    for st in State:                    # record which handlers run; STOPPED keeps its real one
        if st != State.STOPPED:
            setattr(n, f'_handle_{st.name.lower()}', (lambda st: lambda: n.handled.append(st))(st))
    yield n
    n.destroy_node()
    rclpy.shutdown()


def _zero(msgs):
    return msgs and all(m.linear.x == 0.0 and m.angular.z == 0.0 for m in msgs)


def test_stop_during_a_leg_cancels_nav2_zeroes_velocity_and_holds_the_arm(node):
    node._set_state(State.TRAVEL_TO_EXCAVATION)
    h = node._goal_handle = _Handle()
    seq = node._goal_seq
    node._arm_start([[0.0, 0.0, 0.0]], 'test')
    assert node._arm_status() == 'running'
    node._request_stop('test')
    node._tick()
    assert node._state == State.STOPPED
    assert h.cancels == 1 and node._goal_seq == seq + 1
    assert _zero(node._cmd_vel_pub.msgs)
    held = {j: p.msgs[-1].data for j, p in list(node._arm_pubs.items()) + list(node._mech_pubs.items())}
    assert held == node._joint_pos                      # held where measured, not driven anywhere
    assert node._arm_status().startswith('error:held')  # the streamed motion ended
    n = {j: len(p.msgs) for j, p in node._arm_pubs.items()}
    node._arm_stream_tick(0.1)
    assert {j: len(p.msgs) for j, p in node._arm_pubs.items()} == n   # nothing streamed after the stop
    assert State.TRAVEL_TO_EXCAVATION not in node.handled   # the leg handler never ran again


def test_stop_is_idempotent_and_latched(node):
    node._set_state(State.EXCAVATE)
    for _ in range(3):
        node._request_stop('button')
    node._tick()
    first = list(node._history)
    for _ in range(5):
        node._request_stop('again')
        node._tick()
    assert node._state == State.STOPPED and node._stop_requests == 8
    assert node._stop_request == 'button'
    assert [h for h in node._history if h[1] == 'stopped'] == [h for h in first if h[1] == 'stopped']
    assert len([h for h in node._history if h[1] == 'stopped']) == 1


def test_stop_service_acknowledges(node):
    node._set_state(State.SURVEY)
    resp = node._on_stop_service(Trigger.Request(), Trigger.Response())
    assert resp.success and 'latched' in resp.message
    node._tick()
    assert node._state == State.STOPPED


def test_stop_before_the_run_starts_and_with_autonomy_disabled(node):
    node._enabled = False
    node._mission_t0 = None
    node._set_state(State.START)
    node._request_stop('pre-run')
    node._tick()
    assert node._state == State.STOPPED and _zero(node._cmd_vel_pub.msgs)


def test_stopped_publishes_zero_only_briefly(node):
    node._set_state(State.TRAVEL_TO_CONSTRUCTION)
    node._request_stop('x')
    node._tick()
    n0 = len(node._cmd_vel_pub.msgs)
    node._tick()
    assert len(node._cmd_vel_pub.msgs) == n0 + 1          # still inside stop_zero_cmd_sec
    node.set_parameters([Parameter('stop_zero_cmd_sec', value=-1.0)])
    node._tick()
    assert len(node._cmd_vel_pub.msgs) == n0 + 1          # then silent (judges may teleop)


def test_terminal_states_are_not_overridden(node):
    node._set_state(State.COMPLETE)
    node._request_stop('late')
    node._tick()
    assert node._state == State.COMPLETE


def test_deadline_stops_a_leg(node):
    node._set_state(State.TRAVEL_TO_EXCAVATION)
    node._t = 599.9
    node._tick()
    assert node._state == State.TRAVEL_TO_EXCAVATION
    node._t = 600.0
    node._tick()
    assert node._state == State.STOPPED and 'deadline' in node._history[-1][2]


def test_deadline_lets_a_dump_in_progress_finish_within_the_grace(node):
    node._set_state(State.DISCHARGE)
    node._t = 610.0
    node._tick()
    assert node._state == State.DISCHARGE and State.DISCHARGE in node.handled
    assert any(h[1] == 'deadline' for h in node._history)
    node._set_state(State.TRAVEL_TO_EXCAVATION)          # the dump ended: nothing new may start
    node._tick()
    assert node._state == State.STOPPED


def test_dump_overrunning_the_grace_is_stopped(node):
    node._set_state(State.DISCHARGE)
    node._t = 645.0
    node._tick()
    assert node._state == State.STOPPED


def test_stop_beats_the_dump_grace(node):
    node._set_state(State.DISCHARGE)
    node._t = 610.0
    node._request_stop('power-off command')
    node._tick()
    assert node._state == State.STOPPED and 'stop requested' in node._history[-1][2]


def test_superseded_goal_accepted_late_is_cancelled(node):
    class _F:
        def __init__(self, h):
            self.h = h

        def result(self):
            return self.h
    h = _Handle()
    node._goal_seq = 5
    node._on_goal_response(_F(h), 4)
    assert h.cancels == 1 and node._goal_handle is None
