#!/usr/bin/env python3
"""Top-level mission sequencing for the CAC rover.

State flow (dig -> onboard container -> rear-gate discharge cycles, bounded by
mission.num_cycles and mission.time_budget_sec):

  START -> LOCALIZE -> SURVEY -> TRAVEL_TO_EXCAVATION
    -> POSITION_ARM -> EXCAVATE -> VERIFY_BUCKET_PAYLOAD -> MOVE_TO_TRANSFER
    -> RELEASE_TO_CONTAINER -> VERIFY_TRANSFER -> STOW_ARM
       (-> POSITION_ARM again while mission_logic.another_scoop())
    -> TRAVEL_TO_CONSTRUCTION -> POSITION_FOR_DISCHARGE -> DISCHARGE -> VERIFY_DELIVERY
    -> (TRAVEL_TO_EXCAVATION ... while mission_logic.another_cycle()) -> RETURN -> COMPLETE
  any state -> FAILED (terminal, logged reason) or STOPPED (stop request / deadline)

Global guards, every tick before the state handler:
  stop      /mission/stop (std_msgs/Empty topic or std_srvs/Trigger service; rulebook
            Construction Protocol 12): cancel Nav2, zero velocity, hold the arm, gate and
            plate at their MEASURED positions -> STOPPED. Latched and idempotent.
  deadline  mission.time_budget_sec after the run started (Mission Conclusion 1): the
            same, except a DISCHARGE already in progress may finish (grace period).
  geometry  while the arm or a container mechanism moves, its MEASURED joints are checked
            with arm_geometry: any two non-adjacent rover parts closer than
            arm.monitor_clearance -> every actuator held, FAILED.
  material  while the bucket holds sand, its holding capacity at the MEASURED pose is
            computed every tick and any excess leaves it: into the container only when
            everything leaving falls inside it, otherwise spilled where it is
            (material_model.bucket_update). Nothing is booked for reaching a pose.

How each transition is earned:
  LOCALIZE   turns in place in steps (rotate, pause) until marker_localizer has a
             fix from the start-zone ArUco markers (status "initialized").
             The start pose is generated with turn-in-place clearance.
  SURVEY     before the first leg, turns in place to face each of
             mission.survey_headings (map frame, toward the obstacle zone) and
             holds still there, so the depth camera sweeps the ground next to
             the start zone and crater_detector confirms craters BEFORE the
             first path is planned. Without it, craters near the start were
             seen only if the marker search happened to spin past them (seed
             10: an immediate marker fix, no spin, a wheel in a crater 1.2 m
             from the start).
  TRAVEL_*   sends the leg's goal (arena frame == map frame) straight to Nav2's
             NavigateToPose; the global planner chooses the route through the
             costmap. A leg succeeds ONLY when Nav2 returns SUCCEEDED *and* the
             localized pose is within mission.arrival_* of the goal *and* the
             leg's zone condition holds (mission_logic.zone_ok). Failures are
             retried up to mission.max_goal_attempts, switching to a validated
             alternate goal after GOAL_OCCUPIED / NO_VALID_PATH; then FAILED.
             After START_OCCUPIED (the padded footprint covers a lethal cell --
             Nav2 has no recovery for it) the rover first makes the smallest
             costmap-checked turn or short drive that clears it
             (mission_logic.escape_motion).
             Before every leg the arm is stowed and the gate closed and plate home,
             all verified on /joint_states. Between goals that lie straight behind
             or ahead the rover turns in place / drives straight (costmap-checked)
             instead of letting the lattice planner loop through unseen ground.
  POSITION_ARM          a short costmap-checked drive puts the cut-pose lip inside the
                        excavation zone (mission_logic.dig_correction).
  EXCAVATE              streams approach -> cut -> curl (arm.dig_sequence). The lip is
                        located through TF at the cut pose; at the MEASURED curl pose
                        MaterialModel books one scoop: lip in the zone and at the sand,
                        site not exhausted, volume <= what the bucket holds there.
  VERIFY_BUCKET_PAYLOAD streams curl -> approach (out of the sand) and succeeds when the
                        bucket still holds >= material.min_payload_l. Otherwise the arm
                        retracts and the cycle digs again (mission.max_dig_attempts).
  MOVE_TO_TRANSFER      streams the validated level-carry lift (arm.transfer_sequence).
  RELEASE_TO_CONTAINER  streams the pour pose and holds arm.pour_hold_sec.
  VERIFY_TRANSFER       bucket loss == container gain + spilled since the lift began;
                        a residue above material.transfer_residue_max is logged as partial.
  STOW_ARM              streams back along the transfer path to stow (the residue spills
                        on the way and is booked); then another scoop or drive off.
  TRAVEL_TO_CONSTRUCTION  turn in place to face away from the berm and back straight up to
                        the discharge pose (mission.construction_approach), Nav2 otherwise.
  POSITION_FOR_DISCHARGE  the gate drop point (localized pose + URDF hinge) must lie
                        mission.discharge_margin inside the berm target: else one straight
                        correction drive, then one re-stage, then cycling stops (load kept).
  DISCHARGE             gate open (measured) -> plate streamed through its stroke (stall
                        and timeout detected) while MaterialModel books, every tick, what the
                        MEASURED plate travel pushed out through the MEASURED-open gate at
                        the measured drop point -> plate home (measured) -> gate closed
                        (measured). Interlocks: the plate moves only with the gate measured
                        open; the gate closes only with the plate measured home.
  VERIFY_DELIVERY       delivered + left in the container == container before the discharge;
                        the cycle is ok when sand landed in the berm target.
  Cycles     mission_logic.another_cycle() decides from the cycle count, the time budget
             (elapsed + longest cycle + return reserve) and the dead-reckoning drift budget.
  No sand moves in Gazebo: the volumes are SIMULATED ESTIMATES (material_model.py). The
  end-of-run summary (cycles, volumes by compartment, BCP-mass estimate, failed actions)
  is in /mission_status and in the log.

Goals come from config/arena_params.yaml `mission:` -- fixed zone geometry known
before the run. This node never sees boulder/crater positions (those reach Nav2
only through sensed data in the costmap) and never receives the spawn pose:
localization comes from the start-zone markers + odometry.
"""
import enum
import json
import math

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from lifecycle_msgs.msg import State as LifecycleState
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float32, Float64, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from cac_sim import arm_geometry as ag
from cac_sim import mission_logic as ml
from cac_sim import material_model as mm


class State(enum.Enum):
    START = 'START'
    LOCALIZE = 'LOCALIZE'
    SURVEY = 'SURVEY'
    TRAVEL_TO_EXCAVATION = 'TRAVEL_TO_EXCAVATION'           # 1
    POSITION_ARM = 'POSITION_ARM'                           # 2
    EXCAVATE = 'EXCAVATE'                                   # 3
    VERIFY_BUCKET_PAYLOAD = 'VERIFY_BUCKET_PAYLOAD'         # 4
    MOVE_TO_TRANSFER = 'MOVE_TO_TRANSFER'                   # 5
    RELEASE_TO_CONTAINER = 'RELEASE_TO_CONTAINER'           # 6
    VERIFY_TRANSFER = 'VERIFY_TRANSFER'                     # 7
    STOW_ARM = 'STOW_ARM'                                   # 8
    TRAVEL_TO_CONSTRUCTION = 'TRAVEL_TO_CONSTRUCTION'       # 9
    POSITION_FOR_DISCHARGE = 'POSITION_FOR_DISCHARGE'       # 10
    DISCHARGE = 'DISCHARGE'                                 # 11
    VERIFY_DELIVERY = 'VERIFY_DELIVERY'                     # 12
    RETURN = 'RETURN'                                       # 13 (or the next cycle)
    COMPLETE = 'COMPLETE'
    FAILED = 'FAILED'
    STOPPED = 'STOPPED'


_TERMINAL = (State.COMPLETE, State.FAILED, State.STOPPED)


_LEG_OF_STATE = {State.TRAVEL_TO_EXCAVATION: 'excavation',
                 State.TRAVEL_TO_CONSTRUCTION: 'construction',
                 State.RETURN: 'return'}
_GOAL_PARAM = {'excavation': 'mission.excavation_approach',
               'construction': 'mission.construction_approach',
               'return': 'mission.return_approach'}


class MissionStateMachine(Node):

    def __init__(self):
        super().__init__('mission_state_machine')
        dp = self.declare_parameter
        dp('autonomy', True)
        dp('arena.length', 9.0)
        dp('arena.width', 5.0)
        dp('zones.starting_zone', [-4.5, -2.7])
        dp('zones.excavation_zone', [2.0, 3.5])
        dp('zones.construction_zone', [3.5, 4.5])
        dp('robot.footprint_front', 0.66)
        dp('robot.footprint_rear', 0.47)
        dp('robot.footprint_half_width', 0.37)
        dp('mission.excavation_approach', [2.35, 0.0, 0.0])
        dp('mission.construction_approach', [3.50, 0.0, math.pi])
        dp('mission.zone_cross_margin', 0.10)
        dp('mission.return_approach', [-3.55, 0.0, math.pi])
        dp('mission.arrival_xy_tolerance', 0.30)
        dp('mission.arrival_yaw_tolerance', 0.60)
        dp('mission.max_goal_attempts', 3)
        dp('mission.leg_timeout_sec', 240.0)
        dp('mission.num_cycles', 1)
        dp('mission.time_budget_sec', 600.0)
        dp('mission.return_reserve_sec', 150.0)
        dp('mission.first_cycle_estimate_sec', 90.0)
        dp('mission.reverse_speed', 0.10)
        dp('mission.reverse_timeout_sec', 20.0)
        dp('mission.max_dig_attempts', 2)
        # Dead-reckoning budget for the cycle loop: drift ADDED by the cycles is estimated
        # as drift_per_rad x |rotation| since the first arrival in the excavation zone (or
        # the last marker fix, if later). Rotation is what makes the skid-steer slip (worst
        # growth over a whole E3 run 0.0136 m/rad); the error brought from the crossing
        # (0.03-0.2 m measured) is unknown to the rover and not part of the estimate.
        dp('mission.drift_per_rad', 0.0136)
        dp('mission.drift_max', 0.15)
        dp('robot.mass_kg', 51.75)
        dp('zones.berm_target', [4.0, 0.0])
        dp('zones.berm_target_size', [0.9, 1.25])
        dp('material.scoop_fill_l', 0.35)
        dp('material.container_capacity_l', 27.5)
        dp('material.bulk_density_kg_m3', 1500.0)
        dp('material.max_cut_height', 0.05)
        dp('material.dig_cell', 0.25)
        dp('material.max_dig_depth', 0.15)
        dp('material.repose_deg', 30.0)
        dp('material.min_payload_l', 0.10)
        dp('material.transfer_residue_max', 0.05)
        dp('material.discharge_efficiency', 0.97)
        dp('material.discharge_onset', 0.15)
        dp('material.pusher_stroke', 0.65)
        dp('mission.reverse_max_dist', 1.5)
        dp('mission.scoops_per_trip', 2)
        dp('mission.scoop_estimate_sec', 60.0)
        dp('mission.discharge_margin', 0.10)
        dp('mission.discharge_drop_offset', 0.05)
        dp('mission.position_timeout_sec', 20.0)
        dp('mission.discharge_correction_max', 0.5)
        dp('arm.bucket_link', 'bucket_link')
        dp('arm.bucket_lip', [0.14, 0.0, -0.035])   # lip point in bucket_link (arm_params.yaml)
        dp('arm.dig_lip_forward', 0.94)             # lip ahead of base_footprint at the dig pose (FK)
        dp('localize_spin_rate', 0.35)       # rad/s while searching for markers
        dp('localize_timeout_sec', 90.0)
        dp('localize_max_rot_rad', 9.42)     # ~1.5 turns: stop spinning in place if no marker fix
        # Obstacle-zone survey (deg, map frame; 0 = east, toward the obstacle zone).
        # 30 deg steps with the camera's 66 deg view: about -93..+93 deg covered.
        dp('mission.survey_headings', [-60.0, -30.0, 0.0, 30.0, 60.0])
        dp('mission.survey_hold_sec', 1.2)       # still time per heading (detector: 2 frames at 8 Hz)
        dp('mission.survey_turn_rate', 0.35)     # rad/s, the measured no-slip turn rate
        dp('mission.survey_timeout_sec', 60.0)
        dp('mission.survey_max_rot_rad', 6.28)   # cap survey sweep at 1 full turn
        # Spot-rotation guards: prevent rotating repeatedly in the same spot and digging into sand.
        dp('mission.spot_radius', 0.25)
        dp('mission.max_spot_rotation_rad', 8.0)
        dp('mission.max_nav_spot_rotation_rad', 5.0)
        dp('mission.max_scan_spot_rotation_rad', 2.5)
        dp('mission.max_escape_turn_spot_rad', 1.5)
        dp('mission.footprint_padding', 0.02)   # = Nav2 footprint_padding (test_consistency)
        dp('escape_timeout_sec', 15.0)
        # Scan stops while crossing the obstacle zone (mission_logic.scan_due): pause the
        # Nav2 goal, face heading + each offset (costmap-checked turns), hold, resume.
        dp('mission.scan_spacing', 1.2)
        dp('mission.scan_offsets_deg', [-50.0, 50.0])
        dp('mission.scan_hold_sec', 1.0)
        dp('mission.scan_timeout_sec', 30.0)
        dp('zones.obstacle_zone', [-2.7, 2.0])
        # When no turn <= 60 deg or drive <= 0.25 m clears the start, try drives up to
        # this far (the rover usually got there driving forward along a corridor that
        # narrowed in the costmap; seed 10, state D: 'no escape found' three times).
        dp('escape_long_drive', 0.8)
        # Final turn: the lattice planner reaches a goal heading only by driving a
        # 2.6-3.3 m loop when the rover is already at the goal position but turned
        # (planner_route_test, seed 14) -- through ground the camera never saw (a
        # wheel in an undetected crater). Within final_turn_radius of the goal and
        # more than final_turn_min_yaw off its heading, the mission cancels Nav2 and
        # turns in place instead (if the sweep is clear in the costmap).
        dp('mission.final_turn_radius', 0.25)
        dp('mission.final_turn_min_yaw', 0.40)    # = Nav2 goal checker yaw tolerance
        dp('mission.final_turn_timeout_sec', 20.0)
        # Arm (optional: used only if these joints appear on /joint_states).
        dp('arm.joints', ['boom_joint', 'stick_joint', 'bucket_joint'])
        dp('arm.stow', [0.0, 0.0, 0.0])
        dp('arm.dig_sequence', [0.0, 0.0, 0.0])    # flattened lists of poses (arm_params.yaml)
        dp('arm.verify_sequence', [0.0, 0.0, 0.0])
        dp('arm.transfer_sequence', [0.0, 0.0, 0.0])
        dp('arm.pour_sequence', [0.0, 0.0, 0.0])
        dp('arm.stow_sequence', [0.0, 0.0, 0.0])
        dp('arm.stream_rate_hz', 20.0)
        dp('arm.stream_speed', 0.5)
        dp('arm.tracking_tolerance', 0.03)
        dp('arm.tracking_abort', 0.12)
        dp('arm.pose_tolerance', 0.03)
        dp('arm.pose_timeout_sec', 10.0)
        dp('arm.pour_hold_sec', 1.5)
        dp('arm.monitor_clearance', 0.005)
        dp('container.gate_open', 1.40)
        dp('container.gate_open_min', 1.20)
        dp('container.gate_closed_max', 0.05)
        dp('container.gate_timeout_sec', 8.0)
        dp('container.pusher_stroke', 0.65)
        dp('container.pusher_speed', 0.08)
        dp('container.pusher_tolerance', 0.01)
        dp('container.pusher_dwell_sec', 1.0)
        dp('container.pusher_lag_max', 0.05)
        dp('container.pusher_stall_sec', 5.0)
        dp('container.pusher_timeout_sec', 25.0)
        # Global guards (checked every tick before the state handler):
        #  - stop request (/mission/stop topic or service; rulebook Construction Protocol 12:
        #    end operations immediately on the power-off command) -> STOPPED at once;
        #  - deadline: mission.time_budget_sec after the run started (Mission Conclusion 1:
        #    inhibit all operations when the timer expires, except a sand dump already in
        #    progress, which may finish within deadline_dump_grace_sec).
        dp('mission.deadline_dump_grace_sec', 45.0)
        dp('stop_zero_cmd_sec', 3.0)    # keep publishing zero velocity this long after a stop

        g = self.get_parameter
        self._enabled = bool(g('autonomy').value)
        self._fp = ml.Footprint(g('robot.footprint_front').value, g('robot.footprint_rear').value,
                                g('robot.footprint_half_width').value)
        self._zones = ml.Zones(tuple(g('zones.starting_zone').value), tuple(g('zones.excavation_zone').value),
                               tuple(g('zones.construction_zone').value),
                               g('arena.length').value / 2.0, g('arena.width').value / 2.0)
        self._max_attempts = int(g('mission.max_goal_attempts').value)
        self._max_cycles = int(g('mission.num_cycles').value)
        self._cycles_left = self._max_cycles      # reported in /mission_status (kept for older tools)
        self._material = mm.MaterialModel(mm.MaterialParams.from_params({
            'material': {k: g(f'material.{k}').value for k in (
                'scoop_fill_l', 'container_capacity_l', 'bulk_density_kg_m3', 'max_cut_height', 'dig_cell',
                'max_dig_depth', 'discharge_efficiency', 'discharge_onset', 'pusher_stroke')},
            'zones': {'starting_zone': g('zones.starting_zone').value, 'obstacle_zone': g('zones.obstacle_zone').value,
                      'excavation_zone': g('zones.excavation_zone').value,
                      'construction_zone': g('zones.construction_zone').value,
                      'berm_target': g('zones.berm_target').value,
                      'berm_target_size': g('zones.berm_target_size').value},
            'arena': {'width': g('arena.width').value}}))
        # Arm/container geometry from the installed URDF: FK, contact checks and bucket
        # retention for the runtime monitor and the material bookkeeping. Without it the
        # arm and the container mechanisms are never moved.
        try:
            self._geom, self._bucket = ag.load()
            self._gate_hinge_x = float(self._geom.T('gate_link', {})[0, 3])
        except Exception as e:      # noqa: BLE001 -- any failure means: no geometry, no arm motion
            self._geom = self._bucket = None
            self._gate_hinge_x = -0.45
            self.get_logger().error(f'arm geometry unavailable ({e}): arm and container will not be moved')
        self._cycles = []           # one dict per started cycle
        self._cycle = None
        self._failed_actions = []   # [t, what, why] -- never counted as work
        self._mission_t0 = None     # sim time when the run started (LOCALIZE)
        self._last_dig_cand = None  # excavation goal candidate index that was last reached
        self._rot_since_fix = 0.0   # |yaw change| (odom) since the last marker fix, rad
        self._odom_yaw = None
        self._fixes_seen = 0
        self._rot_at_cycle_end = []
        self._rot_base = None       # _rot_since_fix at the first excavation arrival
        self._spot_tracker = ml.SpotRotationTracker(g('mission.spot_radius').value)
        self._nav_spot_rot = 0.0
        self._spot_escape_turned = False
        self._spot_final_turn_done = False
        self._spot_rot_trips = 0
        self._spot_trip_rot = 0.0
        self._summary_logged = False

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        # bt_navigator's action server exists before the node is ACTIVE, and
        # goals sent then are rejected; legs wait for ACTIVE instead of burning
        # attempts (its global costmap needs the map frame, i.e. the marker fix).
        self._bt_state = self.create_client(GetState, '/bt_navigator/get_state')
        self._nav_active = False
        self._nav_query = None
        dp('nav2_ready_timeout_sec', 180.0)
        self._cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self._state_pub = self.create_publisher(String, 'mission_state', 10)
        self._status_pub = self.create_publisher(String, 'mission_status', 10)
        self._payload_pub = self.create_publisher(Float32, 'payload_level', 10)   # litres in the bucket
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self._costmap = None
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap',
                                 lambda m: setattr(self, '_costmap', m), latched)
        self._loc_status = {}
        self.create_subscription(String, '/localization/status', self._on_loc_status, 10)
        self._joint_pos = {}
        self.create_subscription(JointState, '/joint_states', self._on_joints, 20)
        self._arm_pubs = {j: self.create_publisher(Float64, f'/arm/{j}/cmd', 10)
                          for j in g('arm.joints').value}
        self._stop_request = None   # first stop reason; later requests only counted
        self._stop_requests = 0
        self._deadline_noted = False
        self.create_subscription(Empty, '/mission/stop', lambda _: self._request_stop('/mission/stop topic'), 10)
        self.create_service(Trigger, '/mission/stop', self._on_stop_service)

        self._state = None
        self._state_t0 = self.get_clock().now()
        self._history = []          # [(leg, outcome, reason)]
        self._fail_reason = ''
        self._leg = None
        self._goal_handle = None
        self._nav_result = None     # (status, error_code) once the action finishes
        self._goal_seq = 0          # results of older (cancelled/replaced) goals are ignored
        self._arm = None            # current streamed arm motion (_arm_start)
        self._arm_stats = []        # [tag, max tracking error rad, lag s, duration s] per motion
        self._mech_pubs = {j: self.create_publisher(Float64, f'/container/{j}/cmd', 10) for j in ag.MECH_JOINTS}
        self._mech_set = {}
        self._mech_active = False   # gate/plate moving (geometry monitor on)
        self._container_pub = self.create_publisher(Float32, 'container_level', 10)  # litres in the container
        self._dis = None            # DISCHARGE progress
        self._release = None        # transfer snapshot (MOVE_TO_TRANSFER .. VERIFY_TRANSFER)
        self._stow_next = None      # what STOW_ARM leads to
        self._scoop_durations = []
        self._set_state(State.START)
        self.create_timer(0.1, self._tick)
        self.create_timer(1.0 / float(g('arm.stream_rate_hz').value), self._arm_stream_tick)
        if not self._enabled:
            self.get_logger().info('autonomy:=false -- mission state machine idling, no goals will be sent.')

    # ----------------------------------------------------------------- helpers

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _set_state(self, state: State, note: str = ''):
        if state != self._state:
            self.get_logger().info(f'Mission state: {self._state.value if self._state else "-"} -> '
                                   f'{state.value}{" (" + note + ")" if note else ""}')
        self._state = state
        self._state_t0 = self.get_clock().now()
        self._state_pub.publish(String(data=state.value))
        self._publish_status(note)

    def _elapsed(self) -> float:
        return (self.get_clock().now() - self._state_t0).nanoseconds / 1e9

    def _mission_elapsed(self) -> float:
        return 0.0 if self._mission_t0 is None else self._now_s() - self._mission_t0

    def _run_summary(self) -> dict:
        mat = self._material.summary()
        run_s = self._mission_elapsed()
        mass = self.get_parameter('robot.mass_kg').value
        ok = [c for c in self._cycles if c.get('ok')]
        return {
            'run_time_sec': round(run_s, 1),
            'time_budget_sec': self.get_parameter('mission.time_budget_sec').value,
            'cycles_started': len(self._cycles), 'cycles_ok': len(ok),
            'cycles': self._cycles,
            'material': {k: v for k, v in mat.items() if k != 'events'},
            'material_events': mat['events'],
            'arm_motions': self._arm_stats,     # [tag, max tracking error rad, lag s, duration s]
            'robot_mass_kg': mass,
            # rulebook BP-Mass formula on the SIMULATED in-target volume (estimate, not a score)
            'bcp_mass_estimate': round(mm.bcp_mass(mat['deposited_in_target_cm3'], run_s / 60.0, mass), 3)
            if run_s > 0 else None,
            'failed_actions': self._failed_actions,
        }

    def _publish_status(self, note: str = ''):
        self._status_pub.publish(String(data=json.dumps({
            'state': self._state.value, 'note': note, 'cycles_left': self._cycles_left,
            'history': self._history, 'fail_reason': self._fail_reason, 'stop_requests': self._stop_requests,
            'summary': self._run_summary()})))

    def _failed_action(self, what: str, why: str):
        self._failed_actions.append([round(self._mission_elapsed(), 1), what, why])

    def _fail(self, reason: str):
        self._cmd_vel_pub.publish(Twist())
        self._fail_reason = reason
        self._failed_action('mission', reason)
        self.get_logger().error(f'MISSION FAILED: {reason}')
        self._set_state(State.FAILED, reason)

    # ------------------------------------------------------------- stop guards

    def _request_stop(self, source: str):
        """Latch a stop request; acted on at the next tick (idempotent, never cleared)."""
        self._stop_requests += 1
        if self._stop_request is None:
            self._stop_request = source
            self.get_logger().warn(f'STOP requested ({source}).')

    def _on_stop_service(self, request, response):
        self._request_stop('/mission/stop service')
        response.success = True
        response.message = (f'stop latched ({self._stop_requests} request(s)); state '
                            f'{self._state.value if self._state else "-"}')
        return response

    def _guard(self):
        """Reason to stop the mission now, or None."""
        if self._stop_request is not None:
            return f'stop requested ({self._stop_request})'
        if self._mission_t0 is None:
            return None
        budget = self.get_parameter('mission.time_budget_sec').value
        over = self._mission_elapsed() - budget
        if over < 0.0:
            return None
        if self._dump_in_progress() and over < self.get_parameter('mission.deadline_dump_grace_sec').value:
            if not self._deadline_noted:
                self._deadline_noted = True
                self.get_logger().warn('Deadline reached during a sand dump: letting the dump in progress finish.')
                self._history.append(['mission', 'deadline', 'dump in progress allowed to finish'])
            return None
        return f'deadline: {self._mission_elapsed():.0f} s >= time budget {budget:.0f} s'

    def _stop(self, reason: str):
        """Inhibit every motion: cancel Nav2, zero velocity, hold the arm where it is measured."""
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
        self._goal_seq += 1               # late Nav2 results are ignored
        self._cmd_vel_pub.publish(Twist())
        self._hold_actuators()
        self._history.append(['mission', 'stopped', reason])
        self.get_logger().warn(f'MISSION STOPPED: {reason}')
        self._set_state(State.STOPPED, reason)

    def _hold_actuators(self):
        """Command the arm joints, the gate and the plate to their measured positions (no
        further motion) and end any streamed motion."""
        if self._arm is not None and self._arm['status'] == 'running':
            self._arm['status'] = 'error:held (actuators stopped)'
        self._mech_active = False
        for pubs in (self._arm_pubs, self._mech_pubs):
            for j, pub in pubs.items():
                if j in self._joint_pos:
                    pub.publish(Float64(data=float(self._joint_pos[j])))

    def _pose(self):
        """Localized (x, y, yaw) of base_footprint in map, or None."""
        try:
            t = self._tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        except TransformException:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def _on_loc_status(self, msg: String):
        try:
            self._loc_status = json.loads(msg.data)
        except ValueError:
            return
        fixes = int(self._loc_status.get('fixes', 0) or 0)
        if fixes > self._fixes_seen:          # a marker update: dead-reckoning error reset
            self._fixes_seen = fixes
            self._rot_since_fix = 0.0
            if self._rot_base is not None:
                self._rot_base = 0.0

    def _track_rotation(self):
        try:
            t = self._tf_buffer.lookup_transform('odom', 'base_footprint', rclpy.time.Time())
        except TransformException:
            return
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self._odom_yaw is not None:
            self._rot_since_fix += abs(ml.angle_diff(yaw, self._odom_yaw))
        self._odom_yaw = yaw
        self._update_spot_tracker(t.transform.translation.x, t.transform.translation.y, yaw)

    def _update_spot_tracker(self, x: float, y: float, yaw: float):
        moved, dyaw = self._spot_tracker.update(x, y, yaw)
        if moved:
            self._nav_spot_rot = 0.0
            self._spot_escape_turned = False
            self._spot_final_turn_done = False
            self._spot_rot_trips = 0
            self._spot_trip_rot = 0.0
        elif self._leg is not None and self._leg.get('phase') == 'navigating':
            self._nav_spot_rot += dyaw

    def _track_spot_from_pose(self):
        """Fallback spot update from localized pose when odom TF is absent (unit tests)."""
        if self._odom_yaw is None:
            pose = self._pose()
            if pose is not None:
                self._update_spot_tracker(*pose)

    def _reset_spot_tracker(self):
        self._spot_tracker.reset()
        self._nav_spot_rot = 0.0
        self._spot_escape_turned = False
        self._spot_final_turn_done = False
        self._spot_rot_trips = 0
        self._spot_trip_rot = 0.0

    def _drift_estimate(self) -> float:
        base = self._rot_base if self._rot_base is not None else self._rot_since_fix
        return self.get_parameter('mission.drift_per_rad').value * max(0.0, self._rot_since_fix - base)

    def _on_joints(self, msg: JointState):
        for n, p in zip(msg.name, msg.position):
            self._joint_pos[n] = p

    # --------------------------------------------------------------------- arm

    def _arm_present(self) -> bool:
        return all(j in self._joint_pos for j in self._arm_pubs)

    def _arm_poses(self, param: str) -> list:
        flat = list(self.get_parameter(param).value)
        n = len(self._arm_pubs)
        return [flat[k:k + n] for k in range(0, len(flat) - n + 1, n)]

    def _arm_q(self):
        """Measured arm joints (tuple, arm.joints order) or None."""
        return tuple(self._joint_pos[j] for j in self._arm_pubs) if self._arm_present() else None

    def _arm_start(self, poses: list, tag: str = ''):
        """Stream the joint path measured -> poses[0] -> poses[1] ... (_arm_stream_tick).

        Without arm joint states nothing moves and the motion reports done with
        'absent' set: anything that needs a MEASURED pose (scoop, transfer) then books
        nothing. Without geometry the arm is never moved (status error)."""
        q = self._arm_q()
        if q is None:
            self._arm = {'status': 'done', 'absent': True, 'reached': 0, 'tag': tag, 'max_err': 0.0}
            return
        if self._geom is None:
            self._arm = {'status': 'error:no arm geometry (URDF) -- refusing to move the arm', 'absent': False,
                         'reached': 0, 'tag': tag, 'max_err': 0.0}
            return
        g = self.get_parameter
        poses = [tuple(float(v) for v in p) for p in poses]
        plan = sum(max(abs(b - a) for a, b in zip(p, n)) for p, n in zip([q] + poses, poses)) \
            / g('arm.stream_speed').value
        self._arm = {'status': 'running', 'absent': False, 'tag': tag, 'wps': poses, 'k': 0, 'from': q, 's': 0.0,
                     'set': q, 'reached': 0, 't0': self._now_s(), 't_last': None, 'max_err': 0.0, 'lag_sec': 0.0,
                     'budget': 2.0 * plan + g('arm.pose_timeout_sec').value}

    def _arm_status(self) -> str:
        """'running' | 'done' | 'error:<reason>' of the current arm motion ('done' if none)."""
        return 'done' if self._arm is None else self._arm['status']

    def _arm_reached(self) -> int:
        return 0 if self._arm is None else self._arm['reached']

    def _arm_stream_tick(self, dt: float = None):
        """Advance the streamed setpoint (arm.stream_rate_hz timer).

        All joints are interpolated IN STEP between waypoints -- the path arm_geometry
        checked -- with the furthest-moving joint at arm.stream_speed. The setpoint only
        advances while every measured joint is within arm.tracking_tolerance of it, so the
        arm never runs ahead of the verified path; a lag beyond arm.tracking_abort, or the
        motion's time budget running out, ends the motion with an error. A waypoint is
        reached when the setpoint is there and every MEASURED joint is within
        arm.pose_tolerance of it."""
        a = self._arm
        if a is None or a['status'] != 'running':
            return
        g = self.get_parameter
        now = self._now_s()
        if dt is None:
            dt = 0.0 if a['t_last'] is None else max(0.0, now - a['t_last'])
        a['t_last'] = now
        q = self._arm_q()
        if q is None:
            a['status'] = 'error:arm joint states lost during the motion'
            return
        target = a['wps'][a['k']]
        err = max(abs(m - v) for m, v in zip(q, a['set']))
        a['max_err'] = max(a['max_err'], err)
        if err > g('arm.tracking_abort').value:
            a['status'] = (f'error:arm tracking error {err:.3f} rad > arm.tracking_abort at setpoint '
                           f'{[round(v, 3) for v in a["set"]]} (measured {[round(v, 3) for v in q]})')
            return
        if now - a['t0'] > a['budget']:
            a['status'] = (f'error:arm motion "{a["tag"]}" exceeded its {a["budget"]:.0f} s budget at waypoint '
                           f'{a["k"] + 1}/{len(a["wps"])} (measured {[round(v, 3) for v in q]})')
            return
        span = max(abs(b - x) for x, b in zip(a['from'], target))
        if err <= g('arm.tracking_tolerance').value:
            a['s'] = 1.0 if span < 1e-9 else min(1.0, a['s'] + dt * g('arm.stream_speed').value / span)
        else:
            a['lag_sec'] += dt
        a['set'] = tuple(x + (b - x) * a['s'] for x, b in zip(a['from'], target))
        for pub, v in zip(self._arm_pubs.values(), a['set']):
            pub.publish(Float64(data=float(v)))
        if a['s'] >= 1.0 and max(abs(m - b) for m, b in zip(q, target)) < g('arm.pose_tolerance').value:
            a['reached'] += 1
            a['k'] += 1
            if a['k'] >= len(a['wps']):
                a['status'] = 'done'
                self._arm_stats.append([a['tag'], round(a['max_err'], 4), round(a['lag_sec'], 1),
                                        round(now - a['t0'], 1)])
            else:
                a['from'], a['s'] = target, 0.0

    def _mech_present(self) -> bool:
        return all(j in self._joint_pos for j in self._mech_pubs)

    def _mech_cmd(self, joint: str, value: float):
        self._mech_pubs[joint].publish(Float64(data=float(value)))
        self._mech_set[joint] = float(value)

    def _gate_open(self) -> bool:
        return self._joint_pos.get('gate_joint', 0.0) >= self.get_parameter('container.gate_open_min').value

    def _gate_closed(self) -> bool:
        return 'gate_joint' in self._joint_pos and \
            self._joint_pos['gate_joint'] <= self.get_parameter('container.gate_closed_max').value

    def _plate_home(self) -> bool:
        return 'pusher_joint' in self._joint_pos and \
            self._joint_pos['pusher_joint'] <= self.get_parameter('container.pusher_tolerance').value

    def _bucket_state(self):
        """(holding capacity m^3, releases into the container, lip xyz in base_footprint) at the
        MEASURED arm pose, or None without joint states / geometry."""
        q3 = self._arm_q()
        if q3 is None or self._geom is None:
            return None
        q = dict(zip(ag.ARM_JOINTS, q3))
        T = self._geom.T('bucket_link', q)
        return (self._bucket.capacity(T), self._bucket.releases_into(T, self._geom.container),
                tuple(self._geom.lip(q)))

    def _material_tick(self):
        """Sand the bucket cannot hold at its measured pose leaves it now (see the docstring)."""
        if self._material.in_bucket_m3 <= 0.0:
            return
        st = self._bucket_state()
        if st is None:
            return
        cap, into, lip = st
        pose = self._pose()
        zone = 'unknown'
        if pose is not None:
            c, s_ = math.cos(pose[2]), math.sin(pose[2])
            zone = self._material.zone_of(pose[0] + c * lip[0] - s_ * lip[1], pose[1] + s_ * lip[0] + c * lip[1])
        moved = self._material.bucket_update(self._scoop_id(), cap, into, zone, t=self._mission_elapsed())
        c = self._cycle
        if c is not None:
            c['transferred_l'] = round(c.get('transferred_l', 0.0) + moved['transferred'] * 1e3, 4)
            c['spilled_l'] = round(c.get('spilled_l', 0.0) + (moved['spilled'] + moved['overflow']) * 1e3, 4)
        if any(v > 0 for v in moved.values()):
            self._payload_pub.publish(Float32(data=self._material.in_bucket_m3 * 1000.0))

    def _scoop_id(self) -> str:
        c = self._cycle
        return f'cycle{c["cycle"]}-dig{c.get("dig_seq", 0)}' if c is not None else 'no-cycle'

    def _monitor_geometry(self):
        """Contacts at the MEASURED joints while the arm or a container mechanism moves."""
        moving = (self._arm is not None and self._arm['status'] == 'running') or self._mech_active
        if not moving or self._geom is None:
            return None
        q = {j: v for j, v in self._joint_pos.items() if j in ag.ARM_JOINTS + ag.MECH_JOINTS}
        if not all(j in q for j in ag.ARM_JOINTS):
            return None
        hit = self._geom.contacts(q, clearance=self.get_parameter('arm.monitor_clearance').value)
        return hit or None

    def _lip(self, frame: str):
        """Bucket-lip point (x, y, z) in `frame` from TF (joint states -> robot_state_publisher), or None."""
        try:
            t = self._tf_buffer.lookup_transform(frame, self.get_parameter('arm.bucket_link').value,
                                                 rclpy.time.Time())
        except TransformException:
            return None
        q, tr = t.transform.rotation, t.transform.translation
        px, py, pz = self.get_parameter('arm.bucket_lip').value
        # rotate the lip point by the quaternion, then translate
        ux, uy, uz = q.x, q.y, q.z
        cx, cy, cz = uy * pz - uz * py, uz * px - ux * pz, ux * py - uy * px
        cx, cy, cz = cx + q.w * px, cy + q.w * py, cz + q.w * pz
        rx = px + 2.0 * (uy * cz - uz * cy)
        ry = py + 2.0 * (uz * cx - ux * cz)
        rz = pz + 2.0 * (ux * cy - uy * cx)
        return tr.x + rx, tr.y + ry, tr.z + rz

    # --------------------------------------------------------------------- legs

    def _start_leg(self, state: State, reverse_first: bool = False):
        leg = _LEG_OF_STATE[state]
        goal = tuple(self.get_parameter(_GOAL_PARAM[leg]).value)
        self._nav_spot_rot = 0.0
        self._leg = {'name': leg, 'candidates': ml.candidate_goals(leg, goal, self._zones, self._fp),
                     'cand': 0, 'attempt': 0, 'phase': 'stow', 'retry_at': None, 'reverse_first': reverse_first}
        # later cycles start from the excavation goal that worked last time (seed 10: the
        # primary goal touches the excavation boulder and failed NO_VALID_PATH every cycle)
        if leg == 'excavation' and self._last_dig_cand is not None:
            self._leg['cand'] = self._last_dig_cand
        self._arm_start(self._arm_poses('arm.stow'), 'stow before leg')
        self._leg['t_stow'] = self._now_s()
        if self._mech_present():           # drive only with the gate shut and the plate home
            self._mech_cmd('pusher_joint', 0.0)
            if self._plate_home():
                self._mech_cmd('gate_joint', 0.0)
        self._set_state(state, f'goal {self._leg["candidates"][0]}')

    def _nav2_ready(self) -> bool:
        if self._nav_active:
            return True
        if self._nav_query is None and self._bt_state.service_is_ready():
            self._nav_query = self._bt_state.call_async(GetState.Request())
        elif self._nav_query is not None and self._nav_query.done():
            res = self._nav_query.result()
            self._nav_active = res is not None and res.current_state.id == LifecycleState.PRIMARY_STATE_ACTIVE
            self._nav_query = None
        return self._nav_active

    def _send_leg_goal(self):
        leg = self._leg
        if not self._nav2_ready():
            if self._elapsed() > self.get_parameter('nav2_ready_timeout_sec').value:
                self._fail('Nav2 (bt_navigator) did not become active')
            else:
                self.get_logger().info('Waiting for Nav2 to become active...', throttle_duration_sec=10.0)
            return
        if self._goal_blocked(leg['candidates'][leg['cand']]):
            idx = self._next_free_candidate(leg)
            if idx != leg['cand'] and not self._goal_blocked(leg['candidates'][idx]):
                note = f'{leg["candidates"][leg["cand"]]} blocked in the costmap, using {leg["candidates"][idx]}'
                self.get_logger().warn(f'[{leg["name"]}] goal {note}')
                self._history.append([leg['name'], 'skip_blocked_goal', note])
                leg['cand'] = idx
        gx, gy, gyaw = leg['candidates'][leg['cand']]
        if not self._nav_client.wait_for_server(timeout_sec=0.5):
            self.get_logger().warn('navigate_to_pose action server not available yet.', throttle_duration_sec=5.0)
            return
        leg['attempt'] += 1
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(gx)
        goal.pose.pose.position.y = float(gy)
        goal.pose.pose.orientation.z = math.sin(gyaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(gyaw / 2.0)
        self._begin_navigating(leg)
        self.get_logger().info(f'[{leg["name"]}] attempt {leg["attempt"]}/{self._max_attempts}: '
                               f'goal ({gx:.2f}, {gy:.2f}, yaw {math.degrees(gyaw):.0f} deg)')
        seq = self._goal_seq
        self._nav_client.send_goal_async(goal).add_done_callback(lambda f: self._on_goal_response(f, seq))

    def _begin_navigating(self, leg):
        """Enter the leg's 'navigating' phase. Every path into that phase goes through
        here: _run_leg reads these fields there (sent_at for the leg timeout, the
        blocked-goal check state, final_turn_done). Older goals' results are ignored."""
        self._nav_result = None
        self._goal_handle = None
        self._goal_seq += 1
        leg['phase'] = 'navigating'
        leg['sent_at'] = self._now_s()
        leg['blocked_checks'] = 0
        leg['next_block_check'] = self._now_s() + 1.0
        leg['final_turn_done'] = False

    def _on_goal_response(self, future, seq):
        # responses/results of a goal that was cancelled or replaced are ignored; a goal
        # Nav2 accepted after it was superseded (stop, scan stop, timeout) is cancelled
        handle = future.result()
        if seq != self._goal_seq:
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            self._nav_result = (GoalStatus.STATUS_ABORTED, ml.NONE)
            return
        self._goal_handle = handle

        def on_result(f):
            if seq == self._goal_seq:
                self._nav_result = (f.result().status, f.result().result.error_code)
        handle.get_result_async().add_done_callback(on_result)

    def _goal_blocked(self, goal) -> bool:
        """The planner's own goal test: a lethal cell under the padded footprint at the goal."""
        return self._costmap is not None and bool(ml.lethal_cells(
            self._costmap, goal, self._fp, pad=self.get_parameter('mission.footprint_padding').value))

    def _run_leg(self, on_success):
        self._track_spot_from_pose()
        leg = self._leg
        if leg['phase'] == 'stow':
            arm = self._arm_status()
            if arm.startswith('error'):
                self._hold_actuators()
                return self._fail(f'[{leg["name"]}] {arm[6:]}')
            if self._mech_present() and not (self._gate_closed() and self._plate_home()):
                if self._plate_home():
                    self._mech_cmd('gate_joint', 0.0)
                if self._now_s() - leg['t_stow'] > self.get_parameter('container.gate_timeout_sec').value + \
                        self.get_parameter('container.pusher_timeout_sec').value:
                    self._hold_actuators()
                    return self._fail(f'[{leg["name"]}] container not closed before driving (gate '
                                      f'{self._joint_pos.get("gate_joint", float("nan")):.2f} rad, plate '
                                      f'{self._joint_pos.get("pusher_joint", float("nan")):.3f} m)')
                return
            if arm == 'done':
                leg['phase'] = 'send'
                if leg.pop('reverse_first', False):
                    self._start_reverse(leg)
            return
        if leg['phase'] == 'reverse_align':
            return self._reverse_align_step(leg)
        if leg['phase'] == 'reverse':
            return self._reverse_step(leg)
        if leg['phase'] == 'escape':
            return self._escape_step(leg)
        if leg['phase'] == 'final_turn':
            return self._final_turn_step(leg)
        if leg['phase'] == 'wait_retry':
            if self._now_s() >= leg['retry_at']:
                leg['phase'] = 'send'
            return
        if leg['phase'] == 'send':
            return self._send_leg_goal()
        if leg['phase'] == 'scan':
            return self._scan_step(leg)
        # navigating
        if self._nav_result is None and self._spot_rotation_exceeded():
            return self._abort_spot_rotation(leg)
        if self._nav_result is None and not leg['final_turn_done'] and self._start_final_turn(leg):
            return
        if self._nav_result is None and self._start_scan(leg):
            return
        if self._nav_result is None and self._now_s() >= leg['next_block_check']:
            # A goal that became blocked (an obstacle sensed next to it) makes Nav2
            # replan and run recoveries until it gives up; end the attempt instead,
            # as GOAL_OCCUPIED, so the next try uses a free alternate goal.
            leg['next_block_check'] = self._now_s() + 1.0
            leg['blocked_checks'] = leg['blocked_checks'] + 1 if self._goal_blocked(
                leg['candidates'][leg['cand']]) else 0
            if leg['blocked_checks'] >= 2:
                self.get_logger().warn(f'[{leg["name"]}] goal {leg["candidates"][leg["cand"]]} is now blocked '
                                       'in the costmap; cancelling it.')
                if self._goal_handle is not None:
                    self._goal_handle.cancel_goal_async()
                self._goal_seq += 1
                self._nav_result = (GoalStatus.STATUS_ABORTED, ml.GOAL_OCCUPIED)
        timed_out = self._now_s() - leg['sent_at'] > self.get_parameter('mission.leg_timeout_sec').value
        if self._nav_result is None and not timed_out:
            return
        if self._nav_result is None:          # timeout: cancel and count the attempt
            if self._goal_handle is not None:
                self._goal_handle.cancel_goal_async()
            self._goal_seq += 1
            status, code = GoalStatus.STATUS_CANCELED, ml.NONE
        else:
            status, code = self._nav_result
        self._cmd_vel_pub.publish(Twist())
        goal = leg['candidates'][leg['cand']]
        pose = self._pose()
        arrived = pose is not None and ml.arrival_ok(
            goal, pose, self.get_parameter('mission.arrival_xy_tolerance').value,
            self.get_parameter('mission.arrival_yaw_tolerance').value)
        in_zone = pose is not None and ml.zone_ok(leg['name'], pose, self._fp, self._zones,
                                                  cross_margin=self.get_parameter('mission.zone_cross_margin').value)
        d = ml.decide_nav_result(status == GoalStatus.STATUS_SUCCEEDED, code, arrived, in_zone,
                                 leg['attempt'], self._max_attempts, timed_out=self._nav_result is None)
        pose_txt = f'({pose[0]:.2f}, {pose[1]:.2f}, {math.degrees(pose[2]):.0f} deg)' if pose else 'unknown'
        if d.action == 'success':
            self.get_logger().info(f'[{leg["name"]}] ARRIVED (verified): pose {pose_txt}')
            self._history.append([leg['name'], 'arrived', pose_txt])
            return on_success()
        self.get_logger().warn(f'[{leg["name"]}] {d.reason}; pose {pose_txt}')
        self._history.append([leg['name'], d.action, d.reason])
        if d.action == 'fail':
            if leg['name'] != 'return' and self._cycles:
                return self._abandon_cycles(leg['name'], d.reason)
            return self._fail(f'leg "{leg["name"]}" failed: {d.reason}')
        if d.action == 'retry_alternate':
            leg['cand'] = self._next_free_candidate(leg)
        leg['phase'] = 'wait_retry'
        leg['retry_at'] = self._now_s() + 3.0      # let the costmap settle before retrying
        if self._nav_result is not None and code == ml.START_OCCUPIED and pose is not None:
            self._start_escape(leg, pose)

    def _spot_rotation_exceeded(self) -> bool:
        max_nav = self.get_parameter('mission.max_nav_spot_rotation_rad').value
        max_spot = self.get_parameter('mission.max_spot_rotation_rad').value
        if self._nav_spot_rot >= max_nav:
            return True
        if self._spot_rot_trips == 0:
            return self._spot_tracker.spot_rot_rad >= max_spot
        return self._spot_tracker.spot_rot_rad - self._spot_trip_rot >= 3.0

    def _abort_spot_rotation(self, leg):
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
        self._goal_seq += 1
        self._cmd_vel_pub.publish(Twist())
        self._spot_rot_trips += 1
        self._spot_trip_rot = self._spot_tracker.spot_rot_rad
        nav_rot = self._nav_spot_rot
        self._nav_spot_rot = 0.0
        pose = self._pose()
        pose_txt = f'({pose[0]:.2f}, {pose[1]:.2f}, {math.degrees(pose[2]):.0f} deg)' if pose else 'unknown'
        why = (f'rotated {self._spot_tracker.spot_rot_rad:.1f} rad in the same spot '
               f'(nav {nav_rot:.1f} rad); stopping spin to avoid digging into sand')
        self.get_logger().warn(f'[{leg["name"]}] {why}; pose {pose_txt}')
        self._history.append([leg['name'], 'spot_rotation_limit', why])
        if self._spot_rot_trips >= 2 or leg['attempt'] >= self._max_attempts:
            self._failed_action(f'{leg["name"]} leg', why)
            if leg['name'] != 'return' and self._cycles:
                return self._abandon_cycles(leg['name'], why)
            return self._fail(f'leg "{leg["name"]}" failed: {why}')
        leg['cand'] = self._next_free_candidate(leg)
        leg['phase'] = 'wait_retry'
        leg['retry_at'] = self._now_s() + 3.0
        if pose is not None:
            self._start_escape(leg, pose, allow_turn=False, reason='spot_rotation_limit')

    def _start_final_turn(self, leg) -> bool:
        if self._spot_final_turn_done or \
                self._spot_tracker.spot_rot_rad >= self.get_parameter('mission.max_spot_rotation_rad').value:
            return False
        goal, pose = leg['candidates'][leg['cand']], self._pose()
        if pose is None or math.hypot(pose[0] - goal[0], pose[1] - goal[1]) > \
                self.get_parameter('mission.final_turn_radius').value:
            return False
        if abs(ml.angle_diff(goal[2], pose[2])) <= self.get_parameter('mission.final_turn_min_yaw').value:
            return False
        if self._costmap is None or not ml.turn_in_place_safe(
                self._costmap, pose, goal[2], self._fp, self.get_parameter('mission.footprint_padding').value):
            return False
        leg['final_turn_done'] = True
        self._spot_final_turn_done = True
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
        self._goal_seq += 1
        txt = f'at ({pose[0]:.2f}, {pose[1]:.2f}), {math.degrees(ml.angle_diff(goal[2], pose[2])):.0f} deg to go'
        self.get_logger().info(f'[{leg["name"]}] near the goal: turning in place to its heading ({txt}).')
        self._history.append([leg['name'], 'final_turn', txt])
        leg['phase'] = 'final_turn'
        leg['turn_t0'] = self._now_s()
        return True

    def _final_turn_step(self, leg):
        """Turn to the goal heading closed-loop, then let the normal arrival check decide."""
        goal, pose, twist = leg['candidates'][leg['cand']], self._pose(), Twist()
        timed_out = self._now_s() - leg['turn_t0'] > self.get_parameter('mission.final_turn_timeout_sec').value
        if pose is not None and not timed_out:
            err = ml.angle_diff(goal[2], pose[2])
            if abs(err) > math.radians(3.0):
                twist.angular.z = math.copysign(min(0.35, max(0.1, abs(err))), err)
        self._cmd_vel_pub.publish(twist)
        if twist.angular.z == 0.0:
            leg['phase'] = 'navigating'
            self._nav_result = (GoalStatus.STATUS_SUCCEEDED, ml.NONE)   # verified by arrival + zone checks

    def _start_escape(self, leg, pose, allow_turn: bool = None, reason: str = 'START_OCCUPIED'):
        pad = self.get_parameter('mission.footprint_padding').value
        if allow_turn is None:
            allow_turn = (not self._spot_escape_turned and
                          self._spot_tracker.spot_rot_rad <
                          self.get_parameter('mission.max_escape_turn_spot_rad').value)
        # Lethal cells under the start: clear them with the smallest motion. None
        # (the planner refused a start this costmap copy shows free): move to the
        # clearest reachable pose instead of a token 5 deg turn.
        objective = 'smallest' if self._costmap is not None and ml.lethal_cells(
            self._costmap, pose, self._fp, pad) else 'clearest'
        motion = None if self._costmap is None else ml.escape_motion(
            self._costmap, pose, self._fp, pad=pad, objective=objective, allow_turn=allow_turn)
        if motion is None and self._costmap is not None:
            motion = ml.escape_motion(self._costmap, pose, self._fp, pad=pad, objective=objective,
                                      max_drive=self.get_parameter('escape_long_drive').value,
                                      allow_turn=allow_turn)
        if motion is None:
            self.get_logger().warn(f'[{leg["name"]}] {reason}: no collision-free escape motion found.')
            self._history.append([leg['name'], 'escape', 'none found'])
            return
        kind, amount = motion
        if kind == 'turn':
            self._spot_escape_turned = True
        txt = f'turn {math.degrees(amount):.0f} deg' if kind == 'turn' else f'drive {amount:+.2f} m'
        self.get_logger().warn(f'[{leg["name"]}] {reason}: escaping with {txt} before retrying.')
        self._history.append([leg['name'], 'escape', txt])
        leg['phase'] = 'escape'
        leg['escape'] = {'kind': kind, 'amount': amount, 'start': pose, 't0': self._now_s()}

    def _escape_step(self, leg):
        """Drive the escape motion closed-loop on the localized pose; then wait and retry."""
        e, pose, twist = leg['escape'], self._pose(), Twist()
        timed_out = self._now_s() - e['t0'] > self.get_parameter('escape_timeout_sec').value
        if pose is not None and not timed_out:
            if e['kind'] == 'turn':
                err = ml.angle_diff(e['start'][2] + e['amount'], pose[2])
                if abs(err) > math.radians(2.0):
                    twist.angular.z = math.copysign(min(0.3, max(0.1, abs(err))), err)
            else:
                sx, sy, syaw = e['start']
                done = (pose[0] - sx) * math.cos(syaw) + (pose[1] - sy) * math.sin(syaw)
                if abs(e['amount'] - done) > 0.01:
                    twist.linear.x = math.copysign(0.08, e['amount'] - done)
        self._cmd_vel_pub.publish(twist)
        if twist.angular.z == 0.0 and twist.linear.x == 0.0:
            if timed_out:
                self.get_logger().warn(f'[{leg["name"]}] escape motion timed out.')
            leg['phase'] = 'wait_retry'
            leg['retry_at'] = self._now_s() + 3.0

    def _start_scan(self, leg) -> bool:
        g = self.get_parameter
        if self._spot_tracker.spot_rot_rad >= g('mission.max_scan_spot_rotation_rad').value:
            return False
        offsets = list(g('mission.scan_offsets_deg').value)
        pose = self._pose()
        if not offsets or pose is None or not ml.scan_due(pose, leg.get('last_scan'), g('mission.scan_spacing').value,
                                                          tuple(g('zones.obstacle_zone').value)):
            return False
        leg['last_scan'] = (pose[0], pose[1])
        heads = [pose[2] + math.radians(o) for o in offsets] + [pose[2]]
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
        self._goal_seq += 1
        self._cmd_vel_pub.publish(Twist())
        leg['phase'] = 'scan'
        leg['scan'] = {'heads': heads, 'k': 0, 'hold_since': None, 't0': self._now_s(), 'skipped': 0,
                       'rot0': self._spot_tracker.spot_rot_rad}
        self._history.append([leg['name'], 'scan', f'at ({pose[0]:.2f}, {pose[1]:.2f})'])
        return True

    def _scan_step(self, leg):
        self._track_spot_from_pose()
        sc, pose, twist = leg['scan'], self._pose(), Twist()
        g = self.get_parameter
        done = (sc['k'] >= len(sc['heads'])
                or self._now_s() - sc['t0'] > g('mission.scan_timeout_sec').value
                or self._spot_tracker.spot_rot_rad - sc.get('rot0', 0.0) >= math.radians(240.0))
        if not done and pose is not None:
            target = sc['heads'][sc['k']]
            if sc['hold_since'] is None and abs(ml.angle_diff(target, pose[2])) > math.radians(3.0):
                if sc.get('checked') != sc['k']:
                    sc['checked'] = sc['k']
                    if self._costmap is None or not ml.turn_in_place_safe(
                            self._costmap, pose, target, self._fp, g('mission.footprint_padding').value):
                        sc['k'] += 1                    # this heading would sweep into an obstacle: skip it
                        sc['skipped'] += 1
                        return self._cmd_vel_pub.publish(twist)
                err = ml.angle_diff(target, pose[2])
                twist.angular.z = math.copysign(min(g('mission.survey_turn_rate').value, max(0.1, abs(err))), err)
                return self._cmd_vel_pub.publish(twist)
            self._cmd_vel_pub.publish(twist)
            if sc['hold_since'] is None:
                sc['hold_since'] = self._now_s()
            elif (self._now_s() - sc['hold_since'] >= g('mission.scan_hold_sec').value
                  or sc['k'] == len(sc['heads']) - 1):
                sc['k'] += 1
                sc['hold_since'] = None
            return
        self._cmd_vel_pub.publish(twist)
        if sc['skipped']:
            self._history.append([leg['name'], 'scan_partial', f'{sc["skipped"]} heading(s) not clear'])
        leg['attempt'] -= 1          # resuming the same goal is not a new attempt
        leg['phase'] = 'send'

    def _abandon_cycles(self, leg_name: str, reason: str):
        """A leg of a later cycle failed after work was done: record it and go home
        instead of ending the whole run as FAILED (sand already deposited stays counted)."""
        c = self._cycle
        if leg_name == 'construction' and c is not None and not c.get('t_end'):
            c['result'] = f'failed: construction leg failed, sand left in the container ({reason})'
            c['t_end'] = round(self._mission_elapsed(), 1)
            why = c['result']
        else:
            why = f'cycle {len(self._cycles) + 1} not started: {leg_name} leg failed ({reason})'
        self.get_logger().warn(f'{why}; returning to the start zone.')
        self._failed_action(f'{leg_name} leg', reason)
        self._history.append(['cycle', 'failed', why])
        self._cycles_left = 0
        self._start_leg(State.RETURN)

    def _start_reverse(self, leg):
        """Drive straight to the leg's goal when it lies straight ahead or behind, instead of
        leaving it to the lattice planner (no reverse primitives: it would turn around and
        back, sweeping the 1.13 m rover through full circles over unseen ground):
          ahead:  drive forward to the goal position (the camera sees the way); the leg's
                  final turn in place then sets the heading. Used between the excavation
                  pose and the discharge pose, which face opposite ways 1.15 m apart.
          behind: turn in place to the goal heading (if that sweep is clear), then back up.
                  Backing up along an arrival heading 17 deg off left the rover 0.22 m
                  beside the goal (seed 10, E1), hence the turn first.
        Every motion is costmap-checked first; otherwise Nav2 does the leg."""
        if not leg.get('aligned') and self._goal_blocked(leg['candidates'][leg['cand']]):
            leg['cand'] = self._next_free_candidate(leg)
        pose, goal = self._pose(), leg['candidates'][leg['cand']]
        pad = self.get_parameter('mission.footprint_padding').value
        rmax = self.get_parameter('mission.reverse_max_dist').value
        dist = None
        if pose is not None and not leg.get('aligned'):
            dist = ml.forward_distance(pose, goal, max_dist=rmax)
            if dist is not None and (self._costmap is None or not ml.straight_drive_safe(
                    self._costmap, pose, dist, self._fp, pad)):
                dist = None
        if dist is None and pose is not None and not leg.get('aligned') \
                and abs(ml.angle_diff(goal[2], pose[2])) > math.radians(3.0) \
                and ml.reverse_distance((pose[0], pose[1], goal[2]), goal, max_dist=rmax) is not None \
                and self._costmap is not None and ml.turn_in_place_safe(self._costmap, pose, goal[2], self._fp, pad):
            leg['aligned'] = True
            leg['phase'] = 'reverse_align'
            leg['turn_t0'] = self._now_s()
            turn = math.degrees(ml.angle_diff(goal[2], pose[2]))
            self._history.append([leg['name'], 'align', f'{turn:+.0f} deg'])
            return
        if dist is None and pose is not None:
            dist = ml.reverse_distance(pose, goal, max_dist=rmax)
        if dist is None or self._costmap is None or not ml.straight_drive_safe(
                self._costmap, pose, dist, self._fp, pad):
            why = ('no localized pose' if pose is None else 'goal not straight ahead or behind' if dist is None
                   else 'no costmap' if self._costmap is None else 'straight sweep not clear in the costmap')
            self._history.append([leg['name'], 'direct_drive_skipped', why])
            leg['phase'] = 'send'
            return
        self.get_logger().info(f'[{leg["name"]}] driving straight {dist:+.2f} m toward the goal.')
        self._history.append([leg['name'], 'reverse' if dist < 0 else 'forward', f'{dist:+.2f} m'])
        leg['phase'] = 'reverse'
        leg['reverse'] = {'start': pose, 'dist': dist, 't0': self._now_s()}

    def _reverse_align_step(self, leg):
        goal, pose, twist = leg['candidates'][leg['cand']], self._pose(), Twist()
        timed_out = self._now_s() - leg['turn_t0'] > self.get_parameter('mission.final_turn_timeout_sec').value
        if pose is not None and not timed_out:
            err = ml.angle_diff(goal[2], pose[2])
            if abs(err) > math.radians(2.0):
                twist.angular.z = math.copysign(min(0.35, max(0.1, abs(err))), err)
        self._cmd_vel_pub.publish(twist)
        if twist.angular.z == 0.0:
            self._start_reverse(leg)

    def _drive_straight_step(self, r: dict) -> bool:
        """Drive r['dist'] m along r['start'] heading, closed-loop on the localized pose; True when done."""
        pose, twist = self._pose(), Twist()
        timed_out = self._now_s() - r['t0'] > self.get_parameter('mission.reverse_timeout_sec').value
        if pose is not None and not timed_out:
            sx, sy, syaw = r['start']
            done = (pose[0] - sx) * math.cos(syaw) + (pose[1] - sy) * math.sin(syaw)
            if abs(r['dist'] - done) > 0.02:
                twist.linear.x = math.copysign(self.get_parameter('mission.reverse_speed').value, r['dist'] - done)
        self._cmd_vel_pub.publish(twist)
        if twist.linear.x == 0.0 and timed_out:
            self._failed_action('straight drive', f'timed out ({r["dist"]:+.2f} m)')
        return twist.linear.x == 0.0

    def _reverse_step(self, leg):
        if not self._drive_straight_step(leg['reverse']):
            return
        # After the forward drive between the excavation and discharge poses only the
        # heading is left: start the final turn in place now rather than sending Nav2 a
        # goal that the final turn would cancel on the next tick. Same conditions as
        # from Nav2 (_start_final_turn), and the same arrival + zone check decides the
        # leg afterwards. A blocked goal, or no final turn needed or possible, goes to
        # Nav2 as before.
        if not self._goal_blocked(leg['candidates'][leg['cand']]):
            self._begin_navigating(leg)
            if self._start_final_turn(leg):
                return
        leg['phase'] = 'send'

    def _next_free_candidate(self, leg) -> int:
        """Next candidate with no inscribed cost under the footprint (clear margin);
        failing that, the next one the planner would accept; failing that, the next."""
        n = len(leg['candidates'])
        order = [(leg['cand'] + k) % n for k in range(1, n + 1)]
        for idx in order:
            if self._costmap is None or ml.footprint_cost_ok(self._costmap, leg['candidates'][idx], self._fp):
                return idx
        for idx in order:
            if not self._goal_blocked(leg['candidates'][idx]):
                return idx
        return order[0]

    # --------------------------------------------------------------------- fsm

    def _tick(self):
        self._track_rotation()
        if self._state not in _TERMINAL:
            why = self._guard()
            if why is not None:
                return self._stop(why)
            hit = self._monitor_geometry()
            if hit:
                self._failed_action('geometry monitor', ', '.join(hit))
                return self._arm_fault('geometry monitor', f'error:measured joints put {", ".join(hit)} closer than '
                                                           'arm.monitor_clearance')
        self._material_tick()
        if self._enabled or self._state == State.STOPPED:
            getattr(self, f'_handle_{self._state.name.lower()}')()

    def _handle_start(self):
        # Wait for the simulation + EKF (odom->base_footprint) before turning to
        # look for markers. Nav2 is NOT awaited here: its global costmap needs
        # the map frame, which only exists after the marker fix.
        try:
            self._tf_buffer.lookup_transform('odom', 'base_footprint', rclpy.time.Time())
        except TransformException:
            return
        self.get_logger().info('Mission started. Localizing from the start-zone markers...')
        self._mission_t0 = self._now_s()
        self._set_state(State.LOCALIZE)

    def _handle_localize(self):
        if self._loc_status.get('initialized') and self._pose() is not None:
            self._cmd_vel_pub.publish(Twist())
            pose = self._pose()
            self.get_logger().info(f'Localized from markers: ({pose[0]:.2f}, {pose[1]:.2f}, '
                                   f'{math.degrees(pose[2]):.0f} deg), {self._loc_status.get("fixes", 0)} fixes.')
            return self._start_survey(pose)
        if self._elapsed() > self.get_parameter('localize_timeout_sec').value:
            return self._fail('no marker fix within localize_timeout_sec')
        if self._rot_since_fix >= self.get_parameter('localize_max_rot_rad').value:
            self._cmd_vel_pub.publish(Twist())
            return self._fail('no marker fix within localize_max_rot_rad')
        # Turn in steps: rotate 1.2 s, then hold still 1.0 s. marker_localizer
        # ignores frames taken while turning (image/odometry timing errors), so
        # the pauses are when the markers are actually measured.
        twist = Twist()
        if self._elapsed() % 2.2 < 1.2:
            twist.angular.z = float(self.get_parameter('localize_spin_rate').value)
        self._cmd_vel_pub.publish(twist)

    def _start_survey(self, pose):
        heads = [math.radians(h) for h in self.get_parameter('mission.survey_headings').value]
        if not heads:
            self._reset_spot_tracker()
            return self._start_leg(State.TRAVEL_TO_EXCAVATION)
        # sweep from the end nearer the current heading
        if abs(ml.angle_diff(heads[-1], pose[2])) < abs(ml.angle_diff(heads[0], pose[2])):
            heads = heads[::-1]
        self._survey = {'heads': heads, 'k': 0, 'hold_since': None, 'rot': 0.0, 'prev_yaw': pose[2]}
        self._set_state(State.SURVEY, f'{len(heads)} headings')

    def _handle_survey(self):
        sv, pose, twist = self._survey, self._pose(), Twist()
        if pose is not None:
            sv['rot'] = sv.get('rot', 0.0) + abs(ml.angle_diff(pose[2], sv.get('prev_yaw', pose[2])))
            sv['prev_yaw'] = pose[2]
        if self._elapsed() > self.get_parameter('mission.survey_timeout_sec').value:
            self.get_logger().warn('Survey timed out; continuing with what was seen.')
            self._cmd_vel_pub.publish(twist)
            self._reset_spot_tracker()
            return self._start_leg(State.TRAVEL_TO_EXCAVATION)
        if sv.get('rot', 0.0) >= self.get_parameter('mission.survey_max_rot_rad').value:
            self.get_logger().warn('Survey rotation limit reached; continuing with what was seen.')
            self._cmd_vel_pub.publish(twist)
            self._reset_spot_tracker()
            return self._start_leg(State.TRAVEL_TO_EXCAVATION)
        if pose is None:
            return self._cmd_vel_pub.publish(twist)
        err = ml.angle_diff(sv['heads'][sv['k']], pose[2])
        if abs(err) > math.radians(3.0) and sv['hold_since'] is None:
            rate = self.get_parameter('mission.survey_turn_rate').value
            twist.angular.z = math.copysign(min(rate, max(0.1, abs(err))), err)
            return self._cmd_vel_pub.publish(twist)
        self._cmd_vel_pub.publish(twist)
        if sv['hold_since'] is None:
            sv['hold_since'] = self._now_s()
        elif self._now_s() - sv['hold_since'] >= self.get_parameter('mission.survey_hold_sec').value:
            sv['k'] += 1
            sv['hold_since'] = None
            if sv['k'] >= len(sv['heads']):
                self._history.append(['survey', 'done', f'{len(sv["heads"])} headings'])
                self._reset_spot_tracker()
                return self._start_leg(State.TRAVEL_TO_EXCAVATION)

    def _handle_travel_to_excavation(self):
        def arrived():
            self._last_dig_cand = self._leg['cand']
            if self._rot_base is None:
                self._rot_base = self._rot_since_fix
            n = len(self._cycles) + 1
            self._cycle = {'cycle': n, 't_start': round(self._mission_elapsed(), 1), 'dig_attempts': 0,
                           'scoops': 0, 'scoop_l': 0.0, 'transferred_l': 0.0, 'spilled_l': 0.0,
                           'delivered_in_target_l': 0.0, 'delivered_outside_l': 0.0, 'residue_l': 0.0,
                           'in_target': None, 'ok': False, 'result': 'digging', 'rot_start': self._rot_since_fix,
                           'restaged': False}
            self._cycles.append(self._cycle)
            self._start_position_arm()
        self._run_leg(arrived)

    # ---------------------------------------------------- 2-8: dig and transfer

    def _start_position_arm(self):
        c = self._cycle
        c['dig_attempts'] += 1
        c['dig_seq'] = c.get('dig_seq', 0) + 1
        self._cut_lip = None
        self._dig_move = None
        self._scoop_t0 = self._mission_elapsed()
        # Arrival tolerance can leave the cut-pose lip at/over the excavation zone's far
        # edge: nudge straight along the heading first (costmap-checked).
        pose = self._pose()
        if pose is not None:
            g = self.get_parameter
            fwd = g('arm.dig_lip_forward').value
            d = ml.dig_correction(pose, fwd, tuple(g('zones.excavation_zone').value),
                                  g('mission.excavation_approach').value[0] + fwd)
            if d is None:
                self._history.append(['excavation', 'reposition_skipped', 'no short drive puts the lip in the zone'])
            elif abs(d) > 0.02:
                if self._costmap is not None and ml.straight_drive_safe(
                        self._costmap, pose, d, self._fp, g('mission.footprint_padding').value):
                    self._dig_move = {'start': pose, 'dist': d, 't0': self._now_s()}
                    self._history.append(['excavation', 'reposition', f'{d:+.2f} m'])
                    self.get_logger().info(f'Cycle {c["cycle"]}: repositioning {d:+.2f} m so the bucket digs '
                                           'inside the excavation zone.')
                else:
                    self._history.append(['excavation', 'reposition_skipped', 'sweep not clear in the costmap'])
        self._set_state(State.POSITION_ARM, f'cycle {c["cycle"]}: dig pass {c["dig_attempts"]}')

    def _handle_position_arm(self):
        if self._dig_move is not None:
            if not self._drive_straight_step(self._dig_move):
                return
            self._dig_move = None
        self._arm_start(self._arm_poses('arm.dig_sequence'), 'dig')
        self._set_state(State.EXCAVATE, f'cycle {self._cycle["cycle"]}: scoop {self._cycle["scoops"] + 1}')

    def _arm_fault(self, where: str, status: str):
        """An arm/container motion failed: hold every actuator where it is and abort."""
        self._hold_actuators()
        if self._cycle is not None and not self._cycle.get('t_end'):
            self._cycle['result'] = f'failed: {where}: {status[6:]}'
            self._cycle['t_end'] = round(self._mission_elapsed(), 1)
        self._fail(f'{where}: {status[6:]}')

    def _handle_excavate(self):
        c = self._cycle
        arm = self._arm_status()
        if arm.startswith('error'):
            return self._arm_fault('excavate', arm)
        if self._cut_lip is None and self._arm_reached() >= 2:        # approach, cut reached (measured)
            self._cut_lip = (self._lip('map'), self._lip('base_footprint'))
        if arm != 'done':
            return
        absent = self._arm is None or self._arm.get('absent', False)
        lip_map, lip_base = self._cut_lip if self._cut_lip else (None, None)
        st = None if absent else self._bucket_state()
        ev = self._material.scoop(self._scoop_id(), lip_map or (float('nan'),) * 3,
                                  pose_reached=lip_map is not None and st is not None,
                                  hold_capacity_m3=st[0] if st else 0.0, t=self._mission_elapsed())
        if not ev.accepted and absent:
            ev.reason = 'arm joints not on /joint_states: nothing dug'
        elif not ev.accepted and lip_map is None:
            ev.reason = 'bucket lip not available from TF at the cut pose'
        elif not ev.accepted and st is None:
            ev.reason = 'no measured curl pose (joint states or geometry missing)'
        ev.detail['lip_base'] = [round(v, 3) for v in lip_base] if lip_base else None
        self._payload_pub.publish(Float32(data=self._material.in_bucket_m3 * 1000.0))
        if not ev.accepted:
            return self._dig_failed(ev.reason)
        c['scoop_l'] = round(c['scoop_l'] + ev.volume_m3 * 1000.0, 4)
        self.get_logger().info(f'Cycle {c["cycle"]}: scooped {ev.volume_m3 * 1e3:.3f} L (SIMULATED estimate; '
                               f'bucket holds {ev.detail["hold_l"]:.3f} L at the measured curl pose) at lip '
                               f'({ev.lip[0]:.2f}, {ev.lip[1]:.2f}, {ev.lip[2]:.3f}).')
        self._history.append(['excavation', 'scooped', f'{ev.volume_m3 * 1e3:.3f} L (simulated)'])
        self._arm_start(self._arm_poses('arm.verify_sequence'), 'verify')
        self._set_state(State.VERIFY_BUCKET_PAYLOAD, f'cycle {c["cycle"]}: lifting the loaded bucket')

    def _dig_failed(self, why: str):
        """A dig pass yielded no usable payload: retract the arm (out of the sand, stowed)
        before anything else moves, then dig again or end the cycle."""
        c = self._cycle
        self.get_logger().warn(f'Cycle {c["cycle"]}: dig pass {c["dig_attempts"]} failed: {why}')
        self._failed_action(f'cycle {c["cycle"]} dig {c["dig_attempts"]}', why)
        self._history.append(['excavation', 'dig_failed', why])
        again = c['dig_attempts'] < self.get_parameter('mission.max_dig_attempts').value
        poses = self._arm_poses('arm.verify_sequence') + self._arm_poses('arm.stow')
        self._start_stow(poses, 'redig' if again else 'dig_failed', f'retract after failed dig: {why}')

    def _handle_verify_bucket_payload(self):
        c = self._cycle
        arm = self._arm_status()
        if arm.startswith('error'):
            return self._arm_fault('verify bucket payload', arm)
        if arm != 'done':
            return
        held = self._material.in_bucket_m3        # anything the bucket could not hold already left it
        need = self.get_parameter('material.min_payload_l').value / 1000.0
        if held < need:
            return self._dig_failed(f'bucket holds {held * 1e3:.3f} L after lifting (< {need * 1e3:.2f} L)')
        c['payload_l'] = round(held * 1e3, 4)
        self._release = {'bucket': held, 'container': self._material.in_container_m3,
                         'spilled': self._material.spilled_total_m3, 't_hold': None}
        self._history.append(['transfer', 'payload_verified', f'{held * 1e3:.3f} L'])
        self._arm_start(self._arm_poses('arm.transfer_sequence'), 'transfer')
        self._set_state(State.MOVE_TO_TRANSFER, f'cycle {c["cycle"]}: {held * 1e3:.3f} L to the container')

    def _handle_move_to_transfer(self):
        arm = self._arm_status()
        if arm.startswith('error'):
            return self._arm_fault('move to transfer', arm)
        if arm != 'done':
            return
        self._arm_start(self._arm_poses('arm.pour_sequence'), 'pour')
        self._set_state(State.RELEASE_TO_CONTAINER, f'cycle {self._cycle["cycle"]}: pouring into the container')

    def _handle_release_to_container(self):
        arm = self._arm_status()
        if arm.startswith('error'):
            return self._arm_fault('release to container', arm)
        if arm != 'done':
            return
        r = self._release
        if r['t_hold'] is None:
            r['t_hold'] = self._now_s()
        if self._now_s() - r['t_hold'] < self.get_parameter('arm.pour_hold_sec').value:
            return
        self._set_state(State.VERIFY_TRANSFER)
        self._verify_transfer()

    def _handle_verify_transfer(self):
        self._verify_transfer()

    def _verify_transfer(self):
        """Bucket loss == container gain + spilled since the lift began (all booked from
        measured poses by _material_tick); then stow."""
        c, r, m = self._cycle, self._release, self._material
        loss = r['bucket'] - m.in_bucket_m3
        gain = m.in_container_m3 - r['container']
        spilled = m.spilled_total_m3 - r['spilled']
        if abs(loss - gain - spilled) > 1e-9:
            return self._fail(f'transfer bookkeeping mismatch: bucket -{loss * 1e3:.4f} L, container '
                              f'+{gain * 1e3:.4f} L, spilled {spilled * 1e3:.4f} L')
        residue = m.in_bucket_m3
        c['residue_l'] = round(c['residue_l'] + residue * 1e3, 4)
        txt = (f'{gain * 1e3:.3f} L into the container, {spilled * 1e3:.3f} L spilled, '
               f'{residue * 1e3:.3f} L left in the bucket')
        self._history.append(['transfer', 'verified', txt])
        self.get_logger().info(f'Cycle {c["cycle"]}: transfer verified: {txt} (SIMULATED estimate).')
        if gain <= mm.MaterialModel.EPS:
            self._failed_action(f'cycle {c["cycle"]} transfer', 'no sand reached the container')
        else:
            c['scoops'] += 1          # scoops whose sand reached the container (partial included)
            if residue > self.get_parameter('material.transfer_residue_max').value * r['bucket']:
                self._history.append(['transfer', 'partial',
                                      f'{residue / r["bucket"] * 100:.0f} % stayed in the bucket'])
        self._scoop_durations.append(self._mission_elapsed() - self._scoop_t0)
        then = 'policy'
        if gain <= mm.MaterialModel.EPS:          # counts as a failed dig pass
            then = 'redig' if c['dig_attempts'] < self.get_parameter('mission.max_dig_attempts').value \
                else 'dig_failed'
        self._start_stow(self._arm_poses('arm.stow_sequence'), then, 'transfer done')

    def _start_stow(self, poses: list, then: str, note: str = ''):
        self._stow_next = then
        self._arm_start(poses, 'stow')
        self._set_state(State.STOW_ARM, note)

    def _handle_stow_arm(self):
        c = self._cycle
        arm = self._arm_status()
        if arm.startswith('error'):
            return self._arm_fault('stow arm', arm)
        if arm != 'done':
            return
        then, self._stow_next = self._stow_next, None
        if then == 'redig':
            return self._start_position_arm()
        if then == 'policy':
            g = self.get_parameter
            est = max(self._scoop_durations + [g('mission.scoop_estimate_sec').value])
            done = [x['duration_sec'] for x in self._cycles if x.get('ok') and 'duration_sec' in x]
            more, why = ml.another_scoop(c['scoops'], int(g('mission.scoops_per_trip').value),
                                         self._material.container_room_m3, self._material.p.scoop_fill_m3,
                                         len([x for x in self._cycles if x.get('ok')]), self._mission_elapsed(),
                                         g('mission.time_budget_sec').value, est,
                                         max(done + [g('mission.first_cycle_estimate_sec').value]),
                                         g('mission.return_reserve_sec').value)
            self._history.append(['excavation', 'another_scoop' if more else 'drive_off', why])
            if more:
                c['dig_attempts'] = 0
                return self._start_position_arm()
        if self._material.in_container_m3 > mm.MaterialModel.EPS:
            return self._start_leg(State.TRAVEL_TO_CONSTRUCTION, reverse_first=True)
        # nothing on board: the cycle failed
        c['result'] = 'failed: no sand in the container'
        c['t_end'] = round(self._mission_elapsed(), 1)
        self._cycles_left = 0
        self._history.append(['cycle', 'failed', c['result']])
        self._start_leg(State.RETURN)

    # ----------------------------------------------- 9-12: carry and discharge

    def _handle_travel_to_construction(self):
        def arrived():
            self._pos = {'t0': self._now_s(), 'move': None, 'corrected': False}
            self._set_state(State.POSITION_FOR_DISCHARGE, f'cycle {self._cycle["cycle"]}')
        self._run_leg(arrived)

    def _drop_point(self):
        pose = self._pose()
        if pose is None:
            return None, None
        return pose, ml.gate_drop_point(pose, self._gate_hinge_x,
                                        self.get_parameter('mission.discharge_drop_offset').value)

    def _handle_position_for_discharge(self):
        c, p, g = self._cycle, self._pos, self.get_parameter
        if p['move'] is not None:
            if not self._drive_straight_step(p['move']):
                return
            p['move'] = None
        pose, drop = self._drop_point()
        margin_req = g('mission.discharge_margin').value
        if drop is not None and self._material.target_margin(*drop) >= margin_req:
            c['drop_xy'] = [round(v, 3) for v in drop]
            self._history.append(['discharge', 'positioned', f'drop point ({drop[0]:.2f}, {drop[1]:.2f}), '
                                  f'{self._material.target_margin(*drop):.2f} m inside the target'])
            return self._start_discharge()
        timed_out = self._elapsed() > g('mission.position_timeout_sec').value
        if drop is None and not timed_out:
            return
        if drop is not None and not p['corrected'] and not timed_out:
            p['corrected'] = True
            mp = self._material.p
            d = ml.discharge_correction(pose, drop, mp.berm_target_xy, mp.berm_target_size, margin_req,
                                        max_drive=g('mission.discharge_correction_max').value)
            if d is not None and abs(d) > 0.01 and self._costmap is not None and ml.straight_drive_safe(
                    self._costmap, pose, d, self._fp, g('mission.footprint_padding').value):
                p['move'] = {'start': pose, 'dist': d, 't0': self._now_s()}
                self._history.append(['discharge', 'correct', f'{d:+.2f} m'])
                return
        why = ('no localized pose' if drop is None else
               f'drop point ({drop[0]:.2f}, {drop[1]:.2f}) is {self._material.target_margin(*drop):+.2f} m from the '
               f'target edge (need >= {margin_req:.2f} m inside)')
        if not c['restaged']:
            c['restaged'] = True
            self._history.append(['discharge', 'restage', why])
            return self._start_leg(State.TRAVEL_TO_CONSTRUCTION)
        self._end_cycle_without_discharge(f'not positioned for discharge: {why}')

    def _end_cycle_without_discharge(self, why: str):
        c = self._cycle
        c['result'] = f'failed: {why} (load kept in the container)'
        c['t_end'] = round(self._mission_elapsed(), 1)
        self._cycles_left = 0
        self._failed_action(f'cycle {c["cycle"]} discharge', why)
        self._history.append(['cycle', 'failed', c['result']])
        self._start_leg(State.RETURN)

    def _start_discharge(self):
        self._dis = {'phase': 'open', 't0': self._now_s(), 'set': 0.0, 'before': self._material.in_container_m3,
                     'in0': self._material.deposited_in_target_m3, 'out0': self._material.deposited_outside_target_m3,
                     'sp0': self._material.spilled_total_m3, 'failure': None, 'best': 0.0, 't_best': self._now_s(),
                     't_last': self._now_s(), 'result': None}
        self._mech_active = True
        self._set_state(State.DISCHARGE, f'cycle {self._cycle["cycle"]}: {self._dis["before"] * 1e3:.2f} L on board')

    def _handle_discharge(self):
        d, g, m = self._dis, self.get_parameter, self._material
        now = self._now_s()
        dt, d['t_last'] = now - d['t_last'], now
        phase_t = now - d['t0']

        def go(phase, failure=None):
            d['phase'], d['t0'] = phase, now
            if failure and d['failure'] is None:
                d['failure'] = failure
                self._failed_action(f'cycle {self._cycle["cycle"]} discharge', failure)
                self.get_logger().warn(f'Discharge: {failure}')

        if not self._mech_present():
            return self._arm_fault('discharge', 'error:gate/plate joints not on /joint_states')
        plate = self._joint_pos['pusher_joint']
        if d['phase'] == 'open':
            self._mech_cmd('gate_joint', g('container.gate_open').value)
            if self._gate_open():
                m.discharge_start(f'cycle{self._cycle["cycle"]}')
                return go('push')
            if phase_t > g('container.gate_timeout_sec').value:
                return go('close', f'gate did not open (measured {self._joint_pos["gate_joint"]:.2f} rad)')
            return
        if d['phase'] == 'push':
            gate_ok = self._gate_open()
            pose, drop = self._drop_point()
            if drop is not None:
                m.discharge_update(gate_ok, plate, drop, t=self._mission_elapsed())
            stroke = g('container.pusher_stroke').value
            if not gate_ok:          # interlock: never push against a gate not measured open
                self._mech_cmd('gate_joint', g('container.gate_open').value)
                if phase_t > g('container.pusher_timeout_sec').value:
                    return go('retract', 'gate not open during the push '
                                         f'(measured {self._joint_pos["gate_joint"]:.2f} rad)')
                return
            if d['set'] - plate <= g('container.pusher_lag_max').value:
                d['set'] = min(stroke, d['set'] + g('container.pusher_speed').value * dt)
            self._mech_cmd('pusher_joint', d['set'])
            if plate > d['best'] + 0.001:
                d['best'], d['t_best'] = plate, now
            if d['set'] >= stroke and plate >= stroke - g('container.pusher_tolerance').value:
                # end of stroke: dwell so the measured travel settles (what is booked)
                d.setdefault('t_end', now)
                if now - d['t_end'] >= g('container.pusher_dwell_sec').value:
                    return go('retract')
                return
            if now - d['t_best'] > g('container.pusher_stall_sec').value:
                return go('retract', f'plate stalled at {plate:.3f} m of {stroke:.2f} m')
            if phase_t > g('container.pusher_timeout_sec').value:
                return go('retract', f'plate stroke timed out at {plate:.3f} m')
            return
        if d['phase'] == 'retract':
            self._mech_cmd('pusher_joint', 0.0)
            if self._plate_home():
                return go('close')
            if phase_t > g('container.pusher_timeout_sec').value:
                return self._arm_fault('discharge', f'error:plate did not return home ({plate:.3f} m): '
                                                    'gate cannot close')
            return
        if d['phase'] == 'close':
            if not self._plate_home():                 # interlock: plate first
                self._mech_cmd('pusher_joint', 0.0)
                return
            self._mech_cmd('gate_joint', 0.0)
            if self._gate_closed():
                d['result'] = m.discharge_end()
                self._mech_active = False
                self._set_state(State.VERIFY_DELIVERY)
                return self._verify_delivery()
            if phase_t > g('container.gate_timeout_sec').value:
                return self._arm_fault('discharge',
                                       f'error:gate did not close ({self._joint_pos["gate_joint"]:.2f} rad)')

    def _dump_in_progress(self) -> bool:
        return self._state in (State.DISCHARGE, State.VERIFY_DELIVERY)

    def _handle_verify_delivery(self):
        self._verify_delivery()

    def _verify_delivery(self):
        """Delivered + left in the container == container load before the discharge; then
        the next cycle or the return."""
        c, d, m = self._cycle, self._dis, self._material
        res = d['result'] or {'out': 0.0}
        in_t = m.deposited_in_target_m3 - d['in0']
        out_t = m.deposited_outside_target_m3 - d['out0']
        spilled = m.spilled_total_m3 - d['sp0']
        if abs(d['before'] - (in_t + out_t + spilled + m.in_container_m3)) > 1e-9 or \
                abs(res['out'] - (in_t + out_t + spilled)) > 1e-9:
            return self._fail(f'delivery bookkeeping mismatch: before {d["before"] * 1e3:.4f} L, in target '
                              f'{in_t * 1e3:.4f}, outside {out_t * 1e3:.4f}, spilled {spilled * 1e3:.4f}, '
                              f'left {m.in_container_m3 * 1e3:.4f}')
        c['delivered_in_target_l'] = round(in_t * 1e3, 4)
        c['delivered_outside_l'] = round((out_t + spilled) * 1e3, 4)
        c['container_left_l'] = round(m.in_container_m3 * 1e3, 4)
        c['in_target'] = in_t > mm.MaterialModel.EPS
        c['ok'] = c['in_target'] and d['failure'] is None
        c['t_end'] = round(self._mission_elapsed(), 1)
        c['result'] = ('ok: delivered in the berm target' if c['ok'] else
                       f'failed: {d["failure"]}' if d['failure'] else 'delivered OUTSIDE the berm target')
        txt = (f'{in_t * 1e3:.3f} L in the target, {(out_t + spilled) * 1e3:.3f} L outside, '
               f'{m.in_container_m3 * 1e3:.3f} L left in the container')
        self.get_logger().info(f'Cycle {c["cycle"]}: delivery verified: {txt} (SIMULATED estimate); {c["result"]}.')
        self._history.append(['discharge', 'delivered', txt])
        self._container_pub.publish(Float32(data=m.in_container_m3 * 1000.0))
        self._end_cycle()

    def _end_cycle(self):
        c = self._cycle
        # a later cycle also pays for driving back: time it from the previous cycle's end
        prev = [x['t_end'] for x in self._cycles[:-1] if 't_end' in x]
        c['duration_sec'] = round(c['t_end'] - (prev[-1] if prev else c['t_start']), 1)
        if not c['ok']:
            self._cycles_left = 0
            self._history.append(['cycle', 'failed', c['result']])
            return self._start_leg(State.RETURN)
        durations = [x['duration_sec'] for x in self._cycles if x.get('ok')]
        estimate = max(durations + [0.0])
        if len(self._cycles) == 1:     # the first cycle had no drive back; allow for it
            estimate = max(estimate, self.get_parameter('mission.first_cycle_estimate_sec').value)
        self._rot_at_cycle_end.append(self._rot_since_fix)
        k = self.get_parameter('mission.drift_per_rad').value
        # rotation per cycle, end to end; the first cycle (which also crossed the obstacle
        # zone) only from its arrival in the excavation zone, + pi for turning back to dig
        rot_cycles = [b - a for a, b in zip(self._rot_at_cycle_end, self._rot_at_cycle_end[1:]) if b >= a]
        if not rot_cycles and self._rot_since_fix >= c.get('rot_start', 0.0):
            rot_cycles = [self._rot_since_fix - c.get('rot_start', 0.0) + math.pi]
        per_cycle = k * max(rot_cycles) if rot_cycles else 0.0
        c['drift_estimate_m'] = round(self._drift_estimate(), 3)
        more, why = ml.another_cycle(len(self._cycles), self._max_cycles, self._mission_elapsed(),
                                     self.get_parameter('mission.time_budget_sec').value, estimate,
                                     self.get_parameter('mission.return_reserve_sec').value,
                                     drift_now=self._drift_estimate(), drift_per_cycle=per_cycle,
                                     drift_max=self.get_parameter('mission.drift_max').value)
        self._cycles_left = self._max_cycles - len(self._cycles) if more else 0
        self._history.append(['cycle', 'next' if more else 'stop', why])
        self.get_logger().info(f'Cycle {c["cycle"]} done in {c["duration_sec"]:.0f} s; '
                               f'{"another cycle" if more else "returning"}: {why}')
        if more:
            return self._start_leg(State.TRAVEL_TO_EXCAVATION, reverse_first=True)
        self._start_leg(State.RETURN)

    def _handle_return(self):
        def arrived():
            self._set_state(State.COMPLETE, 'all legs verified')
        self._run_leg(arrived)

    def _log_summary(self):
        if self._summary_logged:
            return
        self._summary_logged = True
        s = self._run_summary()
        m = s['material']
        self.get_logger().info(
            f'RUN SUMMARY ({self._state.value}): {s["run_time_sec"]:.0f} s of {s["time_budget_sec"]:.0f} s; '
            f'cycles ok {s["cycles_ok"]}/{s["cycles_started"]}; SIMULATED sand: collected {m["collected_l"]:.2f} L, '
            f'in berm target {m["deposited_in_target_l"]:.2f} L, outside {m["deposited_outside_target_l"]:.2f} L, '
            f'spilled {m["spilled_total_l"]:.2f} L, left in bucket {m["in_bucket_l"]:.2f} L / container '
            f'{m["in_container_l"]:.2f} L (conservation {"ok" if m["conservation_ok"] else "VIOLATED"}); '
            f'BCP-mass estimate {s["bcp_mass_estimate"]}; '
            f'failed actions {len(s["failed_actions"])}')
        self._publish_status('final summary')

    def _handle_complete(self):
        if self._elapsed() < 0.15:
            self.get_logger().info(f'Mission complete. Legs: {self._history}')
        self._log_summary()

    def _handle_failed(self):
        self._cmd_vel_pub.publish(Twist())
        self._log_summary()

    def _handle_stopped(self):
        # zero velocity for a few seconds (covers Nav2's controller and smoother still
        # publishing after the cancel), then stay silent so judges' teleop is not fought
        if self._elapsed() <= self.get_parameter('stop_zero_cmd_sec').value:
            self._cmd_vel_pub.publish(Twist())
        self._log_summary()


def main():
    rclpy.init()
    node = MissionStateMachine()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
