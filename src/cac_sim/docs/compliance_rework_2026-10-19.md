# Compliance rework — implementation log (2026-10-19)

Branch `compliance_rework`, created from `navigation_simulation` @ `0afa2c0` (clean).
Nothing committed or pushed. Authorized scope: the front JCB-style arm with the open
bucket (O1), the onboard container lengthened with a rear gate and a push plate (C),
streamed coordinated arm motion, a corrected material model, and the explicit
dig → transfer → stow → transport → rear-gate discharge workflow. These are
**simulation design choices**, not mechanical-team approvals.

## P0 — Safety and evaluation isolation

- `/mission/stop` (std_msgs/Empty topic and std_srvs/Trigger service): latched,
  idempotent; cancels the Nav2 goal, zero velocity (3 s, then silent so judges can
  teleop), holds arm/gate/plate at their **measured** positions → `STOPPED`. Works with
  `autonomy:=false`. Rulebook Construction Protocol 12.
- Deadline (`mission.time_budget_sec` after the run started): the same, except a
  `DISCHARGE` already in progress may finish within `deadline_dump_grace_sec` (45 s).
  Rulebook Mission Conclusion 1.
- A Nav2 goal accepted after it was superseded (stop, scan stop, timeout) is now
  cancelled; before, it was only ignored and could keep driving.
- `obstacle_spawner` (publishes `/arena/ground_truth_obstacles`) starts only with
  `eval:=true`. No autonomy module read it before either (audit S4/S5); a test now
  keeps it that way.
- Not changed (existing behaviour, flagged in the audit): the mission still publishes
  `/cmd_vel` directly for its own turns/drives, bypassing Nav2's collision monitor.
- Tests: `test_mission_stop.py` (11), `test_eval_isolation.py` (3).

## P1 — Shared arm geometry and payload retention

`cac_sim/arm_geometry.py` (ROS-free): FK of every link from the expanded URDF (revolute
and prismatic), volume-sampled contact checks for the moving parts (arm, gate, plate)
against every other part, container interior from the panel names, bucket retention
(URDF bucket interior in 5 mm cells, free surface tilted up to a 30° repose), dense
joint-space path checks. Used by the tests and, at run time, by the mission.

Verification against the URDF (`test_arm_geometry.py`): FK matches an independent
planar model at 5 poses (< 1 mm); container interior = xacro; contacts, ground and
spills are actually reported for known-bad cases; retention is 0 upside down and
monotonic in tilt.

Corrections to the feasibility review, from the URDF-derived geometry:
- Bucket interior: the back plate's inner face is at x = 0.005 (not 0.01), so the
  struck volume is 1.23 L and the bucket holds at most **0.613 L** (review: 0.567 L);
  0.473 L at the curl pose (review: 0.438 L).
- The review's pour pose (bucket 3.338) keeps 0.021 L = **6 %** of the 0.35 L scoop,
  above the 5 % transfer criterion. The pour bucket angle is now **3.14**: keeps 0 L,
  still releases entirely over the container (x 0.03–0.11 m, z ≥ 1.04 m), residue only
  appears above ~3.3, leaving 0.15 rad for tracking error.

Independent re-verification of the O1 path on the final URDF (container lengthened,
0.10 m walls, gate closed, plate home), 0.01 rad / 1 cm, design load 0.35 L:

| Segment | Samples | Contacts | Ground | Spills | Min hold (L) |
|---|---|---|---|---|---|
| stow → approach → cut → curl | 357 | 0 | 0 (bucket ≥ −3 cm only while cutting) | – | – |
| curl → approach (loaded) | 56 | 0 | 0 | 0 | 0.473 |
| approach → W1…W4 (loaded) | 332 | 0 | 0 | 0 | 0.567 |
| W4 → pour | 132 | 0 | 0 | 0 | 0.462 (outside the container) |
| pour → W4…W1 → approach → stow | 673 | 0 | 0 | – | – |

Margins: from the lift to the pour and back every part keeps ≥ 2.5 cm; the only spot
under 2 cm is the boom passing the chassis front at the (unchanged) cut/curl pose.
12 randomized ±0.03 rad per-waypoint tracking-error trials: 0 contacts, 0 spills,
0 pours outside the container, at both 0.35 L and 0.40 L. Arm height ≤ 1.75 m and the
CoG (with the loaded bucket) stays ≥ 0.2 m inside the axles over the whole sequence
(`test_arm_sweep.py`). **Limits adopted: boom −1.50 (was −0.20), bucket 4.70 (was 3.20),
stick unchanged.**

Finding: within the joint limits the arm cannot reach the container walls, gate or plate
at all (the stick cannot point back and down); `test_container.py` checks this over a
joint-space grid.

## P2 — Container and discharge mechanism

- Container x −0.45…0.25 (was −0.10…0.25), walls 0.10 m (was 0.15); rear wall replaced
  by `gate_joint` (revolute, hinge on the wall tops, 0…1.50 rad, opened to 1.40);
  `pusher_joint` (prismatic, 0…0.65 m, plate 0.39 × 0.085 m, 1.5 cm from the front wall
  at home). Usable volume 27.5 L.
- Electronics moved inside the chassis body (mass/inertia only; ASSUMPTION about the
  real chassis; E-stop not modelled). Mass 50.55 → 51.75 kg (+0.4 gate, +0.8 plate).
- Controllers: generic `position_controller` macro; gate PID 10/1/0.5 (20 N·m), plate
  400/20/30 (150 N); bridged `/container/<joint>/cmd`.
- Checks (`test_container.py`): gate swing 0–1.5 rad clears every part; plate stroke
  clears everything with the gate open; the plate would reach a **closed** gate in the
  last ~1 cm of its stroke → interlocks in the mission (plate only with the gate measured
  open; gate closes only with the plate measured home); capacity = URDF; controllers ↔
  bridge ↔ mission topics; URDF→SDF keeps both joints.
- Completion conditions (`arm_params.yaml` `container:`): gate open ≥ 1.20 rad measured
  (8 s), closed ≤ 0.05 rad (8 s); plate within 1 cm of full stroke then held 1 s; stall =
  no 1 mm progress for 5 s; 25 s timeout.

## P3 — Material accounting

`material_model.py` rewritten: compartments bucket / container / delivered in target /
delivered outside target / spilled per zone (incl. `robot` for container overflow);
conservation checked after every booking. Scoop limited by the bucket's holding capacity
at the measured curl pose and a 0.35 L design estimate (was a flat 0.946 L). Bucket →
container only when every open-face point is over the container interior above the rim;
otherwise spilled where the bucket is. Discharge only through a measured-open gate, in
proportion to measured plate travel over the last 0.15 m (97 % efficiency; the 3 %
residue stays in the container), landing at the measured drop point. Berm target is a
0.9 × 1.25 m rectangle at the previously used (assumed) centre (4.0, 0).
Tests: `test_material_model.py` (24, incl. 200 randomized event sequences).
Bug found by the tests and fixed: the transfer event was recorded before the overflow was
booked, raising a false conservation violation.

## P4 — Mission state machine

States 1–12 implemented as specified (see README "Mission state machine"), plus the
global guards. In-step streaming at 20 Hz (0.5 rad/s on the furthest joint, waits while
any joint lags > 0.03 rad, aborts > 0.12 rad or past 2× planned time + 10 s). Runtime
geometry monitor at 0.5 cm on the measured joints. Discharge pose (3.50, 0, 180°): the
rover faces away from the berm; between the excavation and discharge poses it drives
straight and turns in place (costmap-checked), Nav2 otherwise. Failed transfers count as
failed dig passes; scoops-per-trip policy keeps time for two full cycles.
Tests: `test_mission_cycles.py` (29), `test_mission_logic.py` (28).

## P5 — Validation

- `colcon build --packages-select cac_sim`: builds (git clone, symlink install; frozen
  workspace `~/MOVIS/suite_results/ws_compliance_rework_smoke`, copy install).
- `python3 -m pytest test/`: **157 passed** (baseline 93). flake8 (pyflakes errors,
  E9, 120 columns) clean on the changed files.
- Fix found while testing: `test_crater_detector.py` never stopped its node's tf
  listener spin thread; with the new test files it was finalized after
  `rclpy.shutdown()` and printed an InvalidHandle traceback at exit. The fixture now
  stops the thread first.

**One bounded Gazebo smoke test** (frozen copy of this tree, `randomize:=false seed:=42`,
autonomy on, headless, `tools/gt_monitor.py` as ground-truth observer; hard cap 14.5 min):
finished in 8 min 18 s wall, **mission COMPLETE**, 461 s of the 600 s budget.

| Item | Result |
|---|---|
| Cycles | 2 started; cycle 1 ok (2 scoops, 0.679 L in the target); cycle 2 one scoop, plate stopped 1.4 cm short (below) |
| Transfers | 3/3 verified: 0.350 L into the container each, 0 spilled, 0 left in the bucket |
| Delivered (SIMULATED) | 1.006 L in the berm target, 0 outside, 0 spilled, 0.044 L residue in the container; conservation ok |
| Ground truth | every leg in its zone; every scoop lip in the excavation zone and both drop points in the target on the Gazebo pose; no wall/boulder contact (min wall 0.24 m) |
| Arm streaming | max tracking error 0.025–0.044 rad per motion (0.038 loaded); never reached the 0.12 abort; geometry monitor never tripped; transfer 10.9 s, stow 18 s, dig 7.2 s |
| Direct drives | excavation ↔ discharge: forward 1.14–1.34 m + turn in place; Nav2 confirmed arrival |
| Discharge | cycle 1: gate open → plate full stroke → home → gate closed in 16 s. Cycle 2: **plate stopped at 0.636 of 0.65 m**, stroke timeout (25 s) → partial booked (0.327 of 0.340 L), retract, gate closed, cycling stopped, mission returned |
| Scoop policy | cycle 2 took one scoop: a second would not leave time for the return reserve |

Not explained by this run (need further Gazebo work, not done — one run was authorized):
- **Plate shortfall in cycle 2** (it reached full stroke in cycle 1). No self-collision in
  the SDF; the gate stayed measured-open. Suspect the plate PID (P 400 N/m, integral capped
  at 20 N) against an unidentified ~25 N resistance near the joint limit. Next: a
  mechanism-only run logging gate/plate joint states; then tune (e.g. a larger integral
  cap) and re-test. The handling of the fault was as designed.
- **Localization error up to 0.47 m** (mean 0.31 m; ground truth ~0.4 m to the side of the
  believed pose from the first excavation arrival on, i.e. before any new motion). The
  localizer is unchanged; earlier validation saw ≤ 0.24 m. By ground truth the second drop
  point was 0.23 m from the target's side edge. More consequential now that delivery
  depends on the drop point.
- 44 crater cells marked in a layout without craters (detector unchanged).
- Shutdown: Python nodes exit with code 1 on SIGINT (after COMPLETE; existing behaviour).

## Unverified / open

- Real actuator ranges (boom ~160°, bucket ~275°), gate/plate hardware, electronics
  space in the chassis, real container dimensions — mechanical team.
- Berm target position/orientation — organizers.
- Retention, scoop volume and discharge efficiency are models/assumptions.
- Gazebo tracking under load beyond the single smoke run; plate jamming cannot be
  simulated (rigid sand).
- Drift budget: two half-turns per cycle allow about two cycles per run.

## Validation phase 2 (2026-10-19, later)

### Mechanism-only Gazebo test (`tools/mechanism_check.py`, rover stationary)

Reproduced the plate shortfall: in 4 of 5 repetitions of the mission's discharge sequence
the plate stopped at 0.6276 m (2.24 cm short of 0.65) after a 6 s dwell; only the first
reached the stroke. Measured commanded vs. measured plate position:

| Evidence | Finding |
|---|---|
| First push vs. later pushes | first tracked within 2–4 mm; every later push lagged a constant ~4.5–5 cm, then crept at ~1.5 mm/s |
| Steady state at fixed setpoints (0.30 … 0.65 m) | 3.1 → 0.2 cm short, i.e. everywhere in the stroke, not only at the joint limit |
| Plate pushed with the gate CLOSED | same lag; reached 0.624 → **no collision** (Gazebo does not self-collide the model) |
| Retract (step to 0) | 3.1 s: limited by the joint's 0.2 m/s velocity limit |

**Cause: integral windup against the hard stop.** The retract (≈3 s of large error) winds
the PID integral to its −20 N cap; home (0) is also the joint's lower limit, so the stop
holds the plate at zero error and the integral never unwinds; the next push needs
p·e = 20 N, i.e. 5 cm of lag (p = 400 N/m), unwinding at only i·e ≈ 1 N/s. Not joint
limits, not collision, not geometry (the first push reaches the stroke).

**Fix (one parameter):** no integral term on the plate controller (`rover.urdf.xacro`:
i 20 → 0, i_lim 20 → 0). The simulated plate carries no static load, so P-D tracks to zero
error. **Regression test:** `test_container.py::test_plate_reaches_full_stroke_on_every_discharge`
runs gz-math's PID (with the joint's velocity limit and hard stops) through push → retract
→ push → retract → push: it fails on the old gains (0.65, 0.624, 0.624) and passes on the new.
**Re-test in Gazebo** (frozen `ws_compliance_rework_v2`): all 5 pushes end at 0.6498 m
(0.2 mm); steady error 0.2 mm at every setpoint; after full, partial (0.40 m) and
interrupted (0.58 m) pushes the plate returned home in 2.0–3.2 s and the gate closed in
1.4 s, every time. The gate controller was left unchanged (opened to 1.40 rad 10/10).
Note: with the gate closed Gazebo lets the plate pass through it — the mission's
interlock is the only protection in simulation.

### Localization (0.47 m in the first smoke run)

Separated from the first smoke run's per-sample log: the error is a **constant heading
bias of −3.4 … −4.9°** (believed − true) present from the first sample after the survey
and roughly constant afterwards; position error grows linearly with distance driven
(0.36 m after 5.5 m ≈ 4°). Ground truth is self-consistent (the true track's slope equals
the true heading). map→odom from the initial fix was correct (−3.599, −0.001, −0.0° vs.
spawn −3.60, 0, 0°), so the bias entered after it.

| Test (Gazebo, this phase) | Result |
|---|---|
| `heading_check.py`: ~2000° of mission-pattern turns, autonomy off | EKF odom yaw within 0.5° of ground truth; own gyro integration within 0.45°; 0 /imu gaps; 0 EKF stalls |
| `odom_trace.py`: real mission start, LOCALIZE → first transfers | EKF − truth ≤ 1.8° transient, ~0.3° steady; map→odom 0.08°; every used marker candidate within 0.2° of truth |
| `ekf_stall_test.py`: EKF frozen (SIGSTOP) 0.2 / 0.5 / 1.0 s mid-turn | heading lost 0.05 / 0.07 / 0.8° (the first run had one 0.146 s stall) |

**Not reproduced; cause unresolved.** Ruled out as the explanation: gyro/EKF integration,
IMU dropouts, and an EKF stall of the logged length (the SIGSTOP test freezes the whole
process; a stall with the subscription threads alive and the 10-deep queue overflowing was
not tested). Not excluded: a bad map→odom update during the first run's survey — that run
did not log candidates (the monitor started 15 s late) or map→odom. Single-marker
candidates do flip by 12–15° (seen in the trace) but are rejected after the initial fix.
**Nothing was changed to compensate.** The final smoke run logs map→odom, every candidate
and EKF − truth from the start.

### Crater detector (44 false cells in the first smoke run)

| Test (`crater_false_test.py`, no craters, rover stationary unless noted) | False cells |
|---|---|
| control, 40 s | 0 |
| mission arm motions ×2 in front of the camera | 0 |
| visualizer dig-mark discs 0.8–1.0 m ahead | 0 |
| visualizer berm-pile cone 1.5 m ahead | 0 (1801 frames, 0 below-plane hits) |
| driven to x 2.35 / 2.9 / 3.5 facing the east wall, turn-around | 1, at (4.525, 0.525): the band containing the east wall's base (inner face x = 4.50), outside the drivable interior |

The first run's 44 cells were not saved with positions, so they cannot be attributed; from
the log they appeared in two bursts, both with the rover in the excavation zone facing
east (wall in view). `gt_monitor.py` now saves false-cell positions. The detector was not
changed. Detection variability (`crater_view_test.py`, seed 12 `crater_2`, 5.9 cm deep):
35 % of its cells mapped from 2.0 m, 66 % from 1.5 and 1.0 m, 0 false cells — view
geometry, as in the earlier validation (8–62 % depending on the route).

### Corrected end-to-end smoke run (frozen `ws_compliance_rework_v3` = this tree)

`randomize:=false seed:=42`, autonomy on, headless, warm-up 3 s; `gt_monitor.py` and
`odom_trace.py` from the start; 13 min 38 s wall (cap 15 min). **Mission COMPLETE**, 459 s of
the 600 s budget, 0 failed actions.

| Check | Result |
|---|---|
| Cycles | 2 / 2 ok (2 scoops + 1 scoop); third not started: drift budget (0.13 m + 0.09 m/cycle > 0.15 m) |
| Bucket → container | 3/3 verified: 0.350 L each, 0 spilled, 0 left in the bucket |
| Discharge | both full strokes, no stall/timeout; delivered 0.678 L and 0.360 L (= 97 % of the load incl. the 0.022 L residue carried over) |
| Conservation | collected 1.050 L = 1.0385 in target + 0.0115 in container + 0 bucket + 0 spilled; conservation_ok |
| Ground truth | every leg in its zone; both scoop lips in the excavation zone; no wall/boulder contact (min wall 0.23 m) |
| Localization | error mean 0.058 m, max 0.155 m; EKF − truth median 0.30°, max 1.76°; map→odom yaw ≤ 0.07°; 0 /imu gaps, 0 EKF stalls; used marker candidates ≤ 6.1 cm from truth |
| Arm streaming | max tracking error 0.044 rad (stow), 0.038 loaded; no abort, no monitor trip |

Drop position (the modelled gate drop point, 0.50 m behind base_footprint, placed on the
ground-truth pose) in the berm-target frame (centre (4.0, 0), 0.9 × 1.25 m, ASSUMED placement):

| Discharge | Believed drop | True drop | Target-frame error | Margin to nearest edge | Belief − truth |
|---|---|---|---|---|---|
| cycle 1 | (3.992, 0.027) | (4.046, 0.048) | (+0.046, +0.048) m, 0.066 m | 0.404 m | 0.058 m |
| cycle 2 | (3.989, −0.064) | (4.080, −0.047) | (+0.080, −0.047) m, 0.093 m | 0.370 m | 0.093 m |

These are positions of the modelled drop point, not of sand (none moves). The heading bias
of the first smoke run did not recur.

False crater cells: 27, **all in the band within 10 cm of the east wall (x 4.425–4.475,
|y| ≤ 0.68) or just beyond the west wall (x −4.625)** — the wall-base artifact found in the
stationary test. None in the drivable interior away from the walls; the 0.11 m keep-out band
plus padding already covers the east-wall cells. Not fixed (would mean using the known
arena bounds in the detector — a design decision).
