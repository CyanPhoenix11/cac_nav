# Rover Hardware Parameters & Velocity Kinematics Reference

Reference guide to all hardcoded rover hardware values, downstream sensor/geometry assumptions, and how linear and angular velocities are calculated and estimated across `cac_sim` (verified against the source tree on `2026-12-07`).

See also: [`hardware_interfaces.md`](hardware_interfaces.md) (ROS topic/TF contract for physical drivers) and [`urdf_launch_comm_audit_2026-11-04.md`](urdf_launch_comm_audit_2026-11-04.md).

---

## 1. Hardcoded Rover Hardware Values

### 1.1 Chassis, Footprint & Mass

| Item | Value(s) | Source(s) |
|---|---|---|
| `rover` chassis box & clearance | `0.90 × 0.50 × 0.20 m`, underside clearance `0.20 m` (`base_z = 0.30 m`), mass `26.0 kg` | [`urdf/rover_properties.xacro`](../urdf/rover_properties.xacro) |
| `rover` internal electronics bay | `x: -0.44..-0.13 m`, `width: 0.44 m`, `height: 0.18 m`, mass `6.0 kg` (assumed) | [`urdf/rover_properties.xacro`](../urdf/rover_properties.xacro) |
| `rover` footprint (`front`, `rear`, `half_width`) | `0.66 m`, `0.47 m`, `0.37 m` (`[[0.66, 0.37], [0.66, -0.37], [-0.47, -0.37], [-0.47, 0.37]]`) | **Duplicated in 4 places:** [`config/arena_params.yaml`](../config/arena_params.yaml), [`config/nav2_params.yaml`](../config/nav2_params.yaml), [`cac_sim/bringup.py`](../cac_sim/bringup.py), [`cac_sim/mission_state_machine.py`](../cac_sim/mission_state_machine.py) |
| `rover` footprint padding | `0.06 m` in YAML/Nav2 (`0.02 m` fallback default in `mission_state_machine.py`) | [`config/arena_params.yaml`](../config/arena_params.yaml), [`config/nav2_params.yaml`](../config/nav2_params.yaml), [`cac_sim/mission_state_machine.py`](../cac_sim/mission_state_machine.py) |
| `rover` total mass | `51.75 kg` (checked against URDF inertial sum by `test/test_consistency.py`) | [`config/arena_params.yaml`](../config/arena_params.yaml), [`cac_sim/mission_state_machine.py`](../cac_sim/mission_state_machine.py) |
| Spawn height (`spawn_z`) | `0.03 m` (`rover` and `cac_bot`) | [`config/robots.yaml`](../config/robots.yaml) |
| `cac_bot` footprint & CAD masses | `[[0.69, 0.27], [0.69, -0.27], [-0.25, -0.27], [-0.25, 0.27]]`; chassis `186.826 kg`, wheels `14.059 kg` ×4, arm `16.636 kg`, gate `0.758 kg` (~`260.5 kg` total) | [`config/robots.yaml`](../config/robots.yaml), [`urdf/cac_bot/cac_bot.urdf.xacro`](../urdf/cac_bot/cac_bot.urdf.xacro) |
| Crater detector body exclusion box | `self_box: [-0.75, 1.30, -0.50, 0.50]` m (deployed arm envelope in `base_footprint`) | [`cac_sim/crater_detector.py`](../cac_sim/crater_detector.py) |

### 1.2 Wheels, Suspension & Drive Limits

| Item | Value(s) | Source(s) |
|---|---|---|
| `rover` wheels | `wheel_radius: 0.12 m`, `wheel_thickness: 0.08 m`, `wheel_mass: 2.0 kg`, `wheel_y_offset: 0.33 m` (track `0.66 m`), `wheel_x_offset: 0.35 m` (wheelbase `0.70 m`) | [`urdf/rover_properties.xacro`](../urdf/rover_properties.xacro) (`wheel_x_offset: 0.35` also in [`config/arena_params.yaml`](../config/arena_params.yaml)) |
| `cac_bot` wheels | `wheel_radius: 0.0845 m`, `wheel_thickness: 0.08 m`, `wheel_y_offset: 0.2131 m` (track `0.4262 m`), `wheel_hub_offset: 0.03498 m`, `axle_z: 0.0845 m` | [`urdf/cac_bot/cac_bot.urdf.xacro`](../urdf/cac_bot/cac_bot.urdf.xacro) |
| Skid-steer tyre friction & slip | `wheel_mu_lateral: 0.3`, `wheel_mu_longitudinal: 1.0`, `wheel_slip_lateral: 0.003`, `slip2: 0.0` | [`urdf/rover_properties.xacro`](../urdf/rover_properties.xacro), [`urdf/wheels.xacro`](../urdf/wheels.xacro), [`urdf/cac_bot/cac_bot.urdf.xacro`](../urdf/cac_bot/cac_bot.urdf.xacro) |
| `rover` rocker suspension | `rocker_y: 0.275 m`, `rocker_pivot_z: 0.25 m`, `1.5 kg`, limit `±0.30 rad`, spring `300.0 N·m/rad`, damping `15.0 N·m·s/rad`, arm section `0.03 × 0.04 m`, joint `effort="1000" velocity="5.0"` | [`urdf/rover_properties.xacro`](../urdf/rover_properties.xacro), [`urdf/suspension.xacro`](../urdf/suspension.xacro) |
| DiffDrive plugin | `odom_publish_frequency: 50 Hz`, `/cmd_vel`, `/odom_raw` | [`urdf/gazebo_plugins.xacro`](../urdf/gazebo_plugins.xacro) |
| Nav2 velocity & acceleration limits | `desired_linear_vel: 0.20 m/s`, `min_approach_linear_velocity: 0.08 m/s`, `regulated_linear_scaling_min_speed: 0.12 m/s`, `rotate_to_heading_angular_vel: 0.35 rad/s`, `max_rotational_vel: 0.35 rad/s`, `min_rotational_vel: 0.15 rad/s`, `max_angular_accel / rotational_acc_lim: 1.0 rad/s²`; smoother `max_velocity: [0.5, 0.0, 1.0]` | [`config/nav2_params.yaml`](../config/nav2_params.yaml) |
| Mission direct drive/turn rates | `localize_spin_rate: 0.35 rad/s`, `survey_turn_rate: 0.35 rad/s`, `reverse_speed: 0.10 m/s`; inline `0.35` / `0.3` / `0.1 rad/s` and `0.08 m/s` in step handlers; `drift_per_rad: 0.0136 m/rad` | [`cac_sim/mission_state_machine.py`](../cac_sim/cac_sim/mission_state_machine.py), [`cac_sim/marker_search.py`](../cac_sim/cac_sim/marker_search.py), [`config/arena_params.yaml`](../config/arena_params.yaml) |
| Spot-rotation & progress caps | `spot_radius: 0.25 m`, `max_spot_rotation_rad: 8.0`, `max_nav_spot_rotation_rad: 5.0`, `max_scan_spot_rotation_rad: 2.5`, `max_escape_turn_spot_rad: 1.5`, `localize_max_rot_rad: 9.42`, `survey_max_rot_rad: 6.28`; Nav2 `movement_time_allowance: 12.0 s` | [`config/arena_params.yaml`](../config/arena_params.yaml), [`cac_sim/mission_state_machine.py`](../cac_sim/cac_sim/mission_state_machine.py), [`cac_sim/marker_search.py`](../cac_sim/cac_sim/marker_search.py), [`config/nav2_params.yaml`](../config/nav2_params.yaml) |

### 1.3 Arm, Bucket & Container Mechanisms

| Item | Value(s) | Source(s) |
|---|---|---|
| `rover` arm link dimensions & stow | `arm_pivot_x: 0.38 m`, `arm_pivot_z: 0.15 m` (mount `0.08 × 0.12 m`, `0.5 kg`), `boom_length: 0.36 m` (`2.0 kg`, stow `-0.7854 rad`), `stick_length: 0.32 m` (`1.5 kg`, stow `2.4034 rad`), `bucket_mass: 1.0 kg` (stow `2.5832 rad`), cross-section `0.06 × 0.05 m` | [`urdf/rover_properties.xacro`](../urdf/rover_properties.xacro), [`urdf/arm.xacro`](../urdf/arm.xacro) |
| `rover` arm joint limits & damping | `boom [-1.50, 1.30]`, `stick [-2.00, 0.05]`, `bucket [-0.10, 4.70]` rad; `arm_effort: 120.0 N·m`, `arm_velocity: 1.0 rad/s`; damping `2.0 / 1.5 / 0.5` | [`urdf/rover_properties.xacro`](../urdf/rover_properties.xacro), [`urdf/arm.xacro`](../urdf/arm.xacro) |
| `rover` arm simulation PIDs | `boom (400/40/20)`, `stick (250/25/12)`, `bucket (150/50/5)`, `i_lim="30"` | [`urdf/rover.urdf.xacro`](../urdf/rover.urdf.xacro), [`urdf/gazebo_plugins.xacro`](../urdf/gazebo_plugins.xacro) |
| Bucket geometry & cutting lip | Bucket `0.14 × 0.16 × 0.07 m`; lip `(0.14, 0.0, -0.035)` in `bucket_link`; `dig_lip_forward: 0.94 m` | **Duplicated in:** [`urdf/arm.xacro`](../urdf/arm.xacro), [`cac_sim/arm_geometry.py`](../cac_sim/arm_geometry.py), [`config/arm_params.yaml`](../config/arm_params.yaml), [`cac_sim/mission_state_machine.py`](../cac_sim/cac_sim/mission_state_machine.py) |
| Arm streaming & clearance | Waypoints (`dig`, `verify`, `transfer`, `pour`, `stow`), `stream_rate_hz: 20.0`, `stream_speed: 0.5 rad/s`, `tracking_tolerance: 0.03`, `tracking_abort: 0.12`, `pose_tolerance: 0.03`, `monitor_clearance: 0.005 m` (`CLEARANCE = 0.01 m` in `arm_geometry.py`) | [`config/arm_params.yaml`](../config/arm_params.yaml), [`cac_sim/arm_geometry.py`](../cac_sim/arm_geometry.py), [`cac_sim/mission_state_machine.py`](../cac_sim/cac_sim/mission_state_machine.py) |
| `rover` container, gate & push plate | Bin `x: -0.45..0.25`, `width: 0.44`, `height: 0.10`, `wall: 0.01 m` (`2.0 kg`); gate `0.4 kg`, `gate_open: 1.40 rad`, `upper: 1.50 rad`, `effort: 20.0 N·m`, `vel: 1.0`, PID `10/1/0.5 (i_lim 2)`; plate `0.8 kg`, `0.39 × 0.085 × 0.01 m`, `pusher_stroke: 0.65 m`, `effort: 150.0 N`, `vel: 0.2`, PID `400/0/30 (i_lim 0)` | [`urdf/rover_properties.xacro`](../urdf/rover_properties.xacro), [`urdf/chassis.xacro`](../urdf/chassis.xacro), [`urdf/rover.urdf.xacro`](../urdf/rover.urdf.xacro) |
| Mechanism thresholds & capacity | `container_capacity_l: 27.5 L`, `pusher_stroke: 0.65 m`, `pusher_speed: 0.08 m/s`, `gate_open_min: 1.20 rad`, `gate_closed_max: 0.05 rad`, fallback `_gate_hinge_x = -0.45`, `discharge_drop_offset: 0.05 m` | [`config/arm_params.yaml`](../config/arm_params.yaml), [`config/arena_params.yaml`](../config/arena_params.yaml), [`cac_sim/material_model.py`](../cac_sim/material_model.py), [`cac_sim/mission_state_machine.py`](../cac_sim/cac_sim/mission_state_machine.py) |
| `cac_bot` arm & gate | `arm_joint [0.0, 2.408554]` rad, `effort=100`, `velocity=100`, `arm_hold=0.20`, PID `400/100/40 (i_lim 60)`; `gate_slide_joint [0.0, 0.13]` m, `effort=100`, `velocity=100`, PID `500/50/20 (i_lim 20)` | [`urdf/cac_bot/cac_bot.urdf.xacro`](../urdf/cac_bot/cac_bot.urdf.xacro) |

### 1.4 Sensors, Mounts & Downstream Assumptions

| Item | Value(s) | Source(s) |
|---|---|---|
| **LiDAR** mount & scan specs | `rover`: `0 0 ${0.10 - base_z}` (`z = 0.10 m` above ground); `cac_bot` placeholder: `0.27 0 ${0.10 - axle_z}` (`z = 0.10 m`). `0.3 kg`, `r=0.05, l=0.06 m`; `10 Hz`, `360` samples, `[-3.14159, 3.14159]`, range `[0.12, 8.0] m`, `stddev: 0.01` | [`urdf/rover_properties.xacro`](../urdf/rover_properties.xacro), [`urdf/cac_bot/cac_bot.urdf.xacro`](../urdf/cac_bot/cac_bot.urdf.xacro), [`urdf/sensors.xacro`](../urdf/sensors.xacro) |
| **LiDAR height & spread (coupled)** | `lidar_height: 0.10 m` (enforced against URDF by `test_consistency.py`), `ground_margin: 0.30 m`, `ground_beam_spread_deg: 0.45` | [`cac_sim/wall_filter.py`](../cac_sim/wall_filter.py) |
| LiDAR self-filter masks | `self_filter_flags: 0xFFFFFFFE`, `lidar_visibility_mask: 0x00000001` | [`urdf/rover_properties.xacro`](../urdf/rover_properties.xacro), [`urdf/cac_bot/cac_bot.urdf.xacro`](../urdf/cac_bot/cac_bot.urdf.xacro), [`cac_sim/material_visualizer.py`](../cac_sim/material_visualizer.py) |
| **RGB-D camera** mount & specs | `rover`: `x = 0.47 m`, `z = 0.33 m` above ground, `rpy = (0, 0.26, 0)` (~15° down); `cac_bot` placeholder: `0.25 0 ${0.42 - axle_z}`, `rpy = (0, 0.30, 0)`. `0.2 kg`, `0.04 × 0.09 × 0.04 m`, `15 Hz`, `horizontal_fov: 1.15 rad` (~66°), `640×480`, clip `[0.1, 10.0] m` | [`urdf/rover_properties.xacro`](../urdf/rover_properties.xacro), [`urdf/cac_bot/cac_bot.urdf.xacro`](../urdf/cac_bot/cac_bot.urdf.xacro), [`urdf/sensors.xacro`](../urdf/sensors.xacro) |
| **Camera XY (coupled to `rover`)** | `CAMERA_XY = (0.47, 0.0)` hardcoded in Python (matches `rover`, **not** `cac_bot`'s `0.25 m`) | [`cac_sim/crater_detector.py`](../cac_sim/crater_detector.py) |
| **IMU** mount & EKF settings | `0 0 0` on `base_link`, `0.05 kg`, `100 Hz`, gyro noise `0.003`, accel noise `0.03`; EKF at `30.0 Hz` fuses `odom0` (`vx, vy`) and `imu0` (`roll, pitch, vroll, vpitch, vyaw, ax, ay`; yaw excluded) | [`urdf/rover_properties.xacro`](../urdf/rover_properties.xacro), [`urdf/sensors.xacro`](../urdf/sensors.xacro), [`config/ekf.yaml`](../config/ekf.yaml) |

### 1.5 Frames & Topic Names
- **Frames:** `map`, `odom`, `base_footprint`, `base_link`, `lidar_link`, `imu_link`, `camera_link`, `camera_optical_link` across [`urdf/sensors.xacro`](../urdf/sensors.xacro), [`config/ekf.yaml`](../config/ekf.yaml), [`config/nav2_params.yaml`](../config/nav2_params.yaml), [`cac_sim/marker_localizer.py`](../cac_sim/marker_localizer.py), and [`cac_sim/crater_detector.py`](../cac_sim/crater_detector.py).
- **Topics:** `/cmd_vel`, `/odom_raw`, `/imu`, `/scan`, `/scan_filtered`, `/joint_states`, `/camera/image`, `/camera/depth_image`, `/camera/camera_info`, `/camera/points`, plus per-robot actuator topics in [`config/robots.yaml`](../config/robots.yaml) and [`config/ros_gz_bridge.yaml`](../config/ros_gz_bridge.yaml).

### 1.6 Hardware-Porting Gotchas
1. **`CAMERA_XY = (0.47, 0.0)`** in [`cac_sim/crater_detector.py`](../cac_sim/crater_detector.py) is hardcoded for `rover` rather than looked up from TF (`camera_link` → `base_footprint`), so it does not match `cac_bot` (`x = 0.25`) or a different physical camera mount.
2. **`lidar_height = 0.10`** in [`cac_sim/wall_filter.py`](../cac_sim/wall_filter.py) must match the URDF scan-plane height, and **`ground_beam_spread_deg = 0.45`** is tuned for Gazebo's `gpu_lidar`.
3. **Standalone node defaults vs. YAML:** `mission_state_machine.py` declares `mission.footprint_padding` default `0.02` while [`config/arena_params.yaml`](../config/arena_params.yaml) and [`config/nav2_params.yaml`](../config/nav2_params.yaml) set `0.06`.
4. **`cac_bot` placeholders:** Its sensor poses, CAD masses (`260.5 kg`), and exporter actuator limits (`100` effort / `100` velocity) in [`urdf/cac_bot/cac_bot.urdf.xacro`](../urdf/cac_bot/cac_bot.urdf.xacro) are unmeasured placeholders.

---

## 2. How Velocity and Angular Velocity Are Calculated

### 2.1 Commanded Velocity (`linear.x`, `angular.z` on `/cmd_vel`)

#### A. Nav2 Pipeline (`FollowPath` → `velocity_smoother` → `collision_monitor`)
Configured in [`config/nav2_params.yaml`](../config/nav2_params.yaml):
1. **`RegulatedPurePursuitController` (`FollowPath` at `10.0 Hz`):**
   - **Linear velocity (`linear.x`):** Starts at `desired_linear_vel: 0.20 m/s` and scales down for:
     - **Path curvature:** `regulated_linear_scaling_min_radius: 0.6 m` (clamped at `regulated_linear_scaling_min_speed: 0.12 m/s`).
     - **Costmap proximity:** `use_cost_regulated_linear_velocity_scaling: true`.
     - **Goal approach:** Within `approach_velocity_scaling_dist: 0.6 m`, scales down to `min_approach_linear_velocity: 0.08 m/s`.
     - Reversing is disabled (`allow_reversing: false`).
   - **Angular velocity (`angular.z`):**
     - While tracking the path, pure pursuit computes curvature $\kappa$ to the velocity-scaled lookahead point (`lookahead_dist: 0.6`, range `0.35..1.0 m`) so $\omega = v \cdot \kappa$.
     - When heading error exceeds `rotate_to_heading_min_angle: 0.6 rad` (~34°) or when aligning at the goal, `use_rotate_to_heading: true` zeroes `linear.x` and rotates in place at up to `rotate_to_heading_angular_vel: 0.35 rad/s` (bounded by `max_angular_accel: 1.0 rad/s²`).
2. **`velocity_smoother` (`20.0 Hz`):**
   - Enforces `max_velocity: [0.5, 0.0, 1.0]`, `min_velocity: [-0.5, 0.0, -1.0]`, `max_accel: [1.0, 0.0, 2.0]`, `max_decel: [-1.0, 0.0, -2.0]`.
3. **`collision_monitor`:**
   - Consumes `/scan_filtered` and scales/stops `cmd_vel_smoothed` → `/cmd_vel` if obstacle points enter the predicted `FootprintApproach` polygon within `time_before_collision: 1.2 s`.

#### B. Direct Mission State Machine & Marker Search Commands
[`cac_sim/mission_state_machine.py`](../cac_sim/cac_sim/mission_state_machine.py) computes `Twist` directly at `10 Hz` (`_tick`) from the localized `map -> base_footprint` pose (`_pose()`):
- **`LOCALIZE` & `marker_search`:** Open-loop stepped rotation: `angular.z = localize_spin_rate` (`0.35 rad/s`) for `1.2 s`, then `0.0` for `1.0 s` ([`cac_sim/marker_search.py`](../cac_sim/cac_sim/marker_search.py)), capped by `localize_timeout_sec` (`90.0 s`) and `localize_max_rot_rad` (`9.42 rad`).
- **Closed-loop in-place turns** (`SURVEY`, `SCAN`, `final_turn`, `reverse_align`, `escape` turn):
  - Computes wrapped yaw error `err = angle_diff(target_yaw, pose[2])`.
  - Sets `angular.z = copysign(min(rate, max(0.1, abs(err))), err)` with `rate = 0.35 rad/s` (`survey_turn_rate` / `0.35`, or `0.3 rad/s` in `_escape_step`), stopping within `2°–3°`.
- **Closed-loop straight drives** (`_drive_straight_step` for direct forward/reverse, dig repositioning, discharge correction; and `_escape_step` drive):
  - Projects displacement onto the start heading: `done = (x - sx) * cos(syaw) + (y - sy) * sin(syaw)`.
  - Sets `linear.x = copysign(speed, target - done)` at `reverse_speed` (`0.10 m/s`, tolerance `0.02 m`) or `0.08 m/s` in `_escape_step` (tolerance `0.01 m`).

#### C. Wheel Speeds in Simulation (`DiffDrive`)
Gazebo's `DiffDrive` plugin ([`urdf/gazebo_plugins.xacro`](../urdf/gazebo_plugins.xacro)) maps `(v = linear.x, ω = angular.z)` on `/cmd_vel` to left/right wheel angular velocities using `wheel_separation` ($W = 2 \cdot \text{wheel\_y\_offset}$, `0.66 m` on `rover` / `0.4262 m` on `cac_bot`) and `wheel_radius` ($r$, `0.12 m` on `rover` / `0.0845 m` on `cac_bot`):

$$\omega_{\text{left}} = \frac{v - \omega \cdot W / 2}{r}, \qquad \omega_{\text{right}} = \frac{v + \omega \cdot W / 2}{r}$$

Both front and rear wheels on each side receive the same angular velocity (skid-steer).

### 2.2 Measured & Estimated Velocity (`/odom_raw`, `/imu`, `/odometry/filtered`)

1. **Raw wheel odometry (`/odom_raw` at `50 Hz`):** `DiffDrive` computes linear and angular velocity from measured wheel joint rotation using `wheel_radius` and `wheel_separation`.
2. **IMU (`/imu` at `100 Hz`):** Publishes 3-axis angular velocity (`stddev = 0.003`) and linear acceleration (`stddev = 0.03`) ([`urdf/sensors.xacro`](../urdf/sensors.xacro)).
3. **EKF (`/odometry/filtered` & `odom -> base_footprint` at `30 Hz`):** Configured in [`config/ekf.yaml`](../config/ekf.yaml) (`two_d_mode: true`):
   - **Linear velocity (`vx`, `vy`)** is fused from `/odom_raw` (`odom0_config` enables `vx, vy` only) and `/imu` linear accelerations (`ax, ay`).
   - **Angular velocity (`vyaw`)** comes **only from `/imu` gyro** (`imu0_config` fuses `roll, pitch, vroll, vpitch, vyaw, ax, ay`); wheel odometry yaw/yaw-rate and IMU absolute yaw are explicitly disabled because skid-steer slip corrupts wheel-derived yaw rate and magnetometers are disallowed by competition rules.
