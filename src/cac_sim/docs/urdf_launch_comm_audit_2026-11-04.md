# CAC_Bot URDF integration, launch split and communication audit (2026-11-04)

Branch `navigation_simulation`, starting from HEAD 35ed89a with a clean working tree. Nothing
in this work is committed. Inputs:

- `CAC_Bot.zip` (repo root, untracked): the new robot-model source, a Fusion 360 export.
- `~/Downloads/CHANGES MADE IN PS.pdf` (author dhakshin nagaraj, 2026-10-27): the rule changes.
- `~/Downloads/CAC_2027_Rulebook.pdf`: the official rulebook text.

Sections 1, 2 and 4 are the audit, written before any code changed. Section 3 is the
proposal. Section 5 lists what was implemented and how it was validated.

---------------------------------------------------------------------------------------------

## 1. Audit: current system vs the supplied model

### 1.1 Current system (`src/cac_sim`, one ament_python package)

| Area | What exists |
|---|---|
| Robot description | `urdf/rover.urdf.xacro` + 7 part files: designed in-house, not from CAD. Skid-steer chassis on a 4-wheel rocker suspension; 3-DOF front excavator arm (`boom_joint`, `stick_joint`, `bucket_joint`); deck container with a revolute rear `gate_joint` and a prismatic `pusher_joint`; LiDAR, IMU and RGB-D camera. 51.75 kg; stowed envelope about 1.13 × 0.74 × 0.72 m. |
| Gazebo plugins | gz-sim native systems only: `DiffDrive` (4 wheels, `/cmd_vel` → `/odom_raw`), `JointStatePublisher` (`/joint_states`), one `JointPositionController` per arm/container joint (`/arm/<j>/cmd`, `/container/<j>/cmd`). Sensors: `gpu_lidar` `/scan`, `imu` `/imu`, `rgbd_camera` `/camera/*`. |
| ros2_control | **None.** No `<ros2_control>` tags and no controller YAML. `controller_manager` and `gz_ros2_control` are **not installed** on this machine (`ros2 pkg list`). Only `hardware_interface`, `diff_drive_controller` and `joint_state_broadcaster` are present, without the manager they cannot run. |
| Launch | One file, `launch/cac_sim.launch.py`. It generates the world from the seed, starts Gazebo, robot_state_publisher, the spawn, the bridge, the EKF, marker_localizer, wall_filter, arena_boundary_publisher, crater_detector, Nav2 (`navigation_launch.py`), perception_node, mission_state_machine, material_visualizer and RViz. It also starts obstacle_spawner (ground truth), but only with `eval:=true`. Used by `tools/run_seed_suite.sh` and `tools/with_sim.sh`; `test/test_eval_isolation.py` inspects its source. |
| Localization | `robot_localization` EKF (`/odom_raw` velocities + `/imu`) → `odom→base_footprint`. `marker_localizer` (start-zone ArUco, camera) → `map→odom`. `slam_toolbox_params.yaml` exists but is **not launched**: it was replaced because a wall-filtered 2D scan sees too few features. |
| Navigation | Nav2 with the Smac lattice planner. Costmaps take `/scan_filtered` (walls removed), `/crater_cells` and `/arena_boundary`. Footprint `[[0.66,0.37],[0.66,-0.37],[-0.47,-0.37],[-0.47,0.37]]`. |
| TF | `map→odom` (marker_localizer), `odom→base_footprint` (EKF). The rest comes from robot_state_publisher: `base_footprint→base_link→{bin,gate,pusher,electronics,arm_mount→boom→stick→bucket, rockers→wheels, lidar_link, imu_link, camera_link→camera_optical_link}`. |
| Sim-time | `use_sim_time: true` is hard-coded in `ekf.yaml` and `nav2_params.yaml`, and passed literally to every node in the launch file. |
| Dependencies | package.xml exec_depends: rclpy, launch(_ros), robot_state_publisher, xacro, ros_gz_{sim,bridge,interfaces}, robot_localization, nav2_bringup, nav2_smac_planner, cv_bridge, OpenCV, numpy, yaml, std/geometry/nav/sensor/visualization/nav2/action/lifecycle msgs, std_srvs, tf2_ros, rviz2. |

### 1.2 Supplied model (`CAC_Bot.zip`)

The zip holds the package `main_Export_V3_description`, a **ROS 1 (catkin)** package produced by
the fusion2urdf exporter (`syuntoku14`): `CAC_Bot.urdf` (pre-expanded), `urdf/main_Export_V3.{xacro,gazebo,trans}`,
7 binary STL meshes in millimetres (scaled by 0.001), and ROS 1 launch files (`roslaunch` XML, `gazebo_ros`,
`rviz`, `controller_manager spawner`).

**Links and joints** (the CAD frame is not REP-103; see the notes below the table):

| Joint | Type | Parent → child | Origin xyz (m) | Axis | Limits |
|---|---|---|---|---|---|
| `Revolute 8` | continuous | base_link → `Wheels__1__1` | 0.1826, −0.1543, −0.0655 | +X | none |
| `Revolute 9` | continuous | base_link → `Wheels_1` | 0.1826, 0.1457, −0.0655 | +X | none |
| `Revolute 10` | continuous | base_link → `Wheels__2__1` | −0.1736, −0.1543, −0.0655 | −X | none |
| `Revolute 11` | continuous | base_link → `Wheels__3__1` | −0.1736, 0.1457, −0.0655 | −X | none |
| `Slider 13` | prismatic | base_link → `Gate_1` | 0.1170, 0.1972, 0.0821 | +Z | 0 … 0.13 m, effort 100, vel 100 |
| `Revolute 14` | revolute | base_link → `Arm_1` | 0.1726, 0.2157, 0.0400 | +X | 0 … 2.4086 rad (138°), effort 100, vel 100 |

Measured from the meshes (`STL` bounding boxes plus an arm sweep; renders were checked visually):

- **Forward is CAD +Y.** The arm and bucket stick out on +Y and the wheel axles lie along X.
  Mapped to REP-103: x_rep = y_cad, y_rep = −x_cad.
- Wheels: radius **0.0845 m**, width 0.08 m. The track between wheel centres (CAD X) is **0.426 m** and the
  wheelbase (CAD Y) is **0.300 m**. The wheel bottoms sit at CAD z = −0.150, which is the ground.
- **The wheel axes are inconsistent.** The right-hand wheels (8, 9) turn about +X and the left-hand wheels (10, 11)
  about −X. The same positive velocity on all four therefore spins the robot in place
  instead of driving it forward. A differential drive needs the axes to agree.
- Chassis box: 0.356 (X) × 0.440 (Y) × 0.325 m, 6.5 cm ground clearance, top 0.39 m above ground.
- Arm: one revolute DOF, **positive raises it**. It is a toothed bucket on a single boom that swings forward, up
  and over the chassis (at q = 2.41 the bucket is over the body, y 0.05–0.24 m). Height above ground
  is at most **0.646 m** (q ≈ 2.0). At **q = 0 the bucket is 1.6 cm below the ground plane**, and the arm
  first clears the ground at q ≈ 0.05.
- Gate: a 0.225 × 0.006 × 0.14 m plate on the chassis's front (+Y) face, which slides up by 0.13 m.
- Envelope over the whole arm sweep: 0.51 m wide, length −0.24 … +0.67 m from the wheel centre, height ≤ 0.65 m.
  This is **inside** 1.5 × 0.75 × 0.75 m in every arm pose.
- **Mass 260.5 kg** (base 186.8 kg, wheels 4 × 14.06 kg, arm 16.6 kg, gate 0.76 kg). That is more than **3×
  the 80 kg rule limit**. These look like CAD default material densities (solid parts), not real
  masses.

Compatibility assessment:

| Item | Status |
|---|---|
| Sensors | **None.** No LiDAR, IMU or camera links and no `<sensor>` tags. |
| Gazebo plugins | `libgazebo_ros_control.so` (Gazebo **Classic** + ROS 1). This does not load in Gazebo Harmonic. `Gazebo/Silver` materials and `mu1/mu2 = 0.2` are Classic-style tags. |
| ros2_control | **Not compatible.** It uses ROS 1 `<transmission>` blocks with `hardware_interface/EffortJointInterface` and ROS 1 `effort_controllers/JointPositionController` YAML. There is no `<ros2_control>` block. |
| Names | Joint names contain **spaces** (`"Revolute 8"`). Those cannot be used in ROS 2 parameter names, gz topic names or controller YAML keys. |
| Package/paths | `package://main_Export_V3_description/...` points at a ROS 1 catkin package that does not exist in this workspace. |
| Frames | No `base_footprint`. The root `base_link` is not REP-103: x is to the side and the origin is not centred. |
| Completeness | **Geometry only.** The model needs adaptation before simulation, and missing information before the mission can use it (see 1.4). |

### 1.3 Old vs new comparison

| Aspect | Current `rover` (in-house) | New `CAC_Bot` (CAD export) |
|---|---|---|
| Source | Hand-written xacro, simulation design choices | Fusion 360 CAD export (fusion2urdf) |
| Drive | 4-wheel skid steer on rocker suspension (2 extra revolute joints) | 4-wheel skid steer, rigid axles, no suspension |
| Wheel radius / width | 0.12 / 0.08 m | 0.0845 / 0.08 m |
| Track / wheelbase | 0.66 / 0.70 m | 0.426 / 0.300 m |
| Arm | 3 DOF (boom, stick, bucket), JCB-style, pivot 0.45 m high | 1 DOF (`Revolute 14`), bucket swings up and over the body, pivot 0.19 m high |
| Material handling | Deck container + revolute rear gate + prismatic push plate | Chassis box + vertical slide gate on the front face; no push plate |
| Sensors | LiDAR (0.10 m plane), IMU, RGB-D camera | none |
| Mass | 51.75 kg | 260.5 kg (CAD densities, exceeds the 80 kg limit) |
| Stowed envelope | ~1.13 × 0.74 × 0.72 m | ~0.91 × 0.51 × 0.39 m (arm low) |
| Max deployed height | ≤ 1.75 m (test_arm_sweep) | 0.65 m |
| Control interface | gz `JointPositionController` on `/arm/{boom,stick,bucket}_joint/cmd`, `/container/{gate,pusher}_joint/cmd` | ROS 1 effort transmissions (unusable) |
| Frame convention | REP-103, `base_footprint` on the ground | CAD frame (forward = +Y), no `base_footprint` |

### 1.4 What this means for the mission logic

`mission_state_machine`, `arm_geometry`, `material_model`, `config/arm_params.yaml` and 6 test
files are built around the 3-DOF arm, container, rear gate and push plate: forward kinematics, bucket
retention, the transfer path, plate discharge and the material bookkeeping. The new model has **one** arm joint,
**no push plate** and a **front** slide gate. The dig → transfer → dump workflow therefore **cannot run on the
new model** without a new task design, and that needs facts that are not in the CAD:

- how the 1-DOF bucket digs (is q = 0 the cut pose, and what is the bucket capacity?);
- whether the bucket empties into the chassis box at q ≈ 2.4, and whether the box is the payload container;
- what the front slide gate does (does it discharge forward under the raised arm?), and where the material
  leaves;
- the real masses, motor torques and speed limits, and the actuator types (servo, linear actuator, or DC motor + encoder).

Rewriting the mission for a guessed mechanism would be inventing hardware behaviour. The proposal below
keeps the validated mission on the current model and makes the new model available for driving,
navigation and localization work. The mission port for the new model stays an open item for the mechanical team.

---------------------------------------------------------------------------------------------

## 2. Rule-change review (`CHANGES MADE IN PS.pdf`)

The document lists OLD/NEW statement pairs. Each pair was compared with the rulebook text
(`pdftotext`) and with the code.

| Rule change | Existing implementation | Required modification | Status |
|---|---|---|---|
| **Robot Req. 2**: deployment "shall not exceed 1.75 m in additional height **(vertically)**" | `test_arm_sweep.py` asserts the rover's highest point stays ≤ 1.75 m above the ground over the dig/transfer/pour path, which is stricter than either reading. New model: 0.65 m maximum. | None. The clarification restricts the limit to the vertical axis; a ≤ 1.75 m absolute-height check satisfies it. | Compliant in simulation. **Review:** whether "additional" is measured from the 0.75 m envelope top (limit 2.5 m) or from the stowed height is not stated, so the code keeps the conservative 1.75 m absolute check. |
| **Battery Protocol 5** | n/a | None. The only textual difference is a space before a comma ("detectors , and"). | No substantive change found. |
| **Excavation/Dump automation 6**: "autonomously **every at least onetime** it excavates or dumps … A single autonomous demonstration is not sufficient" | The mission excavates and dumps autonomously on **every** cycle (no teleop path). | None needed: autonomy on every dig/dump satisfies both readings. | **Flagged for human review.** The new sentence is ungrammatical and contradicts its own second sentence ("at least one time" vs "a single demonstration is not sufficient"). It has not been reinterpreted. |
| **Mission Setup 2** | n/a | None. OLD and NEW texts are identical. | No change found. |
| **Beacon/Marker 1** (prohibited zones) | 5 ArUco markers: 1 on the west wall centre (x = −4.499), 4 at y = ±2.499 beside the start zone (`arena_params.yaml markers.poses`). | None from this item: the only difference is a missing space ("pointers)and"). | No substantive change. |
| **Beacon/Marker 2 (new)**: "no limit on the number of beacons and markers that can be placed **in** the starting zone" | 5 markers in total. 4 are at y = ±2.499, i.e. on the N/S arena walls alongside the start zone (the code comment calls them "the start-zone frame along its two sides"). | None required to stay legal: 5 is within every limit. The marker set is configurable (`markers.ids/poses`), so more start-zone markers can be added without code changes. | **Flagged.** (a) It conflicts with the unchanged "max 5" (old 4) and "2 beacons + 3 markers" (old 8) limits. Does "no limit" apply only inside the start zone, on top of the 5? (b) The rules do not say whether "in the starting zone" includes posts on the start-zone floor or boundary. |
| **Beacon/Marker 3 (new)**: "Beacons or markers **may can only** be placed on the wall attached to the starting zone" | 1 marker on the west wall, plus 4 on N/S wall segments that bound the start zone in the sim layout. | **Depends on interpretation; not changed.** If "only the wall attached to the starting zone" means one specific wall, the 4 side markers (on the N/S walls) may be invalid. In the official diagram the start zone sits in a corner, so it touches **two** walls. | **Flagged for human review.** "may can only" is ungrammatical, and it is unclear (i) whether this replaces old rule 3 (markers ≤ 60 cm high; current boards top out at 0.475 m, so they comply either way) and (ii) which wall(s) count as "attached". Also note: the sim's start zone spans the whole arena width (x −4.5…−2.7), unlike the diagram's corner zone (known, pre-existing assumption). |
| **Beacon/Marker 5 and 8**: text unchanged, numbering removed | Uses ONLY markers, 5 of them. | None. | Compliant on count (5 ≤ 5). Whether these limits still apply after new rule 2 is the open question above. |
| Localization/navigation assumptions | marker_localizer gets fixes only from the start zone; dead-reckoning drift budget `drift_max 0.15 m`; walls are filtered out of the LiDAR (rulebook Autonomy Rule 3, unchanged). | None now. If more start-zone markers become legal, they would improve the fix quality; that is a config change. | No change required. |
| Arena geometry / obstacles | Unaffected by the change document. The sim layout (zones in a line along X) still differs from the official diagram (corner start and construction zones); this is a pre-existing, documented assumption. | None from this document. | Unchanged; pre-existing deviation remains. |

No compliance claim is made beyond "consistent in simulation with the reading stated".

---------------------------------------------------------------------------------------------

## 3. Proposal

1. **Add the new model next to the current one; do not replace it.** `robot:=rover` (default) keeps the
   validated mission. `robot:=cac_bot` loads an adapter xacro around the CAD meshes:
   - copy the 7 STLs verbatim into `meshes/cac_bot/`, and keep the original export URDF for provenance;
   - rename the links and joints to ROS 2-safe names (`front_left_wheel_joint` …, `arm_joint`, `gate_slide_joint`);
     the names are kept distinct from the rover's `gate_joint` (rad) so that one topic name never carries two units;
   - add `base_footprint` (REP-103: x forward, on the ground, centred between the wheels) and attach the CAD
     body under it with a fixed yaw of −90°; rename the CAD root to `chassis_link`;
   - unify the four wheel axes (the 2 right-hand wheel axes are flipped) so positive = forward;
   - **keep the CAD masses and inertias unchanged** (flagged: 260 kg);
   - SIMULATION ADAPTATIONS, all marked in the file: cylinder wheel collisions at the measured radius (mesh
     wheels roll unevenly), the rover's validated skid-steer friction model, an arm hold pose of 0.20 rad (because q = 0
     is 1.6 cm into the ground), and the existing sensor macros at **placeholder** mount poses (the CAD has no
     sensors; the hardware team must supply the real ones).
2. **Shared launch code** in `cac_sim/bringup.py` (node factories) and `config/robots.yaml` (per-robot
   xacro, Nav2 footprint, bridge actuator topics, mission support). The node definitions move out of
   `cac_sim.launch.py` without changing their parameters.
3. **`launch/cac_sim.launch.py`** stays at the same path with the same arguments (plus `robot`), so
   `run_seed_suite.sh` and `with_sim.sh` keep working.
4. **`launch/cac_hardware.launch.py`**: no Gazebo, spawn, bridge, ground truth, material visualizer or world
   generation; `use_sim_time:=false` everywhere, including the YAML-baked values; robot_state_publisher with `sim:=false`;
   `localization:=markers|slam_toolbox|none` for the SLAM team; `navigation`/`autonomy`/`mission` off by
   default; `drivers_launch:=<file>` includes a team-supplied driver launch file; `ros2_control:=<xacro>` merges a
   team-supplied `<ros2_control>` block into the description. No driver package names are invented.
5. **`launch/robot_description.launch.py`**: model only (robot_state_publisher, optional joint_state_publisher_gui
   and RViz) for checking either model without Gazebo or hardware.
6. **Bridge config split**: `config/ros_gz_bridge.yaml` (shared sensor/drive topics) plus the per-robot actuator
   topics from `robots.yaml`, merged into the run directory at launch.
7. **Communication format: no protocol change** (Section 4). Document the interfaces and the hardware contract.

Not proposed: installing `controller_manager` / `gz_ros2_control` (a system change, and it would replace the
validated gz-native drive and arm control); porting the mission to the 1-DOF arm (needs the mechanical answers in 1.4).

---------------------------------------------------------------------------------------------

## 4. Communication format audit

Searched all package code, tools and configs for `json`, `serial`, `socket`, `mqtt`, `struct`, `pickle`,
`zmq`, `.encode(` and `ascii/utf-8`. **The package has no serial port, TCP/UDP socket, MQTT, ZeroMQ or other
binary transport.** `struct` appears only in `arena_layout.py`, which writes binary STL mesh files
for the generated world. It is not a transport.

### 4.1 Interfaces

| Interface | Sender | Receiver | Transport | Payload format | Purpose |
|---|---|---|---|---|---|
| `/scan` | gz gpu_lidar via bridge (hw: LiDAR driver) | wall_filter | ROS 2 topic (DDS) | `sensor_msgs/LaserScan` (typed, CDR binary) | raw 2D scan |
| `/scan_filtered` | wall_filter | perception_node, Nav2 costmaps, collision monitor | ROS 2 topic | `sensor_msgs/LaserScan` | scan with wall returns removed |
| `/imu` | gz imu via bridge (hw: IMU driver) | EKF, wall_filter | ROS 2 topic | `sensor_msgs/Imu` | gyro/accel |
| `/odom_raw` | gz DiffDrive via bridge (hw: base driver) | EKF | ROS 2 topic | `nav_msgs/Odometry` | wheel odometry (velocities fused) |
| `/odometry/filtered` | EKF | Nav2, marker_localizer | ROS 2 topic | `nav_msgs/Odometry` | fused odom |
| `/camera/image`, `/camera/camera_info` | gz rgbd_camera via bridge (hw: camera driver) | marker_localizer | ROS 2 topic | `sensor_msgs/Image`, `CameraInfo` | ArUco detection |
| `/camera/points` | gz rgbd_camera via bridge (hw: depth camera driver) | crater_detector | ROS 2 topic | `sensor_msgs/PointCloud2` | crater detection |
| `/camera/depth_image` | gz via bridge | (none in the package; RViz only) | ROS 2 topic | `sensor_msgs/Image` | diagnostics |
| `/joint_states` | gz JointStatePublisher via bridge (hw: joint driver) | robot_state_publisher, mission_state_machine | ROS 2 topic | `sensor_msgs/JointState` | joint feedback |
| `/cmd_vel` | Nav2 controller / mission_state_machine | gz DiffDrive (hw: base driver) | ROS 2 topic | `geometry_msgs/Twist` | drive command |
| `/arm/<joint>/cmd` | mission_state_machine | gz JointPositionController (hw: arm driver) | ROS 2 topic | `std_msgs/Float64` (rad) | arm position setpoint |
| `/container/<joint>/cmd` | mission_state_machine | gz JointPositionController (hw: gate/plate driver) | ROS 2 topic | `std_msgs/Float64` (rad / m) | gate/plate setpoint |
| `/tf`, `/tf_static` | robot_state_publisher, EKF (`odom→base_footprint`), marker_localizer (`map→odom`) | all TF users | ROS 2 topic | `tf2_msgs/TFMessage` | frames |
| `/crater_cells` | crater_detector | Nav2 costmaps | ROS 2 topic | `sensor_msgs/PointCloud2` | crater obstacles |
| `/arena_boundary` | arena_boundary_publisher | Nav2 costmaps | ROS 2 topic (transient local) | `nav_msgs/OccupancyGrid` | a-priori keep-out band |
| `/global_costmap/costmap` | Nav2 | mission_state_machine | ROS 2 topic | `nav_msgs/OccupancyGrid` | goal/escape checks |
| `detected_obstacles` | perception_node | RViz | ROS 2 topic | `visualization_msgs/MarkerArray` | visualization |
| `navigate_to_pose` | mission_state_machine | Nav2 bt_navigator | **ROS 2 action** | `nav2_msgs/NavigateToPose` | navigation legs |
| `/bt_navigator/get_state` | mission_state_machine | Nav2 lifecycle | ROS 2 service | `lifecycle_msgs/GetState` | wait for Nav2 active |
| `/global_costmap/clear_entirely_global_costmap`, `/local_costmap/clear_entirely_local_costmap` | marker_localizer | Nav2 costmaps | ROS 2 service | `nav2_msgs/ClearEntireCostmap` | after a re-localization |
| `/mission/stop` | operator / tools | mission_state_machine | ROS 2 topic **and** service | `std_msgs/Empty`, `std_srvs/Trigger` | stop latch |
| `mission_state` | mission_state_machine | tools, operators | ROS 2 topic | `std_msgs/String`, **plain text** (state name) | current state |
| `mission_status` | mission_state_machine | material_visualizer, tools | ROS 2 topic | `std_msgs/String` containing **JSON** | run summary/telemetry |
| `/localization/status` | marker_localizer | mission_state_machine, tools | ROS 2 topic | `std_msgs/String` containing **JSON** | fix state, `map→odom` |
| `/localization/candidates` | marker_localizer | tools (diagnostics) | ROS 2 topic | `std_msgs/String` containing **JSON** | per-detection log |
| `/localization/reinitialized` | marker_localizer | crater_detector | ROS 2 topic | `std_msgs/String`, plain text `"reinitialized"` | event |
| `payload_level`, `container_level` | mission_state_machine | tools | ROS 2 topic | `std_msgs/Float32` (litres) | simulated material |
| `/arena/ground_truth_obstacles` | obstacle_spawner (eval:=true only) | RViz | ROS 2 topic | `visualization_msgs/MarkerArray` | evaluation only |
| Gazebo ↔ ROS | gz-sim | ros_gz_bridge | gz-transport (ZeroMQ) | **protobuf** (`gz.msgs.*`, binary) | simulation only |
| `/clock` | gz via bridge | all nodes (sim) | ROS 2 topic | `rosgraph_msgs/Clock` | sim time (sim only) |
| Tool output | `tools/*.py` | files / stdout | files | JSON | offline reports, not robot comms |

### 4.2 JSON, ASCII, UTF-8 and ROS 2 messages

- **ASCII** is a *character encoding*: 128 code points, 7 bits each. It says how characters map to bytes and
  nothing about structure.
- **UTF-8** is a *character encoding* for all of Unicode. It is byte-for-byte identical to ASCII for those 128
  characters. ROS 2 `string` fields are UTF-8 (ASCII-compatible).
- **JSON** is a *structured text serialization format* (objects, arrays, numbers, strings, booleans, null). JSON
  text is encoded in UTF-8. JSON is therefore not an alternative to ASCII: a JSON message made only of ASCII
  characters *is* an ASCII byte stream. The real choice is between structured text (JSON or CSV-like), an
  ad-hoc text line format, and a binary format.
- **ROS 2 typed messages** (`.msg`/`.srv`/`.action`) are the native mechanism. The schema is known at compile time,
  the binary CDR encoding goes over DDS, and the frame/stamp conventions, QoS and tooling (`ros2 topic echo`, rosbag,
  RViz) all come with it. They do not use JSON or ASCII on the wire.

### 4.3 Findings and recommendation

1. **Inside the ROS graph, keep ROS 2 typed messages.** Every control and sensor path above already uses one.
   Converting them to JSON or ASCII strings would lose type checking, units and frame conventions,
   rosbag/RViz support and bandwidth (a 360-ray scan as JSON text is roughly 5–10× its CDR size), and gain nothing.
2. **JSON in `std_msgs/String`** is used only for status/telemetry (`mission_status`, `/localization/status`,
   `/localization/candidates`). Those are human- and tool-facing and change shape often, which is a reasonable use. One
   control decision depends on it: mission_state_machine reads `/localization/status` JSON. If that interface needs
   to be frozen later, a custom typed `.msg` would be the upgrade. That would need a new `ament_cmake` interface package,
   so it is not done here.
3. **No external hardware link exists in the code yet.** No serial or microcontroller protocol was found, so there
   is nothing to convert. The JSON-vs-ASCII question only applies to a link that the hardware team has not
   specified (for example a motor-controller MCU on UART/USB). **Nothing was implemented.** If and when such a link is defined,
   the design should follow from its requirements (rate, bandwidth, MCU RAM, required integrity). As a
   starting point for that discussion only:
   - Low-rate command/status to a small MCU where humans debug with a serial terminal: an **ASCII line
     protocol** is appropriate. Example framing: `$<TYPE>,<f1>,<f2>,...*<CRC8 hex>\n` (NMEA-like).
     Fixed field order, SI units in the field definitions (for example `$VEL,<v_mps>,<w_radps>*hh`). Reject lines that
     are too long, fail the checksum, have the wrong field count, or have out-of-range values. Stop the motors
     if no valid command arrives within a watchdog period. Test with loopback and pseudo-terminal (`socat`) fixtures,
     including corrupted and truncated frames.
   - High-rate or bandwidth-sensitive streams (encoders at ≥ 100 Hz, IMU): a **binary** frame (for example COBS
     framing + fixed little-endian struct + CRC-16) is more robust and compact than ASCII.
   - JSON on an MCU link costs RAM and parsing time and has no integrity check of its own. It only pays off
     if the far end is a Linux computer, not an MCU.
   - Whatever the format, a ROS 2 driver node should end the link and republish it as the typed topics listed
     in `docs/hardware_interfaces.md`, so the autonomy stack never sees the wire format.

---------------------------------------------------------------------------------------------

## 5. Implementation and validation (2026-11-04)

Implemented as proposed in section 3. Nothing is committed. Section 4 required no protocol change.

### 5.1 Files

| Status | File | What |
|---|---|---|
| added | `urdf/cac_bot/cac_bot.urdf.xacro` | CAD adapter (`sim:=`, `ros2_control:=` args) |
| added | `urdf/cac_bot/source/{CAC_Bot_fusion_export.urdf, controller_ros1.yaml, SHA256SUMS}` | provenance: the original export, unmodified |
| added | `meshes/cac_bot/*.stl` (7) | byte-identical CAD meshes |
| added | `config/robots.yaml` | per-robot xacro, Nav2 footprint, actuator topics, mission support |
| added | `cac_sim/bringup.py` | shared launch building blocks |
| added | `launch/cac_hardware.launch.py`, `launch/robot_description.launch.py` | hardware and model-only entry points |
| added | `docs/hardware_interfaces.md`, this file | contracts and audit |
| added | `test/test_cac_bot_model.py` (12), `test/test_launch_split.py` (9) | new tests |
| modified | `launch/cac_sim.launch.py` | uses `bringup`; new `robot` arg; same other args, same nodes and parameters |
| modified | `urdf/rover.urdf.xacro` | `sim` / `ros2_control` args. With `sim:=true` the expanded URDF is **identical** to HEAD |
| modified | `urdf/gazebo_plugins.xacro` | `position_controller` takes `initial:=0.0` (default keeps the rover unchanged) |
| modified | `config/ros_gz_bridge.yaml` | shared topics only; actuator topics now come from `robots.yaml` |
| modified | `package.xml` | `gazebo_ros gazebo_model_path` export (mesh resolution in gz); exec_depend slam_toolbox, joint_state_publisher_gui |
| modified | `test/test_container.py`, `test/test_eval_isolation.py` | read the merged bridge config, and the mission node from `bringup`; added a no-sim-in-hardware-launch check |
| modified | `README.md`, `config/slam_toolbox_params.yaml` (header comment) | docs |

### 5.2 Validation: all of it in SIMULATION or offline. No physical hardware was used.

| Check | Result |
|---|---|
| Unit tests `python3 -m pytest test/` | **180 passed** (158 before + 12 model + 9 launch + 1 eval-isolation) |
| `colcon build --symlink-install --packages-select cac_sim` | OK |
| `xacro` + `check_urdf` for cac_bot (`sim:=true`/`false`) and rover | OK. Tree rooted at `base_footprint` |
| rover URDF vs HEAD (`sim:=true`) | identical. `sim:=false`: 0 of 7 Gazebo plugins |
| `gz sdf -p` cac_bot | joints, sensors (`/scan`, `/imu`, `/camera`) and frame ids kept |
| Export data preserved | masses, inertias, joint origins, limits and mesh offsets equal to the export (test) |
| Footprint/envelope | footprint contains the model over the whole arm sweep; max height 0.65 m; stowed fits 1.5 × 0.75 × 0.75 m (test) |
| `cac_hardware.launch.py navigation:=true` (real launch, 25 s, no robot) | 18 processes started, **no gz / bridge / spawn process**, `use_sim_time` False on every node queried, sensor topics have 0 publishers (no drivers: expected) |
| `cac_sim.launch.py robot:=cac_bot randomize:=false` (Gazebo, headless server) | spawned and level at rest; all 9 joints on `/joint_states`; `/scan`, `/imu`, `/camera/image`, `/camera/points` publishing; full TF tree. 0.2 m/s for 5 s → **0.992 m along the heading, 0.000 m sideways, 0.0° yaw** (wheel-axis fix confirmed). 0.4 rad/s for 4 s → 76.8° of 91.7° (skid-steer slip), centre drift 0.000 m. Arm commands 1.2 / 2.3 / 0.2 rad → 1.225 / 2.382 / 0.136 rad after 4 s each; it holds 0.200 exactly at rest. Gate 0.10 m → 0.089 m after 3 s. Mission node not started (by design). Nav2 logs "map frame does not exist" until the camera sees the start-zone markers: without the rover mission's localization spin, an operator has to turn the robot toward the markers. |
| Rover mission regression, seed 2, frozen ws `~/MOVIS/suite_results/ws_launch_split_2026-11-04` | **PASS**: COMPLETE, 2/2 cycles, 1.0385 L in the target (simulated), run 433.4 s, loc error mean/max 0.064/0.112 m, no wall/boulder/crater contact. The 2026-10-19 baseline for the same seed: PASS, 2/2, 1.0385 L, 435.0 s, 0.093/0.135 m. Results: `~/MOVIS/suite_results/suite_launch_split_2026-11-04`. Only one seed was re-run. |
| Interfaces in section 4 vs code | all 30 publisher/subscription/service/client/action names in `cac_sim/*.py` appear in the table (script check) |

### 5.3 Known limitations (new)

- cac_bot arm and gate gains are simulation placeholders. A step takes more than 4 s to settle (error 0.03–0.08 rad).
- cac_bot sensor poses are placeholders, the LiDAR self-filter makes the chassis transparent to the
  LiDAR (as on the rover), and the raised arm (above ~0.6 rad) blocks the camera.
- With robot:=cac_bot, arena_layout still places the start pose using the rover footprint in
  `arena_params.yaml` (larger, so conservative).
- The Gazebo entity is still named `cac_rover` for both models, for compatibility with the tools.
