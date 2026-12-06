# Hardware integration interfaces (`cac_hardware.launch.py`)

This is the contract between the shared autonomy stack and the components the
**hardware / SLAM teams must supply**. Everything below is what the code already
consumes or publishes in simulation (checked against the source on 2026-11-04). Nothing here
names a driver package, because none has been chosen.

The hardware launch has been checked **on this development machine only**, with no robot
and no drivers. It brings up the graph without Gazebo and every node runs on wall-clock
time. **No physical hardware has been tested.**

## 1. Launching

```bash
cd ~/Caterpillar_2027 && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install --packages-select cac_sim
source install/setup.bash

# robot description + EKF + start-zone marker localizer (default robot:=cac_bot)
ros2 launch cac_sim cac_hardware.launch.py

# SLAM team: slam_toolbox instead of markers, with RViz
ros2 launch cac_sim cac_hardware.launch.py localization:=slam_toolbox use_rviz:=true

# SLAM team running their own map->odom node: EKF only
ros2 launch cac_sim cac_hardware.launch.py localization:=external

# with the team's drivers and navigation
ros2 launch cac_sim cac_hardware.launch.py drivers_launch:=/abs/path/team_drivers.launch.py navigation:=true

# bench check of the model and frames without any driver (GUI joint sliders)
ros2 launch cac_sim cac_hardware.launch.py joint_state_gui:=true use_rviz:=true
```

| Argument | Default | Meaning |
|---|---|---|
| `robot` | `cac_bot` | model from `config/robots.yaml` (`cac_bot` = the CAD model, `rover` = the sim design) |
| `localization` | `markers` | `markers` (EKF + marker_localizer), `slam_toolbox` (EKF + slam_toolbox online_async, `config/slam_toolbox_params.yaml`), `external` (EKF only), `none` |
| `navigation` | `false` | wall_filter, arena_boundary_publisher, crater_detector, perception_node, Nav2 |
| `mission` | `false` | mission_state_machine. Refused for `cac_bot`: there is no mission workflow for the 1-DOF arm yet |
| `autonomy` | `false` | lets the mission run on its own. Needs `mission:=true`; never on by default |
| `drivers_launch` | `''` | absolute path of the team's driver launch file (any format), included as-is |
| `ros2_control` | `''` | absolute path of an xacro file with a `<ros2_control>` block, merged into the description |
| `joint_state_gui` | `false` | joint_state_publisher_gui stands in for joint drivers (bench only) |
| `use_rviz` | `false` | RViz with `rviz/cac_sim.rviz` |

Not started: Gazebo, the spawn, ros_gz_bridge, world generation, `/clock`, obstacle
ground truth and the material visualizer. ROS discovery is **not** restricted to
localhost here (the simulation does restrict it), so set `ROS_DOMAIN_ID` per robot.

## 2. Topics the drivers must PUBLISH

| Topic | Type | Frame / content | Consumer | Notes |
|---|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | `header.frame_id` = `lidar_link` | wall_filter → `/scan_filtered` | 360° planar scan. wall_filter assumes the scan plane is **0.10 m** above the ground (`lidar_height`); change the parameter and the URDF together. |
| `/imu` | `sensor_msgs/Imu` | `imu_link` | EKF, wall_filter | EKF fuses roll/pitch, gyro and accel. **Yaw is never fused** (no magnetometer: rules). |
| `/odom_raw` | `nav_msgs/Odometry` | `odom` → `base_footprint` | EKF | wheel odometry. Only vx and vy are fused. The driver must **not** broadcast the `odom→base_footprint` TF itself: the EKF is the only publisher. |
| `/camera/image` | `sensor_msgs/Image` (bgr8/rgb8) | any | marker_localizer | ArUco DICT_4X4_50 detection |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | calibrated K, D | marker_localizer | |
| `/camera/points` | `sensor_msgs/PointCloud2` | header frame must exist in TF | crater_detector | organized or unorganized xyz cloud of the ground ahead |
| `/joint_states` | `sensor_msgs/JointState` | joint names as in the URDF | robot_state_publisher, mission | all non-fixed joints (wheels optional for TF but expected) |

marker_localizer looks up the camera pose with the parameter `camera_frame`
(default `camera_optical_link`, the URDF's optical frame: z forward, x right,
y down). A driver that publishes its own optical frame must either use these names
or the team must set the parameter.

## 3. Topics the drivers must SUBSCRIBE to

| Topic | Type | Units | Robot |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | `linear.x` m/s, `angular.z` rad/s | both |
| `/arm/arm_joint/cmd` | `std_msgs/Float64` | rad, 0 … 2.4086, positive raises the bucket | cac_bot |
| `/container/gate_slide_joint/cmd` | `std_msgs/Float64` | m, 0 (closed) … 0.13 (open, up) | cac_bot |
| `/arm/{boom,stick,bucket}_joint/cmd` | `std_msgs/Float64` | rad | rover |
| `/container/gate_joint/cmd` | `std_msgs/Float64` | rad, 0 = closed | rover |
| `/container/pusher_joint/cmd` | `std_msgs/Float64` | m, 0 = home | rover |

These are position set-points, as in the simulation's gz `JointPositionController`.
A driver built on ros2_control (for example a forward_command_controller) has to
remap or relay them. The list per robot is `actuators` in `config/robots.yaml`.

## 4. TF

```
map ──(marker_localizer | slam_toolbox | team node)──> odom ──(EKF)──> base_footprint
base_footprint ─> base_link ─> chassis_link ─> {wheels, arm_link, gate_link}     (robot_state_publisher)
base_link ─> lidar_link, imu_link, camera_link ─> camera_optical_link              (robot_state_publisher)
```

Exactly one node may publish each of `map→odom` and `odom→base_footprint`.

**The sensor mount poses in `urdf/cac_bot/cac_bot.urdf.xacro` are placeholders**
(`cac_bot_lidar_xyz`, `cac_bot_imu_xyz`, `cac_bot_camera_xyz`, `cac_bot_camera_rpy`). The
CAD has no sensors. The hardware team must measure the real mounts and replace
those four properties.

## 5. ros2_control

The simulation does not use ros2_control. `controller_manager` and `gz_ros2_control`
are not installed on the simulation machine, and the gz-native systems carry the validated
behaviour. The hardware side can still use it:

1. Write an xacro file holding only the block, for example:
   ```xml
   <robot xmlns:xacro="http://www.ros.org/wiki/xacro">
     <ros2_control name="cac_bot_hw" type="system">
       <hardware><plugin><!-- team's hardware_interface plugin --></plugin></hardware>
       <joint name="front_left_wheel_joint"><command_interface name="velocity"/><state_interface name="position"/><state_interface name="velocity"/></joint>
       <!-- front_right / rear_left / rear_right, arm_joint, gate_slide_joint -->
     </ros2_control>
   </robot>
   ```
2. `ros2 launch cac_sim cac_hardware.launch.py ros2_control:=/abs/path/cac_bot_ros2_control.xacro drivers_launch:=/abs/path/controllers.launch.py`.
   The team's launch file starts `controller_manager` (`ros2_control_node`) and the spawners.
   If a diff_drive_controller is used, it should publish `/odom_raw` with `enable_odom_tf: false`
   and take `/cmd_vel` (the EKF owns the odometry TF).

## 6. Open items for the hardware team

- Real masses: the CAD gives 260.5 kg against the 80 kg rule limit, which almost certainly reflects CAD material densities.
- Actuator types, effort and velocity limits (the export has defaults of 100/100), encoder resolution.
- Sensor models and mount poses (section 4), camera calibration, the LiDAR scan height.
- What the arm's zero is on the real robot. In the CAD, zero puts the bucket 1.6 cm below the wheel contact plane.
- How the bucket, the chassis box and the front slide gate move the material. The mission port depends on it.
- The format of any microcontroller link (serial or CAN). None exists in the code; see the
  communication audit in `docs/urdf_launch_comm_audit_2026-11-04.md`, section 4.
