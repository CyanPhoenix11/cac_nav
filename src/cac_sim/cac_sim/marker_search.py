#!/usr/bin/env python3
"""Initial marker search for robots that run without the mission node.

marker_localizer publishes map -> odom only after it has seen the start-zone
ArUco markers (localization/status "initialized"). With robot:=rover the
mission state machine's LOCALIZE state turns the robot in place until that
happens. A robot whose config/robots.yaml entry has `mission: false`
(robot:=cac_bot) has no mission node, so nothing turned it. When it spawned
facing away from the markers (seed 42: yaw 0, all five markers behind or more
than 70 deg to the side), the map frame never appeared. Nav2's global costmap
and planner then waited forever, and RViz (fixed frame `map`) could not place
the model.

This node runs exactly the LOCALIZE step of cac_sim/mission_state_machine.py
and nothing else. It uses the same parameters and defaults
(test/test_launch_split.py checks they match):
  - wait for odom -> base_footprint (simulation + EKF up);
  - turn in place in steps: localize_spin_rate for 1.2 s, then hold still for
    1.0 s, because marker_localizer ignores frames taken while turning;
  - publish zero velocity and exit once localization is initialized, or after
    localize_timeout_sec (logged as an error, the robot is left stopped).

It sends nothing after that. Nav2 goals and teleop take over /cmd_vel.
Started by launch/cac_sim.launch.py only (simulation, autonomy:=true, robot
without a mission node). The hardware launch never moves the robot on its own.
"""
import json
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

ROTATE_SEC = 1.2   # mission_state_machine._handle_localize
PERIOD_SEC = 2.2


class MarkerSearch(Node):

    def __init__(self):
        super().__init__('marker_search')
        self.declare_parameter('localize_spin_rate', 0.35)   # rad/s, as mission_state_machine
        self.declare_parameter('localize_timeout_sec', 90.0)
        self.declare_parameter('localize_max_rot_rad', 9.42)
        self._cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        self._initialized = False
        self._fixes = 0
        self._t0 = None
        self._prev_yaw = None
        self._rot_rad = 0.0
        self.done = False
        self.create_subscription(String, '/localization/status', self._on_status, 10)
        self._timer = self.create_timer(0.1, self._tick)

    def _on_status(self, msg: String):
        try:
            st = json.loads(msg.data)
        except ValueError:
            return
        self._initialized = bool(st.get('initialized'))
        self._fixes = int(st.get('fixes', 0) or 0)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _finish(self, ok: bool, text: str):
        self._cmd.publish(Twist())
        (self.get_logger().info if ok else self.get_logger().error)(text)
        self._timer.cancel()
        self.done = True

    def _tick(self):
        try:
            q = self._tf.lookup_transform('odom', 'base_footprint', Time()).transform.rotation
        except TransformException:
            return
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self._t0 is None:
            self._t0 = self._now()
            self._prev_yaw = yaw
            self.get_logger().info('No mission node for this robot: turning in place to find the start-zone '
                                   'markers (same steps as the mission LOCALIZE state)...')
        else:
            self._rot_rad += abs(math.atan2(math.sin(yaw - self._prev_yaw), math.cos(yaw - self._prev_yaw)))
            self._prev_yaw = yaw
        elapsed = self._now() - self._t0
        if self._initialized:
            return self._finish(True, f'Localized from markers after {elapsed:.1f} s ({self._fixes} fixes); '
                                      'map frame available, stopping.')
        if elapsed > self.get_parameter('localize_timeout_sec').value:
            return self._finish(False, 'No marker fix within localize_timeout_sec: map -> odom is not published, '
                                       'Nav2 cannot activate. Turn the robot toward the start-zone markers.')
        if self._rot_rad >= self.get_parameter('localize_max_rot_rad').value:
            return self._finish(False, 'No marker fix within localize_max_rot_rad: stopping rotation to avoid '
                                       'digging into sand. Turn the robot toward the start-zone markers.')
        twist = Twist()
        if elapsed % PERIOD_SEC < ROTATE_SEC:
            twist.angular.z = float(self.get_parameter('localize_spin_rate').value)
        self._cmd.publish(twist)


def main():
    rclpy.init()
    node = MarkerSearch()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node._cmd.publish(Twist())
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
