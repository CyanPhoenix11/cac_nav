#!/usr/bin/env python3
"""Where does heading error come from during in-place turns? (TEST TOOL ONLY)

    tools/with_sim.sh <out> 600 "randomize:=false autonomy:=false" \
        python3 tools/heading_check.py --out <out>/heading

The rover turns in place in the mission's patterns (stepped marker search, survey sweep,
scan stops, full turns at 0.35 rad/s); after each segment it holds still and records
the yaw from four sources, all relative to the spawn heading (randomize:=false spawns at
yaw 0, where odom starts):
  gt      Gazebo ground truth (/world/cac_arena/pose/info, entity cac_rover)
  ekf     odom->base_footprint (robot_localization: gyro yaw rate only)
  gyro    this tool's own integration of /imu angular_velocity.z over header stamps
  wheel   /odom_raw (DiffDrive wheel odometry)
plus /imu stamp gaps (> 2 nominal periods) and how many /imu messages this tool received
vs. the stamps' span. Ground truth is used only here, for measurement.
"""
import argparse
import json
import math
import subprocess

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu
from tf2_ros import Buffer, TransformException, TransformListener


def yaw_q(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def gz_yaw():
    out = subprocess.run(['gz', 'topic', '-e', '-t', '/world/cac_arena/pose/info', '-n', '1', '--json-output'],
                         capture_output=True, text=True, timeout=20).stdout
    for p in json.loads(out.splitlines()[0])['pose']:
        if p['name'] == 'cac_rover':
            q = p['orientation']
            w, x, y, z = q.get('w', 1), q.get('x', 0), q.get('y', 0), q.get('z', 0)
            return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return None


class H(Node):
    def __init__(self):
        super().__init__('heading_check')
        self.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.tf = Buffer()
        self.tl = TransformListener(self.tf, self)
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.gyro_yaw, self.last_stamp, self.n_imu, self.gaps, self.first = 0.0, None, 0, [], None
        self.wheel = None
        self.create_subscription(Imu, '/imu', self.on_imu, 200)
        self.create_subscription(Odometry, '/odom_raw', lambda m: setattr(self, 'wheel', yaw_q(m.pose.pose.orientation)), 10)

    def on_imu(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.last_stamp is not None:
            dt = t - self.last_stamp
            if dt > 0.025:
                self.gaps.append([round(self.last_stamp, 3), round(dt, 3)])
            if 0 < dt < 1.0:
                self.gyro_yaw += m.angular_velocity.z * dt
        else:
            self.first = t
        self.last_stamp = t
        self.n_imu += 1

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def drive(self, wz, sec):
        t0 = self.now()
        tw = Twist()
        tw.angular.z = float(wz)
        while rclpy.ok() and self.now() - t0 < sec:
            self.cmd.publish(tw)
            rclpy.spin_once(self, timeout_sec=0.02)
        self.cmd.publish(Twist())

    def hold(self, sec):
        t0 = self.now()
        while rclpy.ok() and self.now() - t0 < sec:
            self.cmd.publish(Twist())
            rclpy.spin_once(self, timeout_sec=0.02)

    def ekf(self):
        try:
            return yaw_q(self.tf.lookup_transform('odom', 'base_footprint', rclpy.time.Time()).transform.rotation)
        except TransformException:
            return None

    def sample(self, tag, commanded):
        self.hold(2.0)
        g, e = gz_yaw(), self.ekf()
        d = lambda a: None if a is None or g is None else round(math.degrees(wrap(a - g)), 2)  # noqa: E731
        span = (self.last_stamp - self.first) if self.first is not None else 0
        r = {'tag': tag, 'commanded_total_deg': round(math.degrees(commanded), 1),
             'gt_deg': round(math.degrees(g), 2) if g is not None else None,
             'ekf_minus_gt': d(e), 'gyro_minus_gt': d(self.gyro_yaw), 'wheel_minus_gt': d(self.wheel),
             'imu_msgs': self.n_imu, 'imu_expected': int(span * 100) + 1, 'imu_gaps': len(self.gaps)}
        print(json.dumps(r), flush=True)
        return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    rclpy.init()
    n = H()
    while rclpy.ok() and (n.ekf() is None or n.last_stamp is None or n.wheel is None):
        rclpy.spin_once(n, timeout_sec=0.1)
    res = [n.sample('start', 0.0)]
    total = 0.0
    # 1. stepped marker search: 8 x (turn 1.2 s at +0.35, hold 1.0 s)
    for _ in range(8):
        n.drive(0.35, 1.2)
        total += 0.35 * 1.2
        n.hold(1.0)
    res.append(n.sample('marker_search_+3.36rad', total))
    # 2. survey sweep: back to -60 deg then +60 in 30 deg steps (closed loop on the EKF yaw)
    for target in (-60, -30, 0, 30, 60, 0):
        tgt = math.radians(target)
        for _ in range(400):
            e = wrap(tgt - (n.ekf() or 0.0))
            if abs(e) < math.radians(2):
                break
            n.drive(math.copysign(min(0.35, max(0.1, abs(e))), e), 0.1)
        n.hold(1.2)
    res.append(n.sample('survey_sweep_back_to_0', 0.0))
    # 3. scan stops: +-50 deg and back, 4 times
    for _ in range(4):
        for target in (-50, 50, 0):
            tgt = math.radians(target)
            for _ in range(400):
                e = wrap(tgt - (n.ekf() or 0.0))
                if abs(e) < math.radians(3):
                    break
                n.drive(math.copysign(min(0.35, max(0.1, abs(e))), e), 0.1)
            n.hold(1.0)
    res.append(n.sample('scan_stops_x4', 0.0))
    # 4. full turns at 0.35 rad/s: +2 pi, then -2 pi
    n.drive(0.35, 2 * math.pi / 0.35)
    res.append(n.sample('full_turn_+', 2 * math.pi))
    n.drive(-0.35, 2 * math.pi / 0.35)
    res.append(n.sample('full_turn_-', 0.0))
    # 5. 180 deg turn and back (the discharge turn-around), twice
    for k in range(2):
        n.drive(0.35, math.pi / 0.35)
        res.append(n.sample(f'turnaround_{k}_+pi', math.pi))
        n.drive(-0.35, math.pi / 0.35)
        res.append(n.sample(f'turnaround_{k}_back', 0.0))
    with open(a.out + '.json', 'w') as f:
        json.dump({'samples': res, 'imu_gaps': n.gaps[:200]}, f, indent=1)
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
