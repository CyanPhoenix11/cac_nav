#!/usr/bin/env python3
"""Odometry-heading trace during a real mission start (TEST TOOL ONLY).

    tools/with_sim.sh <out> 300 "randomize:=false" python3 tools/odom_trace.py --out <out>/trace --duration 240

Logs at 20 Hz (wall and sim time): Gazebo ground-truth yaw (streamed), the EKF's
odom->base_footprint yaw, map->odom, the mission state; plus every /imu stamp gap and
every marker candidate (/localization/candidates) with its outcome. With randomize:=false
the rover spawns at yaw 0 where odom starts, so ekf_yaw - gt_yaw is the odometry heading
error directly. EKF "Failed to meet update rate" lines in the launch log carry wall
timestamps; the rows' wall times align them. Ground truth is used only for measurement.
"""
import argparse
import csv
import json
import math
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


def yaw_q(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Trace(Node):
    def __init__(self):
        super().__init__('odom_trace')
        self.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.tf = Buffer()
        self.tl = TransformListener(self.tf, self)
        self.gt, self.state, self.last_imu, self.n_imu = None, '', None, 0
        self.gaps, self.cands = [], []
        self.create_subscription(Imu, '/imu', self.on_imu, 500)
        self.create_subscription(String, '/mission_state', lambda m: setattr(self, 'state', m.data), 10)
        self.create_subscription(String, '/localization/candidates', self.on_cand, 50)

    def on_imu(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.last_imu is not None and t - self.last_imu > 0.025:
            self.gaps.append({'wall': round(time.time(), 3), 'stamp': round(self.last_imu, 3),
                              'gap': round(t - self.last_imu, 3)})
        self.last_imu = t
        self.n_imu += 1

    def on_cand(self, m):
        try:
            c = json.loads(m.data)
        except ValueError:
            return
        self.cands.append({'wall': round(time.time(), 3), 'stamp': c.get('t'), 'ids': c.get('ids'),
                           'multi': c.get('multi'), 'base_yaw_deg': round(math.degrees(c['base'][2]), 2),
                           'gt_yaw_deg': None if self.gt is None else round(math.degrees(self.gt[2]), 2),
                           'range': c.get('range'), 'outcome': c.get('outcome')})

    def gt_reader(self, proc):
        for line in proc.stdout:
            try:
                poses = json.loads(line)['pose']
            except (ValueError, KeyError):
                continue
            for p in poses:
                if p.get('name') == 'cac_rover':
                    pos, q = p.get('position', {}), p.get('orientation', {})
                    w, x, y, z = q.get('w', 1.0), q.get('x', 0.0), q.get('y', 0.0), q.get('z', 0.0)
                    self.gt = (pos.get('x', 0.0), pos.get('y', 0.0),
                               math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
                    break

    def tf_yaw(self, a, b):
        try:
            return yaw_q(self.tf.lookup_transform(a, b, rclpy.time.Time()).transform.rotation)
        except TransformException:
            return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--duration', type=float, default=240.0)
    a = ap.parse_args()
    rclpy.init()
    n = Trace()
    gz = subprocess.Popen(['gz', 'topic', '-e', '--json-output', '-t', '/world/cac_arena/dynamic_pose/info'],
                          stdout=subprocess.PIPE, text=True)
    threading.Thread(target=n.gt_reader, args=(gz,), daemon=True).start()
    rows, t0, nxt = [], time.time(), 0.0
    while rclpy.ok() and time.time() - t0 < a.duration:
        rclpy.spin_once(n, timeout_sec=0.01)
        if time.time() - t0 < nxt or n.gt is None:
            continue
        nxt += 0.05
        e, mo = n.tf_yaw('odom', 'base_footprint'), n.tf_yaw('map', 'odom')
        d = None if e is None else math.degrees(math.atan2(math.sin(e - n.gt[2]), math.cos(e - n.gt[2])))
        rows.append({'wall': round(time.time(), 3), 'sim': round(n.get_clock().now().nanoseconds / 1e9, 3),
                     'state': n.state, 'gt_yaw': round(math.degrees(n.gt[2]), 3),
                     'ekf_yaw': None if e is None else round(math.degrees(e), 3),
                     'ekf_minus_gt': None if d is None else round(d, 3),
                     'map_odom_yaw': None if mo is None else round(math.degrees(mo), 3), 'imu_n': n.n_imu})
    gz.kill()
    with open(a.out + '.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    with open(a.out + '.json', 'w') as f:
        json.dump({'imu_gaps': n.gaps, 'candidates': n.cands}, f, indent=1)
    print(json.dumps({'rows': len(rows), 'imu_gaps': len(n.gaps), 'candidates': len(n.cands),
                      'final_ekf_minus_gt': rows[-1]['ekf_minus_gt'] if rows else None}))
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
