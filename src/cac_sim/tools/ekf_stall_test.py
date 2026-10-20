#!/usr/bin/env python3
"""Does an EKF processing stall lose heading? (TEST TOOL ONLY)

    tools/with_sim.sh <out> 400 "randomize:=false autonomy:=false" python3 tools/ekf_stall_test.py --out <out>/stall

For each pause D (0 = control): hold still, measure (EKF odom yaw - ground-truth yaw);
turn in place at 0.35 rad/s for 6 s and, 2 s into the turn, freeze the ekf_node process
(SIGSTOP) for D seconds (wall), then SIGCONT; hold still and measure again. The change is
the heading the EKF lost to the stall. Gazebo keeps running (and /imu keeps publishing)
during the pause, as when the EKF misses its update rate under load. randomize:=false
spawns at yaw 0, where odom starts. Ground truth is used only for measurement.
"""
import argparse
import json
import math
import os
import signal
import subprocess
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from tf2_ros import Buffer, TransformException, TransformListener


def yaw_q(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class S(Node):
    def __init__(self):
        super().__init__('ekf_stall_test')
        self.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.tf = Buffer()
        self.tl = TransformListener(self.tf, self)
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.gt = None

    def gt_reader(self, proc):
        for line in proc.stdout:
            try:
                poses = json.loads(line)['pose']
            except (ValueError, KeyError):
                continue
            for p in poses:
                if p.get('name') == 'cac_rover':
                    q = p.get('orientation', {})
                    w, x, y, z = q.get('w', 1.0), q.get('x', 0.0), q.get('y', 0.0), q.get('z', 0.0)
                    self.gt = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def spin_for(self, sec, wz=0.0, on=None):
        t0 = self.now()
        tw = Twist()
        tw.angular.z = wz
        fired = False
        while rclpy.ok() and self.now() - t0 < sec:
            if on and not fired and self.now() - t0 >= on[0]:
                fired = True
                on[1]()
            self.cmd.publish(tw)
            rclpy.spin_once(self, timeout_sec=0.01)
        self.cmd.publish(Twist())

    def err(self):
        vals = []
        t0 = self.now()
        while self.now() - t0 < 1.0:
            rclpy.spin_once(self, timeout_sec=0.01)
            try:
                e = yaw_q(self.tf.lookup_transform('odom', 'base_footprint', rclpy.time.Time()).transform.rotation)
            except TransformException:
                continue
            if self.gt is not None:
                vals.append(math.degrees(math.atan2(math.sin(e - self.gt), math.cos(e - self.gt))))
        return sum(vals) / len(vals) if vals else float('nan')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--pauses', default='0,0.2,0.5,1.0,0')
    a = ap.parse_args()
    pid = int(subprocess.run(['pgrep', '-f', 'ekf_node'], capture_output=True, text=True).stdout.split()[0])
    rclpy.init()
    n = S()
    gz = subprocess.Popen(['gz', 'topic', '-e', '--json-output', '-t', '/world/cac_arena/dynamic_pose/info'],
                          stdout=subprocess.PIPE, text=True)
    threading.Thread(target=n.gt_reader, args=(gz,), daemon=True).start()
    while rclpy.ok() and n.gt is None:
        rclpy.spin_once(n, timeout_sec=0.1)
    n.spin_for(3.0)
    res = []
    for d in [float(v) for v in a.pauses.split(',')]:
        before = n.err()

        def stall(d=d):
            if d > 0:
                os.kill(pid, signal.SIGSTOP)
                time.sleep(d)
                os.kill(pid, signal.SIGCONT)
        n.spin_for(6.0, 0.35, on=(2.0, stall))
        n.spin_for(2.0)
        after = n.err()
        r = {'pause_s': d, 'err_before_deg': round(before, 3), 'err_after_deg': round(after, 3),
             'lost_deg': round(after - before, 3),
             'expected_if_dropped_deg': round(math.degrees(0.35 * max(0.0, d - 0.1)), 2)}
        res.append(r)
        print(json.dumps(r), flush=True)
    gz.kill()
    with open(a.out + '.json', 'w') as f:
        json.dump(res, f, indent=1)
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
