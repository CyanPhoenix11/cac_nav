#!/usr/bin/env python3
"""What makes the crater detector mark cells on flat ground? (TEST TOOL ONLY)

    tools/with_sim.sh <out> 600 "randomize:=false autonomy:=false material_visual:=false" \
        python3 tools/crater_false_test.py --out <out>/craterfalse

randomize:=false has no craters, so every confirmed cell is false. The rover gets a marker
fix (stepped turn, as the mission's search), faces east again and then stays put while,
phase by phase (each --phase-sec), one candidate cause is added in front of the camera:
  control   nothing
  arm       the mission's dig -> lift -> transfer -> pour -> stow arm motions, twice
  dig_marks material_visualizer's dig-mark discs, 0.8-1.0 m ahead
  pile      material_visualizer's berm-pile cone (0.7 L), 1.5 m ahead
With --east-wall it then drives east (straight, closed loop on the localized pose) and
holds at the mission's excavation (x 2.35) and discharge (x 3.5) positions facing the
east wall, then turns to face west and back (the mission's turn-around):
  east_x2.35, east_x2.9, east_x3.5, turn_west, turn_east
It records /crater_cells (count and positions) at the end of each phase. Ground truth is
not used; the spawned visuals are the visualizer's own SDF.
"""
import argparse
import json
import math
import subprocess

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import JointState, PointCloud2
from std_msgs.msg import Float64, String
from tf2_ros import Buffer, TransformException, TransformListener

from cac_sim.material_visualizer import dig_mark_sdf, pile_sdf

ARM = ('boom_joint', 'stick_joint', 'bucket_joint')


def yaw_q(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class T(Node):
    def __init__(self):
        super().__init__('crater_false_test')
        self.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.tf = Buffer()
        self.tl = TransformListener(self.tf, self)
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.arm = {j: self.create_publisher(Float64, f'/arm/{j}/cmd', 10) for j in ARM}
        self.cells, self.loc, self.js = [], {}, {}
        self.create_subscription(PointCloud2, '/crater_cells', self.on_cells, 5)
        self.create_subscription(String, '/localization/status', self.on_loc, 5)
        self.create_subscription(JointState, '/joint_states',
                                 lambda m: self.js.update(dict(zip(m.name, m.position))), 20)

    def on_loc(self, m):
        try:
            self.loc = json.loads(m.data)
        except ValueError:
            pass

    def on_cells(self, m):
        if m.width == 0:
            self.cells = []
            return
        pts = np.frombuffer(bytes(m.data), dtype=np.float32).reshape(-1, m.point_step // 4)[:, :2]
        self.cells = [[round(float(x), 3), round(float(y), 3)] for x, y in pts]

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def wait(self, sec, wz=0.0):
        t0 = self.now()
        tw = Twist()
        tw.angular.z = wz
        while rclpy.ok() and self.now() - t0 < sec:
            self.cmd.publish(tw)
            rclpy.spin_once(self, timeout_sec=0.02)
        self.cmd.publish(Twist())

    def pose(self):
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform
        except TransformException:
            return None
        return t.translation.x, t.translation.y, yaw_q(t.rotation)

    def arm_path(self, poses, speed=0.5):
        q = [self.js.get(j, 0.0) for j in ARM]
        for p in poses:
            n = max(1, int(max(abs(b - a) for a, b in zip(q, p)) / speed / 0.05))
            for k in range(1, n + 1):
                for j, a, b in zip(ARM, q, p):
                    self.arm[j].publish(Float64(data=a + (b - a) * k / n))
                self.wait(0.05)
            q = list(p)
            self.wait(0.8)


def gz_create(sdf):
    subprocess.run(['gz', 'service', '-s', '/world/cac_arena/create', '--reqtype', 'gz.msgs.EntityFactory',
                    '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req',
                    f'sdf: "{sdf}" allow_renaming: false'], capture_output=True, text=True, timeout=10)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--phase-sec', type=float, default=40.0)
    ap.add_argument('--east-wall', action='store_true')
    ap.add_argument('--skip-static', action='store_true')
    a = ap.parse_args()
    with open(get_package_share_directory('cac_sim') + '/config/arm_params.yaml') as f:
        armp = yaml.safe_load(f)['/**']['ros__parameters']['arm']

    def seq(k):
        return [armp[k][i:i + 3] for i in range(0, len(armp[k]), 3)]
    rclpy.init()
    n = T()
    # marker fix: stepped turn (as the mission's search) until initialized
    for _ in range(40):
        if n.loc.get('initialized'):
            break
        n.wait(1.2, 0.35)
        n.wait(1.0)
    # face east (map yaw 0) again
    for _ in range(600):
        p = n.pose()
        if p is not None and abs(p[2]) < math.radians(2):
            break
        e = 0.0 if p is None else -p[2]
        n.wait(0.05, math.copysign(min(0.3, max(0.08, abs(e))), e))
    n.wait(2.0)
    p = n.pose()
    res = {'pose': p, 'phases': []}

    def phase(name, action=None):
        before = len(n.cells)
        if action:
            action()
        n.wait(a.phase_sec)
        new = n.cells[before:] if len(n.cells) >= before else n.cells
        r = {'phase': name, 'cells_total': len(n.cells), 'new': len(n.cells) - before, 'new_cells': new[:80]}
        res['phases'].append(r)
        print(json.dumps({k: v for k, v in r.items() if k != 'new_cells'}), flush=True)
    phase('control')
    if not a.skip_static:
        phase('arm', lambda: [n.arm_path(seq('dig_sequence') + seq('verify_sequence') + seq('transfer_sequence')
                                         + seq('pour_sequence') + seq('stow_sequence')) for _ in range(2)])
        x, y, yaw = p
        c, s = math.cos(yaw), math.sin(yaw)
        phase('dig_marks', lambda: [gz_create(dig_mark_sdf(f'test_mark_{k}', x + c * d, y + s * d))
                                    for k, d in enumerate((0.8, 0.9, 1.0))])
        phase('pile', lambda: gz_create(pile_sdf('test_pile', x + c * 1.5, y + s * 1.5, 0.7e-3)))
    if a.east_wall:
        def drive_to(xg):
            t0 = n.now()
            while rclpy.ok() and n.now() - t0 < 90.0:
                q = n.pose()
                if q is not None and q[0] >= xg:
                    break
                tw = Twist()
                tw.linear.x = 0.25
                tw.angular.z = 0.0 if q is None else max(-0.2, min(0.2, -1.5 * q[1] - 1.0 * q[2]))
                n.cmd.publish(tw)
                rclpy.spin_once(n, timeout_sec=0.02)
            n.wait(0.5)

        def turn_to(yg):
            t0 = n.now()
            while rclpy.ok() and n.now() - t0 < 60.0:
                q = n.pose()
                if q is None:
                    n.wait(0.05)
                    continue
                e = math.atan2(math.sin(yg - q[2]), math.cos(yg - q[2]))
                if abs(e) < math.radians(2):
                    break
                n.wait(0.05, math.copysign(min(0.35, max(0.1, abs(e))), e))
            n.wait(0.5)
        a.phase_sec = 20.0
        for xg in (2.35, 2.9, 3.5):
            phase(f'east_x{xg}', lambda xg=xg: drive_to(xg))
            res['phases'][-1]['pose'] = n.pose()
        phase('turn_west', lambda: turn_to(math.pi))
        phase('turn_east', lambda: turn_to(0.0))
    with open(a.out + '.json', 'w') as f:
        json.dump(res, f, indent=1)
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
