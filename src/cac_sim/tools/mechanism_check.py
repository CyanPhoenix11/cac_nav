#!/usr/bin/env python3
"""Rear gate and push plate in Gazebo, rover stationary (TEST TOOL ONLY).

    tools/with_sim.sh <out> 600 "randomize:=false autonomy:=false" \
        python3 tools/mechanism_check.py --out <out>/mech

Commands /container/gate_joint/cmd and /container/pusher_joint/cmd directly (the mission
is idle with autonomy:=false) and logs every /joint_states sample of the two joints
(commanded, measured position, velocity, effort) to <out>.csv, plus a summary <out>.json:
  A  the mission's discharge sequence (gate open -> plate streamed at pusher_speed to the
     stroke -> dwell -> plate home -> gate closed), repeated --repeats times;
  B  the plate held at fixed setpoints approaching the stroke: steady-state error vs.
     position (a resistance near the joint limit shows up here);
  C  the plate pushed with the gate CLOSED: whether Gazebo makes them collide at all
     (it should not: links of one model do not self-collide);
  D  retract + close after a partial stroke, and after an interrupted push.
The rover never drives (no /cmd_vel is published).
"""
import argparse
import csv
import json

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

JOINTS = ('gate_joint', 'pusher_joint')


class Mech(Node):
    def __init__(self, out):
        super().__init__('mechanism_check')
        self.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.pub = {j: self.create_publisher(Float64, f'/container/{j}/cmd', 10) for j in JOINTS}
        self.cmd = {j: 0.0 for j in JOINTS}
        self.js = {}
        self.phase = 'init'
        self.f = open(out + '.csv', 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(['t', 'phase', 'gate_cmd', 'gate', 'gate_vel', 'gate_eff',
                         'plate_cmd', 'plate', 'plate_vel', 'plate_eff'])
        self.create_subscription(JointState, '/joint_states', self.on_js, 50)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_js(self, m):
        for k, n in enumerate(m.name):
            if n in JOINTS:
                self.js[n] = (m.position[k], m.velocity[k] if k < len(m.velocity) else float('nan'),
                              m.effort[k] if k < len(m.effort) else float('nan'))
        if all(j in self.js for j in JOINTS):
            g, p = self.js['gate_joint'], self.js['pusher_joint']
            self.w.writerow([round(self.now(), 3), self.phase, self.cmd['gate_joint'], *[round(v, 5) for v in g],
                             self.cmd['pusher_joint'], *[round(v, 5) for v in p]])

    def send(self, j, v):
        self.cmd[j] = round(float(v), 5)
        self.pub[j].publish(Float64(data=float(v)))

    def run(self, sec, every=0.05, fn=None):
        """Spin for `sec` sim seconds, re-publishing the commands (and calling fn(dt))."""
        t0 = last = self.now()
        while rclpy.ok() and self.now() - t0 < sec:
            rclpy.spin_once(self, timeout_sec=0.01)
            t = self.now()
            if t - last >= every:
                if fn:
                    fn(t - last)
                for j in JOINTS:
                    self.pub[j].publish(Float64(data=self.cmd[j]))
                last = t

    def wait_until(self, cond, timeout):
        t0 = self.now()
        while rclpy.ok() and self.now() - t0 < timeout:
            self.run(0.05)
            if cond():
                return round(self.now() - t0, 2)
        return None

    def pos(self, j):
        return self.js.get(j, (float('nan'),))[0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--repeats', type=int, default=5)
    a = ap.parse_args()
    with open(get_package_share_directory('cac_sim') + '/config/arm_params.yaml') as f:
        C = yaml.safe_load(f)['/**']['ros__parameters']['container']
    rclpy.init()
    n = Mech(a.out)
    res = {'params': C, 'A': [], 'B': [], 'C': None, 'D': []}
    n.phase = 'wait'
    while rclpy.ok() and not all(j in n.js for j in JOINTS):
        rclpy.spin_once(n, timeout_sec=0.1)
    n.run(3.0)
    stroke, speed = C['pusher_stroke'], C['pusher_speed']

    def stream_to(target, lag_max=C['pusher_lag_max']):
        s = {'set': n.pos('pusher_joint')}

        def step(dt):
            if abs(s['set'] - n.pos('pusher_joint')) <= lag_max:
                d = target - s['set']
                s['set'] += max(-speed * dt, min(speed * dt, d))
            n.cmd['pusher_joint'] = round(s['set'], 5)
        return step

    def close_all(tag):
        n.phase = f'{tag}:retract'
        n.send('pusher_joint', 0.0)
        t_home = n.wait_until(lambda: n.pos('pusher_joint') <= C['pusher_tolerance'], C['pusher_timeout_sec'])
        n.phase = f'{tag}:close'
        n.send('gate_joint', 0.0)
        t_closed = n.wait_until(lambda: n.pos('gate_joint') <= C['gate_closed_max'], C['gate_timeout_sec'])
        n.run(1.0)
        return {'plate_home_s': t_home, 'gate_closed_s': t_closed, 'plate_final': round(n.pos('pusher_joint'), 4),
                'gate_final': round(n.pos('gate_joint'), 4)}

    # A: the mission sequence
    for k in range(a.repeats):
        tag = f'A{k}'
        n.phase = f'{tag}:open'
        n.send('gate_joint', C['gate_open'])
        t_open = n.wait_until(lambda: n.pos('gate_joint') >= C['gate_open_min'], C['gate_timeout_sec'])
        n.run(0.5)
        n.phase = f'{tag}:push'
        t0 = n.now()
        n.run(stroke / speed + 2.0, fn=stream_to(stroke))
        samples = []
        n.phase = f'{tag}:dwell'
        n.run(6.0, fn=lambda dt: samples.append(n.pos('pusher_joint')))
        r = {'gate_open_s': t_open, 'gate_at_push': round(n.pos('gate_joint'), 4),
             'push_s': round(n.now() - t0, 1), 'plate_end': round(samples[-1], 4),
             'plate_err_end': round(stroke - samples[-1], 4), 'plate_eff_end': round(n.js['pusher_joint'][2], 2),
             'reached_tol': samples[-1] >= stroke - C['pusher_tolerance']}
        r.update(close_all(tag))
        res['A'].append(r)
        print(tag, json.dumps(r), flush=True)

    # B: steady state vs plate setpoint (gate open)
    n.phase = 'B:open'
    n.send('gate_joint', C['gate_open'])
    n.wait_until(lambda: n.pos('gate_joint') >= C['gate_open_min'], C['gate_timeout_sec'])
    for sp in (0.30, 0.50, 0.60, 0.62, 0.63, 0.64, 0.645, 0.65):
        n.phase = f'B:{sp}'
        n.run(abs(sp - n.pos('pusher_joint')) / speed + 0.5, fn=stream_to(sp))
        n.run(6.0)
        r = {'set': sp, 'plate': round(n.pos('pusher_joint'), 4), 'err': round(sp - n.pos('pusher_joint'), 4),
             'eff': round(n.js['pusher_joint'][2], 2)}
        res['B'].append(r)
        print('B', json.dumps(r), flush=True)
    close_all('B')

    # C: push with the gate closed (does the plate collide with it in Gazebo?)
    n.phase = 'C:push_gate_closed'
    n.run(stroke / speed + 1.0, fn=stream_to(stroke))
    n.run(4.0)
    res['C'] = {'plate': round(n.pos('pusher_joint'), 4), 'gate': round(n.pos('gate_joint'), 4),
                'eff': round(n.js['pusher_joint'][2], 2)}
    print('C', json.dumps(res['C']), flush=True)
    close_all('C')

    # D: partial stroke, and an interrupted push (gate commanded shut mid-push is NOT done:
    # the mission never does that; here the push just stops part way), then retract/close
    for tag, upto in (('D_partial', 0.40), ('D_interrupted', 0.58)):
        n.phase = f'{tag}:open'
        n.send('gate_joint', C['gate_open'])
        n.wait_until(lambda: n.pos('gate_joint') >= C['gate_open_min'], C['gate_timeout_sec'])
        n.phase = f'{tag}:push'
        n.run(upto / speed + 0.5, fn=stream_to(upto))
        r = {'plate_reached': round(n.pos('pusher_joint'), 4)}
        r.update(close_all(tag))
        res['D'].append({tag: r})
        print(tag, json.dumps(r), flush=True)

    n.f.close()
    with open(a.out + '.json', 'w') as f:
        json.dump(res, f, indent=1)
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
