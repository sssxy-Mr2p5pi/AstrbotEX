"""Watch live positions, or request one monitored shoulder/elbow move on the Nano."""
import argparse
import json
import os
import statistics
import subprocess
import sys
import tempfile
import time
from collections import deque
from pathlib import Path

import rclpy
from jetmax_joint_interfaces.msg import JointState
from rclpy.qos import qos_profile_sensor_data

ROOT = Path(__file__).resolve().parent
AXES = ('arm_base', 'arm_shoulder', 'arm_elbow')
LIMITS = {'arm_shoulder': (224, 668), 'arm_elbow': (499, 668)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='mode', required=True)
    watch = sub.add_parser('watch')
    watch.add_argument('--seconds', type=float)
    move = sub.add_parser('move')
    move.add_argument('axis', choices=LIMITS)
    move.add_argument('expected', type=int, help='current position in raw counts')
    move.add_argument('target', type=int, help='absolute target in raw counts')
    move.add_argument('duration_ms', type=int)
    args = parser.parse_args()
    if args.mode == 'move':
        low, high = LIMITS[args.axis]
        if not low <= args.target <= high or not 8 <= abs(args.target - args.expected) <= 80:
            parser.error('target outside commissioned range or step outside 8..80 raw')
        if not 2000 <= args.duration_ms <= 13000:
            parser.error('duration must be 2000..13000 ms')

    rclpy.init(args=[])
    node = rclpy.create_node('manual_arm_read_' + str(os.getpid()))
    history = {j: deque(maxlen=10) for j in AXES}
    status = {}

    def receive(msg):
        axis = msg.joint
        if axis not in history:
            return
        now = time.monotonic()
        stamp = msg.received_at.sec * 10**9 + msg.received_at.nanosec
        ok = (msg.feedback_valid and msg.backend == 'real' and not msg.error
              and 0 <= time.time_ns() - stamp < 250_000_000)
        status[axis] = (now, msg, ok)
        samples = history[axis]
        if not ok or msg.phase != 'idle':
            samples.clear()
        elif not samples or samples[-1][0] != stamp:
            samples.append((stamp, msg.position_raw))

    for axis in AXES:
        node.create_subscription(JointState, '/jetmax_hw/' + axis + '/state',
                                 receive, qos_profile_sensor_data)
    start = time.monotonic()
    next_print = start + .5
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.05)
            now = time.monotonic()
            fresh = {j: m for j, (arrival, m, ok) in status.items()
                     if ok and now - arrival < .25
                     and 0 <= time.time_ns() - (m.received_at.sec * 10**9 + m.received_at.nanosec) < 250_000_000}
            if args.mode == 'watch':
                if now >= next_print:
                    print(time.strftime('%H:%M:%S'), *(
                        f'{j}={fresh[j].position_raw} raw ({fresh[j].phase})'
                        if j in fresh else f'{j}=unknown'
                        for j in AXES[1:]), flush=True)
                    next_print = now + .5
                if args.seconds is not None and now - start >= args.seconds:
                    return
            elif len(fresh) == len(AXES) and all(len(h) == 10 for h in history.values()):
                positions = {j: [v for _, v in h] for j, h in history.items()}
                if any(max(v) - min(v) > 5 for v in positions.values()):
                    raise SystemExit('unstable baseline')
                baseline = {j: round(statistics.median(v)) for j, v in positions.items()}
                if abs(baseline[args.axis] - args.expected) > 3:
                    raise SystemExit(f'baseline changed: {baseline}')
                break
            elif now - start > 6:
                raise SystemExit('missing fresh idle feedback')
        else:
            return
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    if args.mode == 'move':
        run = Path(tempfile.mkdtemp(prefix='manual-arm-', dir=ROOT))
        fixed = {j: v for j, v in baseline.items() if j != args.axis}
        lo, hi = sorted([baseline[args.axis], args.expected, args.target])[::2]
        print('Evidence:', run, flush=True)
        raise SystemExit(subprocess.call([
            sys.executable, str(ROOT / 'step.py'), args.axis, str(args.target),
            str(args.duration_ms), str(lo), str(hi), str(args.expected), str(run / 'goal.json')
        ], env={**os.environ, 'JETMAX_RANGE_FIXED': json.dumps(fixed)}))


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
