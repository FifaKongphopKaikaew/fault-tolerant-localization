#!/usr/bin/env python3
"""Live timeline for demos: ground-truth faults next to what the health monitor says.

    python3 scripts/demo_monitor.py [--warmup 12]      # needs ROS sourced, sim running

Merges three topics into one readable stream (sim time in seconds):

    /fault_injector/active_faults   -> FAULT START / FAULT END   (the ground truth)
    /health_monitor/events          -> DETECTED / CLEARED / FALSE ALARM
    /adaptive_fusion/events         -> STATE  (only with fusion:=adaptive|adaptive_v2)

A health event that raises a sensor to WARN/ERROR while a fault is active on that
sensor is a detection, and the line shows the detection delay. A raise with no fault
active on that sensor is a FALSE ALARM, except during the first --warmup seconds
(start-up transient, ignored like in scripts/evaluate.py). Ctrl+C prints a summary.
"""
import argparse
import json
import signal
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

RESET, BOLD, DIM = '\033[0m', '\033[1m', '\033[2m'
RED, YELLOW, GREEN, CYAN, MAGENTA = '\033[31m', '\033[33m', '\033[32m', '\033[36m', '\033[35m'
RANK = {'OK': 0, 'STALE': 1, 'WARN': 2, 'ERROR': 3}


class DemoMonitor(Node):

    def __init__(self, warmup):
        super().__init__('demo_monitor')
        self.warmup = warmup
        self.faults = {}        # name -> dict(sensor, type, start_sim, detected_at)
        self.finished = []      # faults that ended (kept for the summary)
        self.active = set()
        self.false_alarms = 0
        self.create_subscription(String, '/fault_injector/active_faults', self._on_faults, 10)
        self.create_subscription(String, '/health_monitor/events', self._on_health, 10)
        self.create_subscription(String, '/adaptive_fusion/events', self._on_state, 10)
        print(f'{BOLD}demo_monitor: waiting for events (warm-up {warmup:.0f} s){RESET}', flush=True)

    @staticmethod
    def _say(t, tag, color, text):
        print(f'[{t:7.2f}s] {color}{BOLD}{tag:<11}{RESET} {text}', flush=True)

    # ---------------------------------------------------------- ground truth
    def _on_faults(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if d.get('t') is None:
            return
        origin = d['stamp'] - d['t']          # scenario time 0 in sim time
        now = d['stamp']
        current = {f['name']: f for f in d.get('active', [])}
        for name, f in current.items():
            if name not in self.active:
                start_sim = origin + f['start']
                self.faults[name] = {'sensor': f['sensor'], 'type': f['type'],
                                     'start': start_sim, 'detected': None}
                self._say(start_sim, 'FAULT START', MAGENTA,
                          f"{name}  ({f['sensor']}: {f['type']})")
        for name in sorted(self.active - set(current)):
            info = self.faults[name]
            verdict = (f"detected after {info['detected'] - info['start']:.2f} s"
                       if info['detected'] is not None else f'{RED}NOT DETECTED{RESET}')
            self._say(now, 'FAULT END', MAGENTA, f'{name}  ({verdict})')
            self.finished.append(name)
        self.active = set(current)

    # ------------------------------------------------------------ monitor
    def _on_health(self, msg):
        try:
            e = json.loads(msg.data)
        except ValueError:
            return
        t, sensor, prev, new = e['stamp'], e['sensor'], e.get('from'), e['to']
        checks = ', '.join(e.get('checks') or []) or '-'
        if prev is None:
            return                                         # first report of each sensor
        if new in ('WARN', 'ERROR') and RANK.get(new, 0) < RANK.get(prev, 0):
            # stepping down (e.g. ERROR -> WARN while the rate window refills): not a new alarm
            if t >= self.warmup:
                self._say(t, 'EASING', DIM, f'{sensor} {prev} -> {new}  [{checks}]')
        elif new in ('WARN', 'ERROR'):
            hit = [n for n in self.active if self.faults[n]['sensor'] == sensor]
            color = RED if new == 'ERROR' else YELLOW
            if sensor in ('fused', 'system') and self.active:
                # consequence of the fault seen on the fused output / cross-checks
                self._say(t, 'ALSO', color, f'{sensor} {prev} -> {new}  [{checks}]')
            elif hit:
                info = self.faults[hit[0]]
                if info['detected'] is None:
                    info['detected'] = t
                delay = t - info['start']
                self._say(t, 'DETECTED', color,
                          f'{sensor} {prev} -> {new}  [{checks}]   {BOLD}delay {delay:.2f} s{RESET}')
            elif t < self.warmup:
                self._say(t, 'start-up', DIM, f'{sensor} {prev} -> {new}  [{checks}]  (ignored)')
            else:
                self.false_alarms += 1
                self._say(t, 'FALSE ALARM', RED, f'{sensor} {prev} -> {new}  [{checks}]')
        elif new == 'OK' and t >= self.warmup:
            self._say(t, 'CLEARED', GREEN, f'{sensor} {prev} -> OK')

    # ---------------------------------------------------------- supervisor
    def _on_state(self, msg):
        try:
            e = json.loads(msg.data)
        except ValueError:
            return
        if e['stamp'] < self.warmup:
            return
        reasons = ', '.join(e.get('reasons') or []) or '-'
        self._say(e['stamp'], 'STATE', CYAN, f"{e['from']} -> {e['to']}  [{reasons}]")

    # ------------------------------------------------------------- summary
    def summary(self):
        print(f'\n{BOLD}--- summary ---{RESET}')
        if not self.faults:
            print('no faults were seen' + (f'; false alarms: {self.false_alarms}'
                                           if self.false_alarms else '; no false alarms'))
            return
        for name, info in self.faults.items():
            if info['detected'] is None:
                print(f"  {name:<14} {info['sensor']:<5} NOT DETECTED")
            else:
                print(f"  {name:<14} {info['sensor']:<5} detected after "
                      f"{info['detected'] - info['start']:.2f} s")
        print(f'  false alarms (after warm-up): {self.false_alarms}')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--warmup', type=float, default=13.0,
                    help='ignore health events before this sim time (start-up transient)')
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    stop = threading.Event()
    # set after rclpy.init; a script started in the background by demo.sh inherits
    # "ignore SIGINT" and must still stop (and print its summary) on INT / TERM
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    node = DemoMonitor(args.warmup)
    try:
        while rclpy.ok() and not stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.2)
    except ExternalShutdownException:
        pass
    finally:
        node.summary()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
