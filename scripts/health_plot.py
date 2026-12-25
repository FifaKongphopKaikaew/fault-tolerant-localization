#!/usr/bin/env python3
"""Graph of what the health monitor sees and decides: live (for the demo) or from a bag.

    python3 scripts/health_plot.py live [--window 100] [--save out.png]
    python3 scripts/health_plot.py bag bags/adaptive_v2/imu_gyro_bias_run01 --out fig.png
                                    [--xmin 10 --xmax 70]

Three panels share the sim-time axis:

1. Yaw rate from the three sources the monitor votes on: wheel odometry, IMU gyro and
   the commanded /cmd_vel. A shaded band marks the injected fault (ground truth) and a
   dashed line the moment the monitor flagged the faulted sensor (with the delay).
2. Health level of each sensor from /health_monitor/sensor_health (OK / WARN / ERROR).
3. System state from /adaptive_fusion/state (only with fusion:=adaptive|adaptive_v2).

Needs ROS sourced. Live mode reads the topics through a ROS node (sim time); bag mode
reads the topics recorded by experiments (the bag clock is sim time).
"""
import argparse
import json
import signal
import threading

import matplotlib
import matplotlib.patches

LEVEL_CODE = {'OK': 0, 'STALE': -1, 'WARN': 1, 'ERROR': 2}
LEVEL_COLOR = {-1: '#B8B8B8', 0: '#2E8B57', 1: '#E0A100', 2: '#C0392B'}
LEVEL_NAME = {-1: 'no data', 0: 'OK', 1: 'WARN', 2: 'ERROR'}
STATE_CODE = {'NORMAL': 0, 'RECOVERING': 1, 'DEGRADED': 2, 'CRITICAL': 3}
STATE_COLOR = {0: '#2E8B57', 1: '#E8C547', 2: '#E07B39', 3: '#C0392B'}
STATE_NAME = {0: 'NORMAL', 1: 'RECOV.', 2: 'DEGRADED', 3: 'CRITICAL'}
SENSORS = ('odom', 'imu', 'scan')
SERIES_COLOR = {'wheel': '#1F77B4', 'imu': '#D55E00', 'cmd': '#222222'}
MIN_DT = 0.1            # s, keep at most 10 samples/s per signal (plenty for a plot)


class Data:
    """Samples collected from topics (live) or from a bag; all times are sim seconds."""

    def __init__(self):
        self.lock = threading.Lock()
        self.signals = {'wheel': ([], []), 'imu': ([], []), 'cmd': ([], [])}
        self.health = {s: ([], []) for s in SENSORS}      # change points only
        self.state = ([], [])                              # change points only
        self.faults = {}                                   # name -> dict(sensor, start, end)
        self.tmax = 0.0

    def add_signal(self, key, t, value):
        ts, vs = self.signals[key]
        with self.lock:
            if ts and t - ts[-1] < MIN_DT:
                return
            ts.append(t)
            vs.append(value)
            self.tmax = max(self.tmax, t)

    def _add_change(self, series, t, code):
        ts, cs = series
        if not cs or cs[-1] != code:
            ts.append(t)
            cs.append(code)
        self.tmax = max(self.tmax, t)

    def add_health(self, t, sensors):
        with self.lock:
            for s in SENSORS:
                level = sensors.get(s, {}).get('level')
                if level in LEVEL_CODE:
                    self._add_change(self.health[s], t, LEVEL_CODE[level])

    def add_state(self, t, state):
        if state in STATE_CODE:
            with self.lock:
                self._add_change(self.state, t, STATE_CODE[state])

    def add_faults(self, msg):
        if msg.get('t') is None:
            return
        origin = msg['stamp'] - msg['t']                   # scenario time 0 in sim time
        with self.lock:
            for f in msg.get('active', []):
                end = None if f.get('end') is None else origin + f['end']
                self.faults.setdefault(f['name'], {
                    'sensor': f['sensor'], 'start': origin + f['start'], 'end': end})
            self.tmax = max(self.tmax, msg['stamp'])

    def snapshot(self):
        with self.lock:
            return ({k: (list(a), list(b)) for k, (a, b) in self.signals.items()},
                    {k: (list(a), list(b)) for k, (a, b) in self.health.items()},
                    (list(self.state[0]), list(self.state[1])),
                    {k: dict(v) for k, v in self.faults.items()}, self.tmax)


def _strip(ax, series, y, h, tmax, colors):
    """Draw a change-point series as a coloured horizontal strip."""
    ts, cs = series
    for i, (t, c) in enumerate(zip(ts, cs)):
        t_end = ts[i + 1] if i + 1 < len(ts) else tmax
        if t_end > t:
            ax.broken_barh([(t, t_end - t)], (y, h), facecolors=colors[c], edgecolors='none')


def draw(fig, axs, data, xlim=None, title='', warmup=13.0):
    """Redraw the three panels from a Data snapshot."""
    signals, health, state, faults, tmax = data.snapshot()
    x0, x1 = xlim if xlim else (0.0, max(tmax + 2.0, 10.0))
    ax1, ax2, ax3 = axs
    for ax in axs:
        ax.clear()
        ax.set_xlim(x0, x1)

    # --- panel 1: the three yaw rates the monitor votes on
    labels = {'wheel': 'wheel odometry', 'imu': 'IMU gyro', 'cmd': 'commanded (/cmd_vel)'}
    for key in ('cmd', 'wheel', 'imu'):
        ts, vs = signals[key]
        if ts:
            ax1.plot(ts, vs, color=SERIES_COLOR[key], lw=2.2 if key != 'cmd' else 1.6,
                     ls='--' if key == 'cmd' else '-', label=labels[key], alpha=0.95)
    ax1.set_ylabel('yaw rate [rad/s]')
    ax1.set_ylim(-0.7, 0.7)
    ax1.axhline(0, color='#999999', lw=0.8)
    ax1.set_title(title or 'What the health monitor sees and decides', fontsize=14, loc='left')

    if warmup > 0 and x0 < warmup:
        for ax in axs:
            ax.axvspan(x0, warmup, color='#888888', alpha=0.13, lw=0)
        ax1.text((max(x0, 0) + warmup) / 2, 0.60, 'start-up transient', color='#666666', fontsize=10,
                 ha='center', va='center')

    for name, f in faults.items():
        f_end = f['end'] if f['end'] is not None else x1
        for ax in axs:
            ax.axvspan(f['start'], f_end, color='#D62728', alpha=0.10, lw=0)
        ax1.text(f['start'] + 0.3, 0.62, f'FAULT: {name}', color='#B03030', fontsize=11,
                 fontweight='bold', va='center', zorder=5,
                 bbox=dict(facecolor='white', alpha=0.85, edgecolor='none', pad=2))
        # detection = first change of the faulted sensor to WARN/ERROR inside the fault
        ts, cs = health.get(f['sensor'], ([], []))
        hit = next((t for t, c in zip(ts, cs) if c >= 1 and f['start'] <= t <= f_end + 2.0), None)
        if hit is not None:
            for ax in axs:
                ax.axvline(hit, color='#222222', ls=':', lw=1.8)
            ax1.annotate(f"detected +{hit - f['start']:.2f} s", (hit, -0.55), xytext=(6, 0),
                         textcoords='offset points', fontsize=11, fontweight='bold')
        elif f_end < tmax:
            ax1.text(f['start'] + 0.3, -0.55, 'NOT DETECTED', color='#B03030', fontsize=11,
                     fontweight='bold')
    if any(signals[k][0] for k in signals):
        ax1.legend(loc='lower left', fontsize=10, ncol=3, frameon=False)

    # --- panel 2: health level per sensor
    for i, s in enumerate(SENSORS):
        _strip(ax2, health[s], 2 - i + 0.1, 0.8, tmax, LEVEL_COLOR)
    ax2.set_ylim(0, 3)
    ax2.set_yticks([2.5, 1.5, 0.5])
    ax2.set_yticklabels(SENSORS)
    ax2.set_ylabel('sensor health')
    handles = [matplotlib.patches.Patch(color=LEVEL_COLOR[c], label=LEVEL_NAME[c]) for c in (0, 1, 2)]
    ax2.legend(handles=handles, loc='upper right', fontsize=9, ncol=3, frameon=True)

    # --- panel 3: system state
    _strip(ax3, state, 0.1, 0.8, tmax, STATE_COLOR)
    ax3.set_ylim(0, 1)
    ax3.set_yticks([0.5])
    ax3.set_yticklabels(['state'])
    ts_s, cs_s = state
    for i, (t, c) in enumerate(zip(ts_s, cs_s)):
        t_end = ts_s[i + 1] if i + 1 < len(ts_s) else tmax
        if x0 <= t <= x1 and t_end - t >= 0.045 * (x1 - x0) and t >= warmup:   # skip segments too short for the label
            ax3.text(t + 0.2, 0.5, STATE_NAME[c], fontsize=9, va='center', color='white',
                     fontweight='bold')
    if not state[0]:
        ax3.text(0.5, 0.5, 'no adaptive supervisor (baseline / rejection)',
                 transform=ax3.transAxes, ha='center', va='center', color='#777777', fontsize=10)
    ax3.set_xlabel('sim time [s]')
    for ax in axs[:-1]:
        ax.tick_params(labelbottom=False)
    for ax in axs:
        ax.grid(True, axis='x', alpha=0.25)


def make_figure():
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(3, 1, sharex=True, figsize=(13, 8),
                            gridspec_kw={'height_ratios': [3.2, 1.6, 0.8], 'hspace': 0.12})
    fig.subplots_adjust(left=0.09, right=0.98, top=0.93, bottom=0.08)
    return plt, fig, axs


# ----------------------------------------------------------------------- bag mode
def read_bag(path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    want = ['/wheel/odom', '/imu/data', '/cmd_vel', '/health_monitor/sensor_health',
            '/adaptive_fusion/state', '/fault_injector/active_faults']
    reader.set_filter(rosbag2_py.StorageFilter(topics=[w for w in want if w in types]))
    data = Data()
    while reader.has_next():
        topic, raw, t_ns = reader.read_next()
        t = t_ns * 1e-9
        msg = deserialize_message(raw, get_message(types[topic]))
        if topic == '/wheel/odom':
            data.add_signal('wheel', t, msg.twist.twist.angular.z)
        elif topic == '/imu/data':
            data.add_signal('imu', t, msg.angular_velocity.z)
        elif topic == '/cmd_vel':
            tw = msg.twist if hasattr(msg, 'twist') else msg
            data.add_signal('cmd', t, tw.angular.z)
        elif topic == '/health_monitor/sensor_health':
            data.add_health(t, json.loads(msg.data).get('sensors', {}))
        elif topic == '/adaptive_fusion/state':
            data.add_state(t, json.loads(msg.data).get('state'))
        elif topic == '/fault_injector/active_faults':
            data.add_faults(json.loads(msg.data))
    return data


def run_bag(args):
    data = read_bag(args.bag)
    plt, fig, axs = make_figure()
    xlim = (args.xmin, args.xmax) if args.xmax is not None else None
    if xlim is None and args.xmin:
        xlim = (args.xmin, data.snapshot()[4] + 2.0)
    draw(fig, axs, data, xlim, args.title or args.bag.rstrip('/').split('/')[-1], args.warmup)
    fig.savefig(args.out, dpi=args.dpi)
    print(f'saved {args.out}')


# ---------------------------------------------------------------------- live mode
def run_live(args):
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from geometry_msgs.msg import Twist, TwistStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    from std_msgs.msg import String

    data = Data()
    rclpy.init()
    node = Node('health_plot', parameter_overrides=[Parameter('use_sim_time', value=True)])

    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    def on_json(handler):
        def cb(msg):
            try:
                handler(json.loads(msg.data))
            except (ValueError, KeyError):
                pass
        return cb

    node.create_subscription(Odometry, '/wheel/odom',
                             lambda m: data.add_signal('wheel', now(), m.twist.twist.angular.z), 10)
    node.create_subscription(Imu, '/imu/data',
                             lambda m: data.add_signal('imu', now(), m.angular_velocity.z), 50)
    node.create_subscription(Twist, '/cmd_vel',
                             lambda m: data.add_signal('cmd', now(), m.angular.z), 10)
    node.create_subscription(String, '/health_monitor/sensor_health',
                             on_json(lambda d: data.add_health(now(), d['sensors'])), 10)
    node.create_subscription(String, '/adaptive_fusion/state',
                             on_json(lambda d: data.add_state(d['stamp'], d['state'])), 10)
    node.create_subscription(String, '/fault_injector/active_faults',
                             on_json(data.add_faults), 10)
    stop = threading.Event()
    # set after rclpy.init; see demo_monitor.py (background jobs inherit "ignore SIGINT")
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())

    def spin():
        try:
            rclpy.spin(node)
        except Exception:        # noqa: BLE001  context shut down while spinning
            pass

    threading.Thread(target=spin, daemon=True).start()

    plt, fig, axs = make_figure()
    plt.ion()
    plt.show(block=False)
    try:
        while plt.fignum_exists(fig.number) and not stop.is_set() and rclpy.ok():
            tmax = data.snapshot()[4]
            xlim = (0.0, max(args.window, tmax + 2.0))
            draw(fig, axs, data, xlim, args.title, args.warmup)
            plt.pause(0.25)
    except KeyboardInterrupt:
        pass
    finally:
        if args.save:
            draw(fig, axs, data, None, args.title, args.warmup)
            fig.savefig(args.save, dpi=args.dpi)
            print(f'saved {args.save}')
        rclpy.try_shutdown()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    sub = ap.add_subparsers(dest='mode', required=True)
    live = sub.add_parser('live', help='live window while the simulation runs')
    live.add_argument('--window', type=float, default=100.0, help='x axis length [s]')
    live.add_argument('--save', help='save the final figure here on exit')
    live.add_argument('--title', default='', help='figure title')
    live.add_argument('--dpi', type=int, default=120)
    live.add_argument('--warmup', type=float, default=13.0,
                      help='shade the start-up transient up to this sim time (0 = off)')
    bag = sub.add_parser('bag', help='plot a recorded run')
    bag.add_argument('bag', help='bag folder, e.g. bags/adaptive_v2/imu_gyro_bias_run01')
    bag.add_argument('--out', default='health_timeline.png')
    bag.add_argument('--xmin', type=float, default=0.0)
    bag.add_argument('--xmax', type=float)
    bag.add_argument('--title', default='')
    bag.add_argument('--dpi', type=int, default=130)
    bag.add_argument('--warmup', type=float, default=13.0,
                     help='shade the start-up transient up to this sim time (0 = off)')
    args = ap.parse_args()
    if args.mode == 'bag':
        matplotlib.use('Agg')
        run_bag(args)
    else:
        run_live(args)


if __name__ == '__main__':
    main()
