"""First-run check of the simulation + sensing + estimation layer (parts 1-3).

    ros2 launch ftl_bringup sim.launch.py              # terminal 1 (nominal scenario, no Nav2)
    ros2 run ftl_bringup smoke_test                    # terminal 2

Phases (sim time): wait for /clock -> warm-up -> robot stands still -> (drive:
forward, stop, rotate, stop). Prints PASS / WARN / FAIL per check, writes
smoke_test_report.json, exit code 1 if any FAIL.

FAIL = the pipeline is broken (missing topic, TF, zero covariance, robot does
not move, ...). WARN = works but needs tuning (rates lower than configured,
health monitor alarms while driving, odometry error larger than expected).

Parameters (--ros-args -p name:=value):
    drive (true)            send /cmd_vel to test motion; set false if Nav2 is running
    cmd_vel_stamped (false) publish TwistStamped instead of Twist
    warmup (3.0) still (8.0) seconds of sim time
    report_file (smoke_test_report.json)
"""

import json
import math
import sys
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

# topic: (type, expected Hz or None = just must exist, critical)
TOPICS = {
    '/odom_raw': (Odometry, 30.0, True),
    '/imu_raw': (Imu, 100.0, True),
    '/scan_raw': (LaserScan, None, True),
    '/ground_truth/odom': (Odometry, 50.0, True),
    '/wheel/odom': (Odometry, 30.0, True),
    '/imu/data': (Imu, 100.0, True),
    '/scan': (LaserScan, None, True),
    '/odom': (Odometry, 30.0, True),
    '/fault_injector/active_faults': (String, 5.0, True),
    '/health_monitor/sensor_health': (String, 20.0, True),
    '/health_monitor/events': (String, None, False),
    '/diagnostics': (DiagnosticArray, 5.0, False),
    '/joint_states': (JointState, None, False),
}
TF_PAIRS = [('odom', 'base_footprint'), ('base_footprint', 'base_link'),
            ('base_footprint', 'imu_link'), ('base_footprint', 'base_scan')]

DRIVE_V, DRIVE_W = 0.15, 0.5
PHASES = [  # (name, duration [s sim], v, w)
    ('forward', 4.0, DRIVE_V, 0.0),
    ('stop1', 1.5, 0.0, 0.0),
    ('rotate', 4.0, 0.0, DRIVE_W),
    ('stop2', 2.0, 0.0, 0.0),
]


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


class SmokeTest(Node):

    def __init__(self):
        super().__init__('ftl_smoke_test',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.declare_parameter('drive', True)
        self.declare_parameter('cmd_vel_stamped', False)
        self.declare_parameter('warmup', 3.0)
        self.declare_parameter('still', 8.0)
        self.declare_parameter('clock_timeout', 60.0)
        self.declare_parameter('report_file', 'smoke_test_report.json')
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.drive = bool(p('drive'))
        self.stamped = bool(p('cmd_vel_stamped'))
        self.warmup = float(p('warmup'))
        self.still = float(p('still'))
        self.clock_timeout = float(p('clock_timeout'))
        self.report_file = p('report_file')

        self.counts = {t: 0 for t in TOPICS}
        self.window_counts = {t: 0 for t in TOPICS}
        self.last = {}
        self.events = []          # (sim t, phase, event dict)
        self.active_faults_seen = False
        self.phase = 'wait_clock'
        for topic, (mtype, _, _) in TOPICS.items():
            self.create_subscription(mtype, topic, lambda m, t=topic: self._on(t, m),
                                     qos_profile_sensor_data)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cmd_pub = self.create_publisher(TwistStamped if self.stamped else Twist,
                                             '/cmd_vel', 10)
        self.results = []
        self.marks = {}

    # ---------------------------------------------------------------- input
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on(self, topic, msg):
        self.counts[topic] += 1
        if self.phase == 'still':
            self.window_counts[topic] += 1
        self.last[topic] = msg
        if topic == '/health_monitor/events':
            try:
                ev = json.loads(msg.data)
            except ValueError:
                return
            self.events.append((self.now(), self.phase, ev))
        elif topic == '/fault_injector/active_faults':
            try:
                if json.loads(msg.data).get('active'):
                    self.active_faults_seen = True
            except ValueError:
                pass

    def send_cmd(self, v, w):
        tw = Twist()
        tw.linear.x, tw.angular.z = float(v), float(w)
        if self.stamped:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'
            msg.twist = tw
            self.cmd_pub.publish(msg)
        else:
            self.cmd_pub.publish(tw)

    # -------------------------------------------------------------- helpers
    def result(self, name, status, detail):
        self.results.append({'check': name, 'status': status, 'detail': detail})

    def snapshot(self, key):
        gt, od = self.last.get('/ground_truth/odom'), self.last.get('/odom')
        if gt is None or od is None:
            self.marks[key] = None
            return
        self.marks[key] = {
            'gt': (gt.pose.pose.position.x, gt.pose.pose.position.y,
                   yaw_of(gt.pose.pose.orientation)),
            'odom': (od.pose.pose.position.x, od.pose.pose.position.y,
                     yaw_of(od.pose.pose.orientation)),
        }

    def delta(self, a, b, src):
        if self.marks.get(a) is None or self.marks.get(b) is None:
            return None
        pa, pb = self.marks[a][src], self.marks[b][src]
        return math.hypot(pb[0] - pa[0], pb[1] - pa[1]), angle_diff(pb[2], pa[2])

    # --------------------------------------------------------------- checks
    def check_static(self):
        dur = self.still
        for topic, (_, expected, critical) in TOPICS.items():
            n = self.window_counts[topic]
            hz = n / dur
            if self.counts[topic] == 0:
                self.result(f'topic {topic}', 'FAIL' if critical else 'WARN',
                            'no messages received')
            elif expected is None or hz >= 0.7 * expected:
                self.result(f'topic {topic}', 'PASS',
                            f'{hz:.1f} Hz' + (f' (expected ~{expected:.0f})' if expected else ''))
            else:
                self.result(f'topic {topic}', 'WARN',
                            f'{hz:.1f} Hz, expected ~{expected:.0f}. Slow machine (check '
                            'real-time factor) or set expected_rate in health_monitor.yaml')

        def frame_check(topic, want_frame, want_child=None):
            m = self.last.get(topic)
            if m is None:
                return
            got = m.header.frame_id
            child = getattr(m, 'child_frame_id', None)
            ok = got == want_frame and (want_child is None or child == want_child)
            self.result(f'frames {topic}', 'PASS' if ok else 'FAIL',
                        f'frame_id={got}' + (f' child={child}' if want_child else '')
                        + ('' if ok else f' (expected {want_frame}'
                           + (f'/{want_child}' if want_child else '') + ')'))

        frame_check('/wheel/odom', 'odom', 'base_footprint')
        frame_check('/imu/data', 'imu_link')
        frame_check('/scan', 'base_scan')
        frame_check('/odom', 'odom', 'base_footprint')

        def cov_check(name, values):
            if values is None:
                return
            ok = all(v > 0.0 for v in values)
            self.result(f'covariance {name}', 'PASS' if ok else 'FAIL',
                        f'diag={["%.1e" % v for v in values]}'
                        + ('' if ok else ' -> EKF would treat the data as perfect'))

        wo, imu, od = (self.last.get(t) for t in ('/wheel/odom', '/imu/data', '/odom'))
        cov_check('/wheel/odom twist (vx, vyaw)',
                  None if wo is None else [wo.twist.covariance[0], wo.twist.covariance[35]])
        cov_check('/imu/data gyro z',
                  None if imu is None else [imu.angular_velocity_covariance[8]])
        cov_check('/odom pose (x, yaw)',
                  None if od is None else [od.pose.covariance[0], od.pose.covariance[35]])

        for parent, child in TF_PAIRS:
            ok = self.tf_buffer.can_transform(parent, child, Time())
            self.result(f'tf {parent} -> {child}', 'PASS' if ok else 'FAIL',
                        'available' if ok else 'missing (check robot_state_publisher / EKF)')

        sh = self.last.get('/health_monitor/sensor_health')
        if sh is not None:
            data = json.loads(sh.data)
            bad = {k: v for k, v in data.get('sensors', {}).items() if v['level'] != 'OK'}
            self.result('health while still', 'PASS' if not bad else 'WARN',
                        'all sensors OK' if not bad else f'not OK: {bad}')
        alarms = [e for t, ph, e in self.events if ph == 'still' and e.get('to') in ('WARN', 'ERROR')]
        self.result('no alarms while still', 'PASS' if not alarms else 'WARN',
                    'none' if not alarms else f'{len(alarms)} alarm(s), first: {alarms[0]}')
        self.result('scenario is nominal', 'PASS' if not self.active_faults_seen else 'WARN',
                    'no active faults' if not self.active_faults_seen
                    else 'faults active - run smoke test with scenario:=nominal')

        d_gt = self.delta('still_start', 'still_end', 'gt')
        d_od = self.delta('still_start', 'still_end', 'odom')
        if d_gt and d_od:
            self.result('robot stationary (ground truth)',
                        'PASS' if d_gt[0] < 0.01 and abs(d_gt[1]) < 0.01 else 'FAIL',
                        f'moved {d_gt[0]:.3f} m, {d_gt[1]:.3f} rad')
            ok = d_od[0] < 0.05 and abs(d_od[1]) < 0.05
            self.result('EKF drift while still', 'PASS' if ok else 'WARN',
                        f'{d_od[0]:.3f} m, {d_od[1]:.3f} rad in {dur:.0f} s'
                        + ('' if ok else ' (large: check covariances / process noise)'))

    def check_drive(self):
        f_gt = self.delta('forward_start', 'stop1_end', 'gt')
        f_od = self.delta('forward_start', 'stop1_end', 'odom')
        r_gt = self.delta('rotate_start', 'stop2_end', 'gt')
        r_od = self.delta('rotate_start', 'stop2_end', 'odom')
        if not (f_gt and f_od and r_gt and r_od):
            self.result('drive test', 'FAIL', 'missing /odom or /ground_truth/odom data')
            return
        expect = DRIVE_V * PHASES[0][1]
        if f_gt[0] < 0.3 * expect:
            self.result('robot follows /cmd_vel', 'FAIL',
                        f'ground truth moved only {f_gt[0]:.3f} m of ~{expect:.2f} m. '
                        'Check /cmd_vel type (cmd_vel_stamped) and the bridge')
            return
        self.result('robot follows /cmd_vel', 'PASS', f'moved {f_gt[0]:.2f} m (commanded {expect:.2f})')
        err = abs(f_od[0] - f_gt[0]) / max(f_gt[0], 1e-6)
        self.result('EKF distance vs ground truth', 'PASS' if err < 0.15 else 'WARN',
                    f'odom {f_od[0]:.3f} m, truth {f_gt[0]:.3f} m ({100 * err:.1f} % error)')
        yaw_err = abs(angle_diff(r_od[1], r_gt[1]))
        self.result('EKF rotation vs ground truth', 'PASS' if yaw_err < 0.2 else 'WARN',
                    f'odom {r_od[1]:.2f} rad, truth {r_gt[1]:.2f} rad (error {yaw_err:.3f} rad)')
        alarms = [e for t, ph, e in self.events
                  if ph in ('forward', 'stop1', 'rotate', 'stop2') and e.get('to') in ('WARN', 'ERROR')]
        self.result('no false alarms while driving', 'PASS' if not alarms else 'WARN',
                    'none' if not alarms else
                    f'{len(alarms)} alarm(s): {[(e["sensor"], e["checks"]) for e in alarms][:4]}. '
                    'Robot response lag vs command? Tune confirm_time / thresholds')

    # ----------------------------------------------------------------- main
    def run(self):
        wall0 = time.monotonic()
        log = self.get_logger()
        while rclpy.ok() and self.now() <= 0.0:
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.monotonic() - wall0 > self.clock_timeout:
                self.result('/clock running', 'FAIL',
                            f'no sim time after {self.clock_timeout:.0f} s: is sim.launch.py running '
                            '(Gazebo started with -r)?')
                return
        self.result('/clock running', 'PASS', 'sim time is advancing')
        log.info('sim time detected, warming up')

        def wait_sim(seconds, cmd=None):
            t_end = self.now() + seconds
            w_start, s_start = time.monotonic(), self.now()
            next_cmd = 0.0
            while rclpy.ok() and self.now() < t_end:
                rclpy.spin_once(self, timeout_sec=0.02)
                if cmd is not None and time.monotonic() >= next_cmd:
                    self.send_cmd(*cmd)
                    next_cmd = time.monotonic() + 0.1
                if time.monotonic() - w_start > 10.0 * seconds + 30.0:
                    raise RuntimeError('sim time stalled')
            return (self.now() - s_start) / max(time.monotonic() - w_start, 1e-6)

        self.phase = 'warmup'
        wait_sim(self.warmup, (0.0, 0.0) if self.drive else None)
        self.phase = 'still'
        self.snapshot('still_start')
        log.info(f'robot still for {self.still:.0f} s (sim)')
        rtf = wait_sim(self.still, (0.0, 0.0) if self.drive else None)
        self.snapshot('still_end')
        self.phase = 'checking'
        self.result('real-time factor', 'PASS' if rtf > 0.5 else 'WARN',
                    f'{rtf:.2f}' + ('' if rtf > 0.5 else ' (slow: try headless:=true)'))
        self.check_static()

        if self.drive:
            for name, dur, v, w in PHASES:
                self.phase = name
                log.info(f'drive phase: {name} (v={v}, w={w}) for {dur} s')
                self.snapshot(f'{name}_start')
                wait_sim(dur, (v, w))
                self.snapshot(f'{name}_end')
            self.send_cmd(0.0, 0.0)
            self.phase = 'done'
            self.check_drive()
        else:
            self.result('drive test', 'SKIP', 'drive:=false')

    def report(self):
        width = max(len(r['check']) for r in self.results) + 2
        print('\n================ FTL smoke test ================')
        for r in self.results:
            print(f"{r['status']:<5} {r['check']:<{width}} {r['detail']}")
        n = {s: sum(1 for r in self.results if r['status'] == s)
             for s in ('PASS', 'WARN', 'FAIL', 'SKIP')}
        print(f"------------------------------------------------\n"
              f"PASS {n['PASS']}  WARN {n['WARN']}  FAIL {n['FAIL']}  SKIP {n['SKIP']}")
        try:
            with open(self.report_file, 'w', encoding='utf-8') as f:
                json.dump({'results': self.results, 'summary': n}, f, indent=2)
            print(f'report: {self.report_file}')
        except OSError as e:
            print(f'could not write report: {e}')
        return 1 if n['FAIL'] else 0


def main(args=None):
    rclpy.init(args=args)
    node = SmokeTest()
    code = 1
    try:
        node.run()
    except KeyboardInterrupt:
        node.result('interrupted', 'FAIL', 'Ctrl-C')
    except RuntimeError as e:
        node.result('run', 'FAIL', str(e))
    finally:
        try:
            node.send_cmd(0.0, 0.0)
        except Exception:  # noqa: BLE001
            pass
        code = node.report()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
