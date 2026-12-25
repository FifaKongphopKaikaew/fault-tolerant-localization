#!/usr/bin/env python3
"""Write a held-out fault scenario whose start time is random and not shown.

    python3 scripts/make_hidden_scenario.py --fault gyro_bias --out demo_runs/run1
    python3 scripts/make_hidden_scenario.py --fault wheel_slip --out demo_runs/run2

Same fault types as config/scenarios/, but with parameters that were never used
for tuning or for the 4-set comparison, and a start time drawn at random from
--start-min..--start-max (sim seconds). Only the file path is printed: nobody
(and no node except fault_injector, which reads the file) knows when the fault
starts until it happens. The monitor, gate and supervisor never read this file.

The chosen start time is revealed afterwards with:  cat <out>/scenario.yaml
"""
import argparse
import os
import secrets

import yaml

# Held-out parameters. Originals (config/scenarios/) for comparison:
#   imu_gyro_bias: 0.15 rad/s for 30 s from t = 20 s
#   wheel_slip:    linear x1.5, angular x0.6 for 15 s from t = 20 s
def _long_sequence(start, rng):
    """LiDAR lost -> IMU frozen -> odom + LiDAR frozen together -> LiDAR late.

    Each phase 20-25 s, with a random 15-20 s pause between phases.
    """
    def gap():
        return rng.uniform(15.0, 20.0)
    t1 = start
    t2 = round(t1 + 20.0 + gap(), 1)
    t3 = round(t2 + 20.0 + gap(), 1)
    t4 = round(t3 + 20.0 + gap(), 1)
    return [
        {'name': 'lidar_lost', 'sensor': 'scan', 'type': 'dropout',
         'start': t1, 'duration': 20.0},
        {'name': 'imu_stuck', 'sensor': 'imu', 'type': 'freeze',
         'start': t2, 'duration': 20.0},
        {'name': 'odom_stuck', 'sensor': 'odom', 'type': 'freeze',
         'start': t3, 'duration': 20.0},
        {'name': 'lidar_stuck', 'sensor': 'scan', 'type': 'freeze',
         'start': t3, 'duration': 20.0},
        {'name': 'lidar_late', 'sensor': 'scan', 'type': 'delay',
         'start': t4, 'duration': 25.0, 'delay': 0.5},
    ]


FAULTS = {
    'long_sequence': _long_sequence,
    # LiDAR lost for 10 s, then (10-20 s after it is back) the IMU freezes for 15 s.
    'scan_then_imu_freeze': lambda start, rng: [
        {'name': 'lidar_lost', 'sensor': 'scan', 'type': 'dropout',
         'start': start, 'duration': 10.0},
        {'name': 'imu_stuck', 'sensor': 'imu', 'type': 'freeze',
         'start': round(start + 10.0 + rng.uniform(10.0, 20.0), 1), 'duration': 15.0}],
    'gyro_bias': lambda start, rng: [{
        'name': 'gyro_bias', 'sensor': 'imu', 'type': 'bias',
        'field': 'angular_velocity_z', 'start': start, 'duration': 25.0, 'value': 0.10}],
    'wheel_slip': lambda start, rng: [
        {'name': 'slip_linear', 'sensor': 'odom', 'type': 'scale', 'field': 'linear_x',
         'start': start, 'duration': 20.0, 'factor': 1.3},
        {'name': 'slip_angular', 'sensor': 'odom', 'type': 'scale', 'field': 'angular_z',
         'start': start, 'duration': 20.0, 'factor': 0.75}],
}


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--fault', choices=sorted(FAULTS), required=True)
    ap.add_argument('--out', required=True,
                    help='output folder (writes scenario.yaml) or a .yaml file path')
    ap.add_argument('--start-min', type=float, default=25.0)
    ap.add_argument('--start-max', type=float, default=55.0)
    args = ap.parse_args()

    rng = secrets.SystemRandom()
    start = round(rng.uniform(args.start_min, args.start_max), 1)
    name = f'heldout_{args.fault}'
    scenario = {'scenario': {
        'name': name,
        'description': f'Held-out {args.fault}: random start in '
                       f'[{args.start_min}, {args.start_max}] s (see faults).',
        'faults': FAULTS[args.fault](start, rng)}}

    if args.out.endswith('.yaml'):
        path = os.path.abspath(args.out)
        os.makedirs(os.path.dirname(path), exist_ok=True)
    else:
        os.makedirs(args.out, exist_ok=True)
        path = os.path.abspath(os.path.join(args.out, 'scenario.yaml'))
    with open(path, 'w', encoding='utf-8') as f:
        yaml.safe_dump(scenario, f, sort_keys=False)
    print(path)


if __name__ == '__main__':
    main()
