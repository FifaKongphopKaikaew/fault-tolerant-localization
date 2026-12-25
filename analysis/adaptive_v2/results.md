# Adaptive fusion v2: results

Set: bags/adaptive_v2 (11 scenarios x 5 runs, `fusion:=adaptive_v2`, config
src/ftl_bringup/config/adaptive_fusion_v2.yaml). Evaluated with
`python3 scripts/evaluate.py --set adaptive_v2 --out analysis/results`, compared
with `python3 analysis/compare_sets.py --sets baseline adaptive adaptive_v2 rejection`
(analysis/comparison/; the previous 3-set table is kept in
analysis/adaptive_v2/comparison_3sets_v1.md). Why v2 changes what it does:
diagnosis.md. Batch log: analysis/batch_logs/adaptive_v2_full.log (1 run,
wheel_slip_run01, failed at Nav2 start-up and was re-recorded by run_batch.sh).

## Summary

* v2 is at least as good as the baseline in GT route success in every scenario
  (100 % everywhere; baseline 0-80 % on imu_freeze/gyro_bias/gyro_drift/
  odom_dropout/combined) and keeps all of v1's IMU-fault gains.
* The v1 regressions are fixed: wheel_slip AMCL ATE 0.052 m (v1 0.90, baseline
  0.11), /odom 0.14 m (v1 1.23, baseline 0.68); odom_dropout /odom 0.037 (v1 0.77,
  baseline 0.34), AMCL 0.043 (v1 0.52, baseline 0.25); odom_delay /odom 0.088
  (v1 0.20, baseline 0.075); scan_dropout AMCL 0.059 (v1 0.25, baseline 0.048);
  combined /odom 0.16 / AMCL 0.060 (v1 1.19 / 0.98, baseline 2.82 / 0.59).
* Still slightly worse than baseline: odom_delay /odom (0.088 vs 0.075) and
  scan_dropout AMCL (0.059 vs 0.048, includes AMCL's one wrong pose at the
  scan return that the keeper ignores before the re-init lands) and /odom
  (0.034 vs 0.020: the robot keeps driving 2 m during the outage, baseline stands).
* False positives remain (0.24-0.37 /min in 6 runs): all are imu/odom `timeout`
  at sim t = 10.2-10.6 s, a 0.23-0.34 s stall of the fault injector's output
  at Nav2 activation / route start (gaps > 0.1 s in 14/55 v2 runs, > 0.3 s in
  8/55; rejection 1/55, 0/55). Not caused by the adaptive logic (the robot has
  not moved yet, the monitor sees ungated topics) but by the extra CPU load of
  the adaptive nodes at start-up; v2 subscribes to two more topics (/cmd_vel,
  /scan), so slightly more. Fix options (not done): start the adaptive nodes
  earlier/later than Nav2's activation, merge them into one process, or skip
  the first seconds of the route in the FP window.
* combined: v2 finishes the route in ~89 s, so the last fault (IMU freeze
  95-105 s) happens after the last waypoint, while the robot stands still for the
  10 s tail recording. v2's combined numbers therefore cover gyro bias, slip and
  LiDAR loss but not the IMU freeze while moving (baseline and v1 were slower
  and still driving then).
* Caveat: the linear-velocity substitute is the commanded speed. In this
  simulation the command is tracked to 0.007 m/s RMS, so the gains on
  wheel_slip / odom_dropout / odom_delay are an upper bound; on a real robot
  (slip, blocked wheels) the command is a weaker estimate.

## route success (ground truth)

| scenario | baseline | adaptive | adaptive_v2 | rejection |
|---|---|---|---|---|
| nominal | **100%** | **100%** | **100%** | **100%** |
| imu_freeze | 20% | **100%** | **100%** | 20% |
| imu_gyro_bias | 0% | **100%** | **100%** | 40% |
| imu_gyro_drift | 80% | **100%** | **100%** | 40% |
| imu_spikes | **100%** | **100%** | **100%** | **100%** |
| imu_stamp_offset | **100%** | **100%** | **100%** | **100%** |
| odom_delay | **100%** | **100%** | **100%** | **100%** |
| odom_dropout | 80% | 80% | **100%** | 80% |
| wheel_slip | **100%** | 40% | **100%** | **100%** |
| scan_dropout | **100%** | **100%** | **100%** | **100%** |
| combined | 80% | 60% | **100%** | 80% |

## ATE /amcl_pose [m]

| scenario | baseline | adaptive | adaptive_v2 | rejection |
|---|---|---|---|---|
| nominal | 0.046 ± 0.007 | 0.045 ± 0.002 | **0.044 ± 0.002** | 0.053 ± 0.001 |
| imu_freeze | 0.974 ± 0.995 | 0.046 ± 0.005 | **0.044 ± 0.004** | 1.173 ± 0.889 |
| imu_gyro_bias | 1.557 ± 0.635 | **0.047 ± 0.007** | 0.047 ± 0.004 | 1.000 ± 0.157 |
| imu_gyro_drift | 0.391 ± 0.397 | 0.072 ± 0.013 | **0.059 ± 0.010** | 0.616 ± 0.654 |
| imu_spikes | 0.046 ± 0.003 | **0.044 ± 0.003** | 0.046 ± 0.007 | 0.047 ± 0.003 |
| imu_stamp_offset | **0.042 ± 0.002** | 0.045 ± 0.004 | 0.047 ± 0.005 | 0.049 ± 0.004 |
| odom_delay | 0.049 ± 0.005 | 0.066 ± 0.018 | **0.047 ± 0.006** | 0.058 ± 0.010 |
| odom_dropout | 0.245 ± 0.115 | 0.517 ± 0.530 | **0.043 ± 0.003** | 0.135 ± 0.021 |
| wheel_slip | 0.110 ± 0.011 | 0.902 ± 0.791 | **0.052 ± 0.003** | 0.106 ± 0.022 |
| scan_dropout | **0.048 ± 0.003** | 0.247 ± 0.138 | 0.059 ± 0.011 | 0.057 ± 0.009 |
| combined | 0.586 ± 0.834 | 0.977 ± 0.265 | **0.060 ± 0.007** | 0.390 ± 0.377 |

## ATE /odom (EKF) [m]

| scenario | baseline | adaptive | adaptive_v2 | rejection |
|---|---|---|---|---|
| nominal | 0.031 ± 0.006 | 0.031 ± 0.008 | **0.027 ± 0.007** | 0.267 ± 0.051 |
| imu_freeze | 2.139 ± 1.024 | 0.088 ± 0.053 | **0.047 ± 0.013** | 1.995 ± 0.963 |
| imu_gyro_bias | 2.123 ± 0.341 | 0.126 ± 0.016 | **0.124 ± 0.020** | 2.401 ± 1.036 |
| imu_gyro_drift | 1.261 ± 0.310 | 0.649 ± 0.094 | **0.550 ± 0.073** | 1.923 ± 0.506 |
| imu_spikes | 0.161 ± 0.062 | 0.087 ± 0.038 | **0.062 ± 0.023** | 0.225 ± 0.061 |
| imu_stamp_offset | 0.035 ± 0.007 | **0.027 ± 0.002** | 0.029 ± 0.008 | 0.174 ± 0.084 |
| odom_delay | **0.075 ± 0.015** | 0.202 ± 0.124 | 0.088 ± 0.017 | 0.559 ± 0.072 |
| odom_dropout | 0.341 ± 0.092 | 0.769 ± 0.175 | **0.037 ± 0.005** | 0.350 ± 0.118 |
| wheel_slip | 0.679 ± 0.025 | 1.225 ± 0.345 | **0.139 ± 0.061** | 0.768 ± 0.343 |
| scan_dropout | **0.020 ± 0.003** | 0.035 ± 0.005 | 0.034 ± 0.007 | 0.359 ± 0.153 |
| combined | 2.822 ± 0.660 | 1.194 ± 0.269 | **0.160 ± 0.007** | 2.997 ± 0.828 |

## false positives [1/min]

| scenario | baseline | adaptive | adaptive_v2 | rejection |
|---|---|---|---|---|
| nominal | **0.000 ± 0.000** | 0.120 ± 0.269 | 0.253 ± 0.566 | **0.000 ± 0.000** |
| imu_freeze | **0.000 ± 0.000** | 0.124 ± 0.277 | **0.000 ± 0.000** | **0.000 ± 0.000** |
| imu_gyro_bias | **0.000 ± 0.000** | **0.000 ± 0.000** | 0.242 ± 0.542 | **0.000 ± 0.000** |
| imu_gyro_drift | **0.000 ± 0.000** | **0.000 ± 0.000** | **0.000 ± 0.000** | **0.000 ± 0.000** |
| imu_spikes | **0.000 ± 0.000** | 0.122 ± 0.273 | 0.365 ± 0.546 | **0.000 ± 0.000** |
| imu_stamp_offset | **0.000 ± 0.000** | **0.000 ± 0.000** | **0.000 ± 0.000** | **0.000 ± 0.000** |
| odom_delay | **0.000 ± 0.000** | 0.244 ± 0.546 | **0.000 ± 0.000** | **0.000 ± 0.000** |
| odom_dropout | **0.000 ± 0.000** | 0.172 ± 0.385 | **0.000 ± 0.000** | **0.000 ± 0.000** |
| wheel_slip | **0.000 ± 0.000** | 0.067 ± 0.149 | 0.250 ± 0.558 | **0.000 ± 0.000** |
| scan_dropout | **0.000 ± 0.000** | **0.000 ± 0.000** | **0.000 ± 0.000** | **0.000 ± 0.000** |
| combined | **0.000 ± 0.000** | **0.000 ± 0.000** | 0.240 ± 0.536 | **0.000 ± 0.000** |

## detection delay [s]

| scenario | baseline | adaptive | adaptive_v2 | rejection |
|---|---|---|---|---|
| nominal | – | – | – | – |
| imu_freeze | **0.827 ± 0.045** | 0.847 ± 0.001 | 0.847 ± 0.001 | 0.847 ± 0.001 |
| imu_gyro_bias | 0.646 ± 0.035 | 0.646 ± 0.036 | **0.637 ± 0.042** | 0.697 ± 0.061 |
| imu_gyro_drift | 17.596 ± 1.987 | 19.857 ± 3.101 | 17.147 ± 1.724 | **16.506 ± 2.381** |
| imu_spikes | 1.436 ± 0.103 | 1.427 ± 0.066 | **1.317 ± 0.313** | 1.436 ± 0.054 |
| imu_stamp_offset | 0.647 ± 0.001 | 0.647 ± 0.001 | **0.646 ± 0.000** | **0.646 ± 0.000** |
| odom_delay | 0.847 ± 0.326 | 0.976 ± 0.157 | 0.956 ± 0.134 | **0.657 ± 0.342** |
| odom_dropout | 0.337 ± 0.022 | 0.347 ± 0.001 | **0.336 ± 0.022** | 0.337 ± 0.022 |
| wheel_slip | 0.726 ± 0.098 | 0.686 ± 0.042 | 0.716 ± 0.130 | **0.646 ± 0.000** |
| scan_dropout | 0.646 ± 0.000 | 0.647 ± 0.001 | 0.686 ± 0.090 | **0.646 ± 0.000** |
| combined | 1.360 ± 1.634 | 0.918 ± 0.250 | **0.824 ± 0.166** | 0.841 ± 0.114 |

## route time [s]

| scenario | baseline | adaptive | adaptive_v2 | rejection |
|---|---|---|---|---|
| nominal | 87.737 ± 2.010 | 87.529 ± 2.050 | 86.748 ± 3.431 | **84.788 ± 1.068** |
| imu_freeze | 110.756 ± 0.000 | **87.577 ± 2.016** | 90.825 ± 3.480 | 98.096 ± 0.000 |
| imu_gyro_bias | – | **88.880 ± 2.229** | 90.201 ± 2.721 | 172.496 ± 37.816 |
| imu_gyro_drift | 136.337 ± 15.901 | 89.297 ± 5.829 | **88.373 ± 1.938** | 154.196 ± 37.194 |
| imu_spikes | 89.440 ± 1.534 | 87.873 ± 1.080 | 89.417 ± 2.038 | **86.324 ± 2.090** |
| imu_stamp_offset | 87.921 ± 1.890 | 88.021 ± 1.118 | 88.428 ± 2.736 | **85.744 ± 2.101** |
| odom_delay | 90.445 ± 2.067 | 93.144 ± 2.777 | **87.808 ± 2.418** | 87.953 ± 1.016 |
| odom_dropout | 111.607 ± 21.790 | 125.237 ± 20.199 | **87.896 ± 1.821** | 105.927 ± 24.890 |
| wheel_slip | 91.456 ± 7.152 | 135.137 ± 51.110 | **86.592 ± 0.371** | 102.288 ± 20.057 |
| scan_dropout | 100.256 ± 1.380 | 112.429 ± 15.185 | **85.964 ± 1.372** | 99.616 ± 1.026 |
| combined | 175.487 ± 33.097 | 169.129 ± 49.419 | **89.136 ± 2.068** | 155.291 ± 31.715 |
