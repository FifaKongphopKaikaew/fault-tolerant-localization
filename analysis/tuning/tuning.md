# Health monitor threshold tuning (offline replay), 2026-12-07

Everything here is reproducible without ROS/Gazebo/colcon:

    python3 scripts/replay_health.py validate --params analysis/tuning/health_monitor_before.yaml
    python3 scripts/replay_health.py sweep   --params analysis/tuning/health_monitor_before.yaml
    python3 scripts/replay_health.py margins                       # current yaml
    python3 scripts/replay_health.py compare --before analysis/tuning/health_monitor_before.yaml

(`sweep` takes ~5 min on 14 cores; inputs are cached in `analysis/tuning/cache/`.)

## Data

45 usable runs. Excluded: scan_dropout_run02..05 and combined_run01..05 (leftover Gazebo
servers, see analysis/qa/data_quality.md) and imu_freeze_20261207_012116 (route started
after the fault window). **No `combined` run is usable**, so `combined` is not in the
before/after table.

## 1. Replay and validation

* `ftl_health_monitor/monitor_core.py` (ROS-free) repeats the node's logic exactly:
  - the same `SensorState`;
  - the same per-message callbacks;
  - the same 20 Hz `_evaluate` order;
  - the same EMA, updated on each timer tick with the latest sample;
  - the same 2-of-3 vote and debounces;
  - all built on `checks.py`.

  A pytest test compares its `SensorState`, defaults and check levels with
  `health_monitor_node.py` through the AST, so the two cannot drift apart silently.
* Inputs: /wheel/odom, /imu/data, /scan, /odom and /cmd_vel are taken from the bag and
  ordered by receive time. Ticks are the recorded sensor_health stamps.
  - A message that arrives at the same sim time as a tick is processed *after* that tick.
  - The node behaves the same way: the clock arrives before the message.
  - With `<=` instead, agreement was 97.5% (worst run 81%, gyro spikes sampled one
    message later).
* Recorder stalls: the bag recorder sometimes buffered all topics and wrote them late.
  - We detect this when `recv - stamp` of the node's own sensor_health is above 0.05 s.
  - Inside a stall, each message's receive time is rebuilt as stamp + the topic's
    usual offset.
  - This happens once in a usable run (nominal_004248 at 10.4 s). Without the repair,
    the replay shows an IMU timeout that the node never raised.

Result (current = old thresholds, 45 usable runs, 120 261 ticks, `validation.csv`):

| | agreement |
|---|---|
| all sensors' check sets identical per tick | **99.925 %** (odom 99.96, imu 99.96, scan/fused/system 100) |
| detections (count) equal | 45/45 runs |
| sensor FP count equal | 45/45 runs |
| first detecting check equal | 44/45 runs |
| without stall repair | 99.891 %, FP equal 44/45 |
| all 55 runs incl. contaminated | 99.54 %, FP equal 53/55 |

Remaining differences are float boundary cases:
- odom_delay_021659: the odom gap at fault onset is exactly 0.300 s, the same as
  `odom.timeout`. Replay sees `timeout` 0.75 s before `high_latency`.
- Single ticks at start-up `low_rate`.

## 2. What limits detection

The vote flags the IMU when `min(|imu-odom|, |imu-cmd|) > a + rel*|cmd_wz|` for 0.5 s,
and only while odom agrees with cmd.

The table below shows the largest score on clean ticks that still holds for the full
0.5 s confirm time (`margins.csv`, `sustained_max`). It is computed on:
- all 45 runs, from 5 s after start;
- outside fault windows on that sensor, plus 5 s grace.

| statistic (rel used) | max on clean ticks | worst run | threshold | margin |
|---|---|---|---|---|
| imu yaw score (rel 0.1) | 0.0047 rad/s | odom_delay_021449 | 0.04 | 8.5x |
| odom yaw score (rel 0.1) | 0.0156 rad/s | nominal_004811 | 0.04 | 2.6x |
| odom yaw score (rel 0.0) | 0.0375 rad/s | imu_gyro_bias_010521 | - | the reason rel > 0 is kept |
| slip score (rel 0.1) | 0.0180 m/s | imu_gyro_bias_005814 | 0.04 | 2.2x |

These scores are upper bounds. A threshold above them can never fire. They are not
necessary conditions.

Selection rule: the absolute threshold is 2 × the max sustained clean score, rounded up
to 0.01.
- Yaw and odom share one threshold, so the odom score sets it to 0.04.
- Slip also comes out at 0.04.
- Leave-one-run-out with this rule picks the same values for every held-out run, and no
  held-out run exceeds them.

## 3. Sweep (`sweep.csv`, 648 combos)

The grid covered:
- ema_tau {0.3, 0.5, 1.0}
- yaw_rate_threshold {0.02 … 0.08}
- yaw_rate_rel_threshold {0, 0.1, 0.2}
- linear_threshold {0.02 … 0.05}
- linear_rel_threshold {0.05, 0.1, 0.15}

Each combo was scored on FP, missed detections and delay over all 45 runs. Findings:

* **ema_tau**:
  - 0.3 is best.
  - 1.0 always gives 8 odom `linear_velocity_vs_cmd` FPs, from EMA lag at speed changes.
  - 0.5 gives more FPs at low thresholds and slower slip detection.
  - Kept at 0.3.
* **Yaw, rel = 0**: odom `yaw_rate_vote` FPs at abs ≤ 0.03, from odom lagging cmd in
  turns. With rel 0.1 or 0.2 every abs value from 0.02 to 0.08 has 0 FP.
* **Drift delay** (tau 0.3, rel 0.1): abs 0.02 → 11.8 s, 0.03 → 15.6 s, **0.04 → 17.6 s**,
  0.05 → 22.2 s, 0.08 → 31.0 s.
  - The floor is physical: the bias has to grow above about a + rel·|cmd_wz|, at
    0.003 rad/s per second.
  - We chose 0.04 rather than 0.02 to keep a margin of at least 2x.
* **Linear**:
  - FPs only at (0.02, 0.05).
  - On wheel_slip, delay changes very little (0.63–0.86 s across the grid).

## 4. Changes (src/ftl_bringup/config/health_monitor.yaml)

| param | old | new | why |
|---|---|---|---|
| yaw_rate_threshold | 0.08 | **0.04** | 2.6x over nominal max. Gyro drift delay drops from 32 s to 18 s. |
| yaw_rate_rel_threshold | 0.2 | **0.1** | 0.0 gives FPs. 0.1 detects bias and drift faster than 0.2. |
| linear_rel_threshold | 0.15 | **0.1** | 1.5x slip is detectable from 0.10 m/s (was 0.114 m/s). Margin 2.2x. |
| linear_threshold, ema_tau, confirm/clear, others | - | unchanged | No gain in the sweep, or not covered by these faults. |

## 5. Before / after (replay, 45 usable runs, same rules as scripts/evaluate.py)

| scenario | fault | runs | missed b→a | delay before (s) | delay after (s) | sensor FP b→a | FP/min b→a | system WARN onsets b→a |
|---|---|---|---|---|---|---|---|---|
| imu_freeze | imu_stuck | 4 | 0 → 0 | 0.85 ± 0.00 | 0.82 ± 0.05 | 0 → 0 | 0 → 0 | 1 → 0 |
| imu_gyro_bias | gyro_bias | 5 | 0 → 0 | 1.19 ± 0.87 | **0.65 ± 0.04** | 0 → 0 | 0 → 0 | 0 → 0 |
| imu_gyro_drift | gyro_drift | 5 | 0 → 0 | 32.37 ± 2.79 | **17.60 ± 1.99** | 0 → 0 | 0 → 0 | 3 → 1 |
| imu_spikes | gyro_spikes | 5 | 0 → 0 | 1.45 ± 0.09 | 1.44 ± 0.10 | 0 → 0 | 0 → 0 | 0 → 0 |
| imu_stamp_offset | imu_clock_error | 5 | 0 → 0 | 0.65 ± 0.00 | 0.65 ± 0.00 | 0 → 0 | 0 → 0 | 0 → 0 |
| nominal | – | 5 | – | – | – | 0 → 0 | 0 → 0 | 0 → 0 |
| odom_delay | odom_late | 5 | 0 → 0 | 0.90 ± 0.34 | 0.85 ± 0.33 | 0 → 0 | 0 → 0 | 0 → 0 |
| odom_dropout | odom_lost | 5 | 0 → 0 | 0.34 ± 0.02 | 0.34 ± 0.02 | 0 → 0 | 0 → 0 | 0 → 0 |
| scan_dropout | lidar_lost | 1 | 0 → 0 | 0.65 | 0.65 | 0 → 0 | 0 → 0 | 0 → 0 |
| wheel_slip | slip_linear | 5 | 0 → 0 | 0.79 ± 0.09 | 0.73 ± 0.10 | 0 → 0 | 0 → 0 | 0 → 0 |
| wheel_slip | slip_angular | 5 | 0 → 0 | 0.79 ± 0.09 | 0.73 ± 0.10 | 0 → 0 | 0 → 0 | 0 → 0 |

Per-fault rows and every FP onset are in `compare_detection.csv`.

## 6. Caveats

* **combined `slip_linear` misses (3/5)**:
  - These are not a threshold problem. During the 50–60 s slip window of the
    contaminated batch runs, commanded |vx| averages 0.004–0.009 m/s, and run03 has no
    /cmd_vel at all in the window.
  - A 1.5x scale of a near-zero speed cannot be seen.
  - Re-record combined in clean sims before judging.
  - Replay of those runs (`contaminated_info/`, informational only) shows the same 3
    misses before and after.
* **Tuned on simulation data only**:
  - Wheel odometry has no nominal noise, and the robot tracks cmd closely.
  - Margins on a real robot would be smaller.
* **Drift detection floor**: below about 15 s it needs a different detector (e.g. a
  CUSUM/bias estimator on imu−odom). That is a logic change and was not made.
* **Not yet verified live**: the replay is validated against the recorded node at 99.9 %,
  but the new thresholds have not been run in the live sim.

## Files

- `scripts/replay_health.py`: the replay CLI.
- `src/ftl_health_monitor/ftl_health_monitor/monitor_core.py` and
  `test/test_monitor_core.py`: replay logic and its tests.
- `bag_reader.load_inputs`, `evaluation.fp_time_bounds` and `evaluation.health_eval`:
  new functions, with tests.
- `analysis/tuning/`: validation.csv, margins.csv, sweep.csv, compare_*.csv,
  health_monitor_before.yaml, cache/.
