# Adaptive fusion v1: diagnosis of the regressions

Data: bags/adaptive/<scenario>_runNN (v1, 5 runs each) and the matching
baseline runs (analysis/baseline_runs.txt). Ground truth converted to the map
frame (spawn = map origin). Times are sim seconds. Numbers are means over the
5 runs unless a run is named.

Tools (analysis/adaptive_v2/tools/): `extract.py <out_dir> <bag>...` pulls
/odom, /wheel/odom, the gated topics, /cmd_vel, /amcl_pose, map->odom from /tf
and the JSON status topics into pickles; `tl.py <name> t0 t1 [step]` prints a
timeline (health, gate actions, states, GT vs EKF speed, /odom and AMCL error);
`summary.py`, `scan_sum.py`, `gaps.py` compute the tables below
(`DIAG_PK=<out_dir>`).

## 1. Root cause shared by wheel_slip, odom_delay, odom_dropout, combined: EKF velocity runaway

The EKF (robot_localization, 15-state, no acceleration input fused) has exactly
one source of linear velocity: the wheel odometry. v1 sets the linear variance
to 1e3 when `linear_velocity_vs_cmd` is ERROR, and withholds the whole message
when both channels are ERROR (`linear_velocity_vs_cmd` + `yaw_rate_vote`).
Without a linear measurement the filter keeps integrating its last
acceleration estimate (estimated positive at the fault onset, when the
measured speed jumped by x1.5), so **the estimated speed grows linearly while
the robot stops**:

wheel_slip_run02 (fault 20-35 s), GT speed vs EKF speed:

| t [s] | 21 | 22 | 23 | 24 | 25 | 26 | 27 |
|---|---|---|---|---|---|---|---|
| GT speed [m/s] | 0.30 | 0.30 | 0.29 | 0.29 | 0.00 | 0.00 | 0.00 |
| EKF vx [m/s] | 0.81 | 1.04 | 1.27 | 1.51 | 1.74 | 1.98 | -0.02 |
| /odom error [m] | 0.28 | 0.90 | 1.67 | 2.42 | 3.14 | 4.54 | 1.29 |
| AMCL error [m] | 0.12 | 0.41 | 1.00 | 1.38 | 1.42 | 2.29 | 1.19 |

(+0.24 m/s per second; when the linear channel came back as `inflate` at 26.65 s
the velocity snapped back and part of the position error was corrected through
the position-velocity covariance, but ~1.3 m stayed.) AMCL takes its motion
model from odom->base_footprint, so the bogus 3-4 m motion drags it too; the
keeper then publishes AMCL's wrong map->odom and Nav2 drives to wrong places.

Per scenario, fault window (mean of 5 runs):

| scenario (window) | set | max abs(EKF v - GT v) [m/s] | /odom err growth in window [m] | max AMCL err [m] | odom msgs withheld by gate [s] | linear var 1e3 [s] |
|---|---|---|---|---|---|---|
| wheel_slip (20-35) | baseline | 0.31 | 0.69 | 0.26 | – | – |
| wheel_slip (20-35) | adaptive v1 | **1.88** | 1.21 | **2.44** | 6.7 | 2.0 |
| combined slip (50-60) | baseline | 0.19 | 1.13 | 1.34 | – | – |
| combined slip (50-60) | adaptive v1 | **1.85** | 1.25 | **3.52** | 0.0 | 5.0 |
| odom_delay (20-40) | baseline | 0.14 | 0.05 | 0.10 | – | – |
| odom_delay (20-40) | adaptive v1 | 0.31 | 0.19 | 0.26 | 9.9 | 1.0 |
| odom_dropout (20-25) | baseline | 0.74 | 1.83 | 1.28 | – | – |
| odom_dropout (20-25) | adaptive v1 | 0.58 | 1.32 | 1.59 | 2.0 (after the dropout) | 0 |

* **wheel_slip** (GT success 40 % vs 100 %, /odom ATE 1.23 vs 0.68, AMCL 0.90
  vs 0.11): the slip makes both votes fail, the gate withholds 5.7-8.1 s of
  odometry per run and the EKF speed runs to 1.1-2.4 m/s above GT. AMCL error
  peaks at 1.8-2.9 m; the 3 failed runs could not reach waypoints with that
  localisation. In the baseline the slipping wheels are wrong by only x1.5
  (max 0.31 m/s), which hurts far less than no speed at all.
* **combined**: same mechanism in the slip phase (50-60 s): AMCL error 3.0-4.1 m
  in every run (baseline 1.3). The IMU phases (gyro bias 20-35, IMU freeze
  95-105) are handled well by v1 (/odom error after the gyro-bias phase 0.12-0.17
  m vs 0.42-0.92 m baseline), so v1 still wins on /odom ATE (1.19 vs 2.82) but
  loses on AMCL ATE (0.98 vs 0.59) and GT success (60 vs 80 %).
* **odom_delay**: the 0.3 s delay makes the wheel speed lag the command, so the
  voting checks (correctly) disagree with it and the gate withholds 7-14 s of
  odometry per run; delayed data was better than no data (baseline /odom ATE
  0.075 vs 0.20).
* **odom_dropout**: during the 5 s outage both sets run away the same way (no
  input in either case: baseline max 0.74 m/s). v1 makes it worse afterwards:
  the health monitor keeps `timeout` (then `low_rate`+`timeout`) active ~1.5-2 s
  after the data is back (clear_time), and v1 drops the arriving, valid
  messages for those 2.0 s + 2 s of probation inflation. The EKF stays blind
  longer and the position snap-back on the first measurement is weaker:
  run01 /odom error 4.29 m at 27 s -> 1.04 m (baseline 2.43 m at 25 s ->
  0.31 m). Post-fault /odom ATE 0.94 vs 0.33, AMCL ATE 0.52 vs 0.25.

Verified hypothesis: "when slip sets linear variance to 1e3 the EKF loses its
only linear-velocity source" - yes, and the effect is not a frozen position
but a *growing* velocity. Rejected: "inflating covariance lets the EKF wander"
- the damage comes from DROP (1e3 / withheld messages), not from the x10/x100
inflation; IMU-fault runs inflate/drop the IMU and are fine because the wheel
yaw rate remains.

How good is the command as a stand-in? In nominal runs /cmd_vel matches the
GT forward speed to 0.0066 m/s RMS (wheel odometry 0.020 m/s, wheel odometry
delayed by 0.3 s 0.060 m/s). This is a property of the simulation (Gazebo's
diff drive tracks the smoothed command almost perfectly); on a real base the
error would be larger and the command is wrong when the robot is blocked.

## 2. scan_dropout: AMCL breaks at the hand-over, not the keeper's dead reckoning

| (mean of 5) | travelled during the 10 s outage | rotation | AMCL err before | first AMCL pose after return | AMCL err 0-20 s after | max |
|---|---|---|---|---|---|---|
| baseline | 0.24 m | 0.28 rad | 0.02 m | 0.06 m | 0.04 m | 0.07 m |
| adaptive v1 | 1.95 m | 2.67 rad | 0.02 m | **0.41 m** | **0.38 m** | 0.85 m |

* In the baseline the stale map->odom TF stops Nav2: the robot hardly moves
  during the outage, so AMCL resumes with a tiny motion.
* In v1 the keeper holds map->odom and the robot keeps driving; the EKF dead
  reckoning stays accurate (/odom error 0.04 m at the end of the outage in
  run02, map->odom unchanged). But AMCL has no laser callback for 10 s; at the
  first scan it applies the whole 2 m / 2.7 rad motion as one motion-model
  step whose noise scales with the motion, and the cloud settles on a wrong
  pose (run02: 0.03 -> 0.48 m). The keeper accepts it as soon as the LiDAR
  health clears (1.5-2 s later): map->odom jumps from (-0.02, 0.04, -0.02) to
  (0.09, 0.36, -0.37) and the AMCL/map error stays ~0.37 m for the rest of the
  lap. /odom ATE is unaffected (0.035 vs 0.020).
* Hypothesis "stale map->odom accumulates error during the hold": rejected
  (dead reckoning was fine). "Abrupt handover back to AMCL": confirmed, the
  cause is AMCL's single large motion update.

## 3. False positives in adaptive v1 (0.07-0.24 /min) = start-up stalls

All 8 FP onsets in v1 are `timeout` on imu (6 runs) and odom (2 runs) at sim
t = 10.1-10.5 s, i.e. the moment Nav2 activates and the route
runner starts, never during the experiment. The /imu/data and /wheel/odom
streams (fault-injector output) have a 0.23-0.35 s gap there; /imu_raw has a
gap too in several runs. Gaps > 0.1 s between 3 and 20 s:

| set | runs with a gap > 0.1 s | runs with a fault-injector gap > 0.3 s |
|---|---|---|
| adaptive v1 | 16 / 55 | 6 / 55 |
| rejection | 1 / 55 | 0 / 55 |

So they are not caused by the adaptive *behaviour* (speed limit, gated EKF
output: the health monitor watches the ungated topics and these flags happen
before the robot moves) but by CPU load at start-up: v1 adds three Python
nodes (gate re-publishing 150 msg/s, supervisor at 10 Hz, keeper with a TF
listener at 20 Hz) that start in the same second as Nav2's lifecycle
activation. The IMU timeout threshold is 0.1 s, so any 0.1 s starvation of the
fault injector is flagged. Thresholds are not changed (hard rule); see
results.md for whether v2 still shows them.

## 4. What v2 changes (and why), see config/adaptive_fusion_v2.yaml

1. **Linear-velocity substitution** (gate, `odom.substitute_linear`): the wheel
   linear channel is never dropped. On ERROR its value is replaced by the last
   /cmd_vel speed, clipped to 0.5 m/s, 0 if the command is older than 0.5 s,
   variance 2.5e-3 ((0.05 m/s)^2). A message with a substituted channel is
   always forwarded (angular still dropped if ERROR, the IMU keeps the yaw
   rate). While /wheel/odom is silent > 0.1 s the gate publishes synthetic
   odometry at 30 Hz with the same substitute. Fixes 1 for wheel_slip,
   odom_delay, odom_dropout and the slip phase of combined.
2. **`timeout` ignored by the gate** (still seen by the supervisor): data
   arriving after a dropout is valid; withholding it for the 1.5-2 s latch
   prolonged the blind period. No probation after a timeout either.
3. **AMCL re-initialisation at the LiDAR hand-over** (keeper, `reinit`):
   when the first scan after a >= 1 s gap arrives (or when the hold ends
   without one), the keeper publishes /initialpose at the held estimate
   map_T_odom(held) * odom_T_base(now) with sigma 0.1 m / 0.07 rad. AMCL's
   next update starts from the dead-reckoned pose instead of the one-step
   10 s motion. The keeper keeps ignoring AMCL until the health monitor clears
   the LiDAR, as in v1.
4. Not changed: thresholds, supervisor/state machine, speed limits, IMU
   policy (the IMU-fault gains come from dropping/inflating the gyro while
   the wheel yaw rate remains; none of the v2 changes touch that path).
   Not addressed in code: the start-up stall FPs (load, see 3).

v1 is untouched: fusion:=adaptive still loads config/adaptive_fusion.yaml; all
new parameters default to the v1 behaviour (`odom.substitute_linear: false`,
`reinit.enabled: false`), and the gate status JSON only gains fields in v2.
