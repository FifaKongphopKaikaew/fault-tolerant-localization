# Fault-Tolerant Localization for a Mobile Robot using ROS 2

Fault-tolerant localization for TurtleBot3 in ROS 2 Jazzy: sensor health monitoring, health-aware fusion gating and LiDAR-outage handling, evaluated against ground truth in Gazebo.

Sensor Fault Detection and Adaptive Fusion in Simulation
(ROS 2 Jazzy + Gazebo Harmonic + TurtleBot3 Burger + Nav2)

โปรเจกต์นี้ทำให้หุ่นยนต์ **รู้ตัวเมื่อเซนเซอร์เสีย แล้วปรับการรวมข้อมูล (sensor fusion) เอง** เพื่อให้ยังรู้ตำแหน่งและวิ่งถึงเป้าหมายได้ ทั้งหมดทำใน simulation

- วิธีรัน demo: [DEMO.md](DEMO.md)
- ผลการทดลองและการวิเคราะห์ทั้งหมด: [analysis/REPORT.md](analysis/REPORT.md)
- บันทึกสำหรับ Claude Code: [CLAUDE.md](CLAUDE.md)

| ส่วน | package | หน้าที่ |
|---|---|---|
| 1. ดัดแปลง TB3 + EKF | `ftl_bringup` | ใส่ noise ให้ sensor, เพิ่ม ground truth, แยก topic ดิบ, EKF (robot_localization), Nav2, ชุดวัดผล |
| 2. Fault Injector | `ftl_fault_injector` | ทำให้ sensor เสียตามสคริปต์ YAML (9 ชนิด) |
| 3. Health Monitor | `ftl_health_monitor` | ตรวจว่า sensor ตัวไหนเสีย รายงานผ่าน `/diagnostics` และ JSON |
| 4. Adaptive Fusion | `ftl_adaptive_fusion` | ปรับ covariance ก่อนเข้า EKF, state machine, ถือ `map→odom` ตอน LiDAR หาย |
| 5. วัดผล | `scripts/evaluate.py`, `analysis/` | ATE, detection delay, false positive, route success เทียบ ground truth |

ทั้ง 5 ส่วนทำเสร็จและรันบน Ubuntu 24.04 + Gazebo จริงแล้ว มีการทดลอง 4 ชุด ชุดละ 55 รอบ (ดู [ผลการทดลอง](#ผลการทดลอง))

---

## สถาปัตยกรรม

```
Gazebo (turtlebot3_world, TB3 ที่ patch แล้ว)
 │ /odom_raw  /imu_raw  /scan_raw        /ground_truth/odom (ใช้วัดผลเท่านั้น ห้าม fuse)
 ▼
ros_gz_bridge
 ▼
fault_injector ──► /fault_injector/active_faults   (label ว่า fault ไหนทำงานอยู่)
 │ /wheel/odom  /imu/data  /scan
 ├────────────────────────────────────────────────────────► health_monitor ──► sensor_health / events / diagnostics
 │                                                              │
 ▼                                                              ▼
fusion_gate  ◄──────────── sensor_health ───────────── adaptive_supervisor ──► /speed_limit, collision_monitor
 │ /adaptive_fusion/wheel/odom  /adaptive_fusion/imu/data       ▲
 ▼                                                              │ sensor_health
robot_localization EKF ──► /odom + TF odom→base_footprint   map_odom_keeper ──► TF map→odom, /initialpose
 │                                   │                          ▲
 │                                   ▼                          │ /amcl_pose
 │                            Nav2 (AMCL ใช้ /scan) ────────────┘
 └──► /cmd_vel (จาก Nav2 กลับไปที่ health_monitor และ fusion_gate)
```

เส้นทางข้อมูลเปลี่ยนตามค่า `fusion` (ดู [โหมด fusion](#โหมด-fusion)) ใน `baseline` EKF อ่าน `/wheel/odom` และ `/imu/data` ตรง ๆ และไม่มี node ของส่วนที่ 4

**การดัดแปลง TB3 (ส่วนที่ 1)** ทำโดย `ftl_bringup/sdf_patcher.py` ซึ่งคัดลอก `model.sdf` ของ TB3 ไปไว้ที่ `/tmp/ftl/` แล้วแก้ไขตอน launch (ไม่แตะไฟล์ต้นฉบับ):
- diff drive ส่ง odom ไปที่ `/odom_raw` และ**ปิด TF** (EKF เป็นคนส่ง `odom→base_footprint` แทน)
- IMU ส่งไปที่ `/imu_raw` พร้อม Gaussian noise ทุกแกน
- LiDAR ส่งไปที่ `/scan_raw` พร้อม noise ของระยะ
- เพิ่ม `OdometryPublisher` ส่งตำแหน่งจริงไปที่ `/ground_truth/odom` (frame `world`)

**Fault injector ทำหน้าที่ "driver" ด้วย**: ใส่ frame_id และ covariance (Gazebo ส่ง covariance เป็นศูนย์ ซึ่ง EKF ใช้ไม่ได้), ใส่ noise ให้ wheel odom และคำนวณตำแหน่ง odom ใหม่จากความเร็วที่มี noise เพื่อให้ `/wheel/odom` drift แบบ dead reckoning จริง ๆ ตอน odom dropout ยังคำนวณตำแหน่งต่อเงียบ ๆ แม้ไม่ส่งข้อมูล

**หลักการเขียนโค้ด:** logic ของทุกอัลกอริทึมอยู่ในโมดูลที่ไม่ผูกกับ ROS (มี pytest) ส่วน node ทำหน้าที่ต่อ topic เท่านั้น

---

## Node ที่เราเขียนเอง

| node | รับ | ส่ง | ทำอะไร |
|---|---|---|---|
| `fault_injector` | `/odom_raw`, `/imu_raw`, `/scan_raw` | `/wheel/odom`, `/imu/data`, `/scan`, `/fault_injector/active_faults` | ใส่ fault ตาม scenario แล้วประกาศว่า fault ไหนทำงานอยู่ (ใช้เป็นเฉลยตอนวัด detection delay) |
| `health_monitor` | `/wheel/odom`, `/imu/data`, `/scan`, `/odom`, `/cmd_vel` | `/health_monitor/sensor_health`, `/health_monitor/events`, `/diagnostics` | callback เก็บข้อมูล, timer 20 Hz ตัดสินระดับ OK / WARN / ERROR ของแต่ละเซนเซอร์ |
| `fusion_gate` | `/wheel/odom`, `/imu/data`, `sensor_health`, `/cmd_vel` | `/adaptive_fusion/wheel/odom`, `/adaptive_fusion/imu/data`, `/adaptive_fusion/gate` | แปลงระดับสุขภาพเป็น covariance ที่ EKF เห็น (pass / inflate / drop / substitute) |
| `adaptive_supervisor` | `sensor_health` | `/adaptive_fusion/state`, `/adaptive_fusion/events`, `/speed_limit` | state machine NORMAL / DEGRADED / CRITICAL / RECOVERING ลดความเร็ว และสลับ scan source ของ collision_monitor |
| `map_odom_keeper` | `/amcl_pose`, `sensor_health`, `/scan` | TF `map→odom`, `/initialpose`, `/adaptive_fusion/map_odom` | ถือ `map→odom` ไว้ตอน LiDAR หาย แล้วส่ง `/initialpose` ให้ AMCL ตอน scan กลับมา |

สามตัวหลังรันเฉพาะ `fusion:=adaptive` หรือ `adaptive_v2` เท่านั้น

---

## Health monitor: วิธีตรวจจับ

| check | ระดับ | จับอะไร |
|---|---|---|
| `timeout` | ERROR | ไม่มีข้อความเกิน `timeout` วินาที (dropout) |
| `low_rate` | WARN | rate ต่ำกว่า 60 % ของที่ควรเป็น |
| `high_latency` | WARN | `now - header.stamp` เกิน 0.15 s (ข้อมูลช้า / เวลาผิด) |
| `frozen` | ERROR | ค่าเหมือนเดิมเป๊ะ N ครั้งติด (sensor ค้าง) |
| `spikes` | WARN | ค่ากระโดดออกไปแล้วกลับมา (3-point test, ใช้ median ประมาณ noise) แยกจากการเปลี่ยนค่าแบบขั้นบันไดได้ |
| `yaw_rate_vote` | ERROR | **voting 2 ใน 3**: yaw rate จาก wheel odom, IMU gyro และ `/cmd_vel` ตัวที่ไม่เห็นด้วยกับอีกสองตัวคือตัวที่เสีย |
| `linear_velocity_vs_cmd` | ERROR | ความเร็ว odom ไม่ตรงกับคำสั่ง (ล้อลื่น) |

ทุก check ผ่าน hysteresis (`confirm_time` 0.5 s / `clear_time` 2 s) กัน alarm กระพริบ

**threshold ผ่านการปรับแล้ว** ด้วยการ replay bag แบบ offline (`scripts/replay_health.py`, รายละเอียดใน `analysis/tuning/tuning.md`): `yaw_rate_threshold` 0.08 → 0.04, `yaw_rate_rel_threshold` 0.2 → 0.1, `linear_rel_threshold` 0.15 → 0.1 ผลคือไม่มี false positive บน baseline ที่ไม่มี fault และ detection delay ของ `imu_gyro_drift` ลดจาก 32 s เหลือ 17.6 s

**ข้อจำกัด:** voting ใช้ `/cmd_vel` เป็นเสียงที่สาม จึงสมมติว่าหุ่นทำตามคำสั่ง ถ้าหุ่นชนหรือติดจะขึ้นเป็น `system: cmd_tracking` และตอนที่ไม่มีคำสั่งจะเหลือแค่ 2 แหล่ง (`yaw_rate_unattributed`) ค่า threshold ทั้งหมดอยู่ใน `config/health_monitor.yaml`

---

## โหมด fusion

เลือกด้วย launch argument `fusion:=` (หรือ `--fusion` ของ `run_batch.sh`)

| โหมด | คืออะไร | config |
|---|---|---|
| `baseline` | EKF ปกติ อ่านเซนเซอร์ตรง ๆ ไม่มี adaptive | `ekf.yaml` |
| `rejection` | EKF เปิด Mahalanobis gate (`*_rejection_threshold: 4.0`) ไม่ใช้ health monitor | `ekf_rejection.yaml` |
| `adaptive` (v1) | fusion_gate ขยาย covariance (WARN) หรือตัดช่อง (ERROR) + supervisor + map_odom_keeper | `ekf_adaptive.yaml`, `adaptive_fusion.yaml` |
| `adaptive_v2` | แก้ปัญหาของ v1 (ด้านล่าง) | `ekf_adaptive.yaml`, `adaptive_fusion_v2.yaml` |

**ทำไมต้องมี v2:** v1 ตัดช่องความเร็วเชิงเส้นของ wheel odom ตอน ERROR แต่ช่องนี้เป็นแหล่งความเร็วเชิงเส้นเพียงแหล่งเดียวของ EKF ผลคือ EKF integrate ความเร่งเก่าต่อ ความเร็วเตลิด (บางรอบประมาณ 1.98 m/s ทั้งที่หุ่นจอด) v1 จึงแย่กว่า baseline ใน wheel_slip, odom_dropout และ combined รายละเอียดใน `analysis/adaptive_v2/diagnosis.md` v2 แก้ 3 จุด:

1. **ใช้ความเร็วจาก `/cmd_vel` แทน** ตอน wheel ERROR (clip ±0.5 m/s, variance 0.05²) และสร้าง odometry ทดแทนที่ 30 Hz ถ้า wheel odom เงียบ
2. **gate ไม่สนใจ check `timeout`** ข้อมูลที่กลับมาหลัง dropout ผ่านได้ทันที
3. **ส่ง `/initialpose` ให้ AMCL** ครั้งเดียวต่อการที่ LiDAR หายแล้วกลับมา ที่ตำแหน่ง `map→odom ที่ถือไว้ × odom→base ปัจจุบัน` ป้องกัน AMCL รับการเคลื่อนที่สะสมหลายเมตรในก้าวเดียวแล้วเดาผิดที่

บทเรียนหลัก: **การตัดเซนเซอร์ทิ้งปลอดภัยเฉพาะเมื่อยังมีแหล่งอื่นวัดค่าเดียวกันอยู่** (IMU กับ wheel odom ให้ yaw rate ทั้งคู่ แต่ความเร็วเชิงเส้นมีแหล่งเดียว)

---

## จาก Windows ไป Ubuntu (ทำครั้งเดียว)

ต้องใช้ **Ubuntu 24.04** (ติดตั้งจริง หรือ WSL2 บน Windows 11) เพราะ ROS 2 Jazzy มี binary ให้แค่ 24.04

**WSL2:** ติดตั้งจาก PowerShell (admin) ด้วย `wsl --install -d Ubuntu-24.04` แล้วเปิด Ubuntu ไดรฟ์ F: จะอยู่ที่ `/mnt/f`

```bash
cd "/mnt/f/ROS2 projects/Final project/Fault-Tolerant Localization for a Mobile Robot using ROS 2 Sensor Fault Detection and Adaptive Fusion in Simulation"
bash scripts/setup_ubuntu.sh --install-ros --bashrc
```

ถ้าเคยเปิดแก้ไฟล์ `.sh` ด้วย editor บน Windows ให้รัน `sed -i 's/\r$//' scripts/*.sh` ก่อน (ไฟล์ CRLF จะทำให้ bash หยุดทันที)

สคริปต์จะ: ติดตั้ง ROS 2 Jazzy และ dependency ทั้งหมด → copy โปรเจกต์ไปที่ `~/ftl_ws` (build บนไดรฟ์ Windows จาก WSL ช้ามาก) → ดาวน์โหลดโมเดล Ground Plane / Sun ของ Gazebo ไว้ล่วงหน้า → แปลง line ending เป็น LF → `rosdep` → `colcon build` → รัน unit test

- ถ้าติดตั้ง ROS ไว้แล้ว ไม่ต้องใส่ `--install-ros`
- `--bashrc` เพิ่ม `source` ของ ROS และ workspace ลงใน `~/.bashrc` (ถ้าไม่ใส่ ต้อง `source ~/ftl_ws/install/setup.bash` เองทุก terminal)

**ทิศทางการ copy ไฟล์:**
- `scripts/sync_from_windows.sh` ดึงจาก Windows มาที่ `~/ftl_ws` และ**จะทับไฟล์ที่แก้บน Ubuntu** ใช้เฉพาะตอนที่แก้บน Windows จริง ๆ
- `scripts/copy_to_source.sh` ส่งกลับจาก `~/ftl_ws` ไปโฟลเดอร์ต้นฉบับ (`src/`, `scripts/`, `analysis/*.py`, `analysis/REPORT.md`, `CLAUDE.md`, `README.md`, `DEMO.md`) ไม่ส่ง bag และ cache ก่อน copy จะ backup ไฟล์เดิมไว้ใน `_backup_<เวลา>/` และหยุดถ้าพบไฟล์ฝั่งต้นฉบับที่ใหม่กว่า (ใช้ `--force` เพื่อทับ)

---

## ลำดับการรันครั้งแรก

ทุกคำสั่งรันใน `~/ftl_ws` หลัง `source install/setup.bash` และแยก terminal ตามที่เขียนไว้

### ขั้นที่ 1: Smoke test (ไม่มี Nav2)

```bash
ros2 launch ftl_bringup sim.launch.py          # terminal 1
ros2 run ftl_bringup smoke_test                # terminal 2 (~30 วินาที)
```

`smoke_test` ตรวจ: sim time เดินไหม, rate ของทุก topic, frame_id, covariance ไม่เป็นศูนย์, TF ครบ, health monitor เป็น OK ตอนจอดนิ่ง, EKF ไม่ drift ตอนจอดนิ่ง แล้วสั่งหุ่นขับตรง 0.6 m และหมุน 2 rad เพื่อเทียบ `/odom` กับ ground truth ผลออกเป็น `PASS / WARN / FAIL` และไฟล์ `smoke_test_report.json`

### ขั้นที่ 2: สร้างแผนที่ (ครั้งเดียว)

```bash
ros2 launch ftl_bringup mapping.launch.py                   # terminal 1
ros2 run teleop_twist_keyboard teleop_twist_keyboard        # terminal 2: ขับให้ทั่วจนแผนที่ใน RViz ครบ
bash scripts/save_map.sh                                    # terminal 3: บันทึก + rebuild + ตรวจเส้นทาง
```

`save_map.sh` บันทึกแผนที่ไปที่ `src/ftl_bringup/maps/tb3_world.{yaml,pgm}`, build ใหม่ และรัน `check_route` (ได้ภาพ `route_check.png`) แผนที่ในโปรเจกต์นี้ทำไว้แล้ว ไม่ต้องทำซ้ำ

**ข้อตกลงเรื่อง frame (สำคัญ):** frame `map` ของ slam_toolbox เริ่มที่ตำแหน่งเกิดของหุ่น ดังนั้น
- initial pose ของ AMCL เป็น (0, 0, 0) เสมอ
- waypoint ในไฟล์ route เขียนเป็นพิกัด **world** ของ Gazebo แล้ว `route_runner` แปลงให้
- ต้องใช้ `x_pose`, `y_pose`, `yaw` เดียวกันทั้งตอนทำแผนที่และตอนทดลอง

รายละเอียดอยู่ใน `src/ftl_bringup/ftl_bringup/frames.py`

### ขั้นที่ 3: Nav2 + RViz

```bash
ros2 launch ftl_bringup nav.launch.py
```

ตั้ง goal ใน RViz ได้เลย (ถ้ายังไม่มีแผนที่ launch จะหยุดพร้อมบอกวิธีสร้าง)

### ขั้นที่ 4: รันหนึ่งรอบพร้อม fault

```bash
ros2 launch ftl_bringup nav.launch.py scenario:=imu_gyro_bias fusion:=adaptive_v2 run_route:=true
```

หุ่นวิ่งตาม `config/routes/tb3_world_loop.yaml` 2 รอบ ระหว่างนั้น fault injector ทำให้ sensor เสียตาม scenario ใส่ `record:=true` เพื่อบันทึก rosbag ไว้ที่ `bags/<scenario>_<เวลา>/` สำหรับ demo ดู [DEMO.md](DEMO.md)

### Launch arguments ที่ใช้บ่อย

| argument | ค่าเริ่มต้น | ความหมาย |
|---|---|---|
| `scenario` | `nominal` | ชื่อไฟล์ใน `config/scenarios/` หรือ path เต็มของ YAML |
| `fusion` | `baseline` | `baseline` / `rejection` / `adaptive` / `adaptive_v2` |
| `map_odom_keeper` | `auto` | ถือ `map→odom` ตอน LiDAR หาย (`auto` = เปิดเมื่อ fusion เป็น adaptive) |
| `headless` | `false` | รัน Gazebo แบบไม่มี GUI (เร็วกว่า เหมาะกับการรันหลายรอบ) |
| `use_rviz` | `true` | (nav.launch) เปิด RViz |
| `run_route` | `false` | (nav.launch) ให้หุ่นวิ่งตามเส้นทางอัตโนมัติ |
| `exit_after_route` | `false` | (nav.launch) ปิดทั้ง launch 10 s หลังวิ่งเสร็จ |
| `record` / `bag_dir` | `false` / auto | บันทึก rosbag |
| `imu_gyro_noise`, `imu_accel_noise`, `lidar_noise` | 0.01, 0.05, 0.01 | noise ใน SDF |
| `x_pose`, `y_pose`, `yaw` | -2.0, -0.5, 0.0 | ตำแหน่งเกิดของหุ่น (= จุดกำเนิดของ frame `map`) |
| `cmd_vel_stamped` | `false` | ใช้ `TwistStamped` บน `/cmd_vel` (Nav2 บน Jazzy ใช้ `Twist` เป็นค่าเริ่มต้น) |
| `map` | `maps/tb3_world.yaml` | (nav.launch) แผนที่สำหรับ AMCL |

### ตรวจเส้นทางกับแผนที่ (เมื่อแก้ waypoint)

```bash
ros2 run ftl_bringup check_route
```

ทำงานได้โดยไม่ต้องรัน sim และไม่ต้องใช้ ROS: `python3 -m ftl_bringup.check_route --map ... --route ...`

---

## Fault scenarios

เวลา `start` นับจากตอนที่ sensor ส่งข้อมูลมาครั้งแรก (sim time) fault ทุก scenario เริ่มที่ t = 20 s

| scenario | fault | สิ่งที่ health monitor ควรจับได้ |
|---|---|---|
| `nominal` | ไม่มี | ไม่ควรมี alarm เลย (ใช้วัด false positive) |
| `imu_gyro_bias` | gyro z + 0.15 rad/s นาน 30 s | `imu: yaw_rate_vote` |
| `imu_gyro_drift` | bias เพิ่ม 0.003 rad/s ต่อวินาที นาน 60 s | `imu: yaw_rate_vote` (วัด detection delay) |
| `imu_freeze` | IMU ค้างค่าเดิม 15 s | `imu: frozen` |
| `imu_spikes` | gyro กระโดด ±1.5 rad/s 5 % ของข้อความ | `imu: spikes` |
| `imu_stamp_offset` | timestamp ช้าไป 0.5 s | `imu: high_latency` |
| `wheel_slip` | odom เร็วเกินจริง 50 %, เลี้ยวน้อยลง 40 % | `odom: linear_velocity_vs_cmd`, `yaw_rate_vote` |
| `odom_dropout` | odom หาย 5 s | `odom: timeout` |
| `odom_delay` | odom มาช้า 0.3 s | `odom: high_latency` |
| `scan_dropout` | LiDAR หาย 10 s | `scan: timeout` |
| `combined` | หลาย fault ต่อกัน มีช่วงพักระหว่างกัน | ทดสอบการกลับสู่สถานะปกติด้วย |

### ประเภท fault ที่ใช้เขียน scenario เองได้

`dropout`, `freeze`, `bias` (value), `drift` (rate), `scale` (factor), `noise` (stddev), `spike` (probability, magnitude / fraction สำหรับ scan), `delay` (delay), `stamp_offset` (offset)

field ที่ใช้ได้: odom → `linear_x`, `angular_z` | imu → `angular_velocity_{x,y,z}`, `linear_acceleration_{x,y,z}` | scan → `ranges`

รายละเอียดอยู่ใน docstring ของ `src/ftl_fault_injector/ftl_fault_injector/faults.py`

---

## การทดลองและการวัดผล

### เก็บข้อมูล

```bash
# หนึ่งชุด: 11 scenario x 5 รอบ, headless, หนึ่ง bag ต่อรอบใน bags/<set>/<scenario>_runNN
bash scripts/run_batch.sh --runs 5 --set adaptive_v2 --fusion adaptive_v2 \
  nominal imu_freeze imu_gyro_bias imu_gyro_drift imu_spikes imu_stamp_offset \
  odom_delay odom_dropout wheel_slip scan_dropout combined
```

`run_batch.sh`:
- ข้ามรอบที่มี `run_summary.json` แล้ว จึงรันซ้ำเพื่อเก็บรอบที่ล้มได้ (รอบที่ไม่สมบูรณ์ย้ายไป `<set>/_incomplete/`)
- ใช้ `GZ_PARTITION` แยกต่อรอบ และไม่เริ่มถ้ายังมี `gz sim` ค้างอยู่ (gz server ไม่ตายเองตอนปิด launch และจะทำให้ bag มีหุ่นหลายตัวปน)
- `route_runner` วิ่ง 2 รอบ retry waypoint ที่พลาด (สูงสุด 3 ครั้ง) แล้วเขียน `run_summary.json` ลงโฟลเดอร์ bag และ launch ปิดตัวเองหลังวิ่งเสร็จ

### วัดผล

```bash
python3 scripts/evaluate.py --set adaptive_v2 --out analysis/results     # หนึ่งชุด
python3 scripts/evaluate.py --runs-file analysis/baseline_runs.txt --name baseline --out analysis/results
python3 analysis/compare_sets.py --sets baseline adaptive adaptive_v2 rejection   # -> analysis/comparison/
python3 scripts/replay_health.py validate|margins|sweep|compare          # ปรับ threshold ของ health monitor offline
```

ตัวชี้วัด:
- **Route success (ground truth):** หุ่นไปถึงทุก waypoint จริง ไม่ใช้ผลที่ Nav2 รายงาน เพราะ Nav2 ยังรายงานว่าสำเร็จแม้ localization หลงไปแล้ว
- **ATE RMSE:** ของ `/odom`, `/amcl_pose`, `/wheel/odom` เทียบ ground truth หลังจัดแนว SE(2) แยกช่วงระหว่างและหลัง fault
- **Detection delay:** เวลาจาก fault เริ่ม (`/fault_injector/active_faults`) ถึง check แรกที่ขึ้นบนเซนเซอร์ที่ถูกต้อง
- **False positive (ครั้ง/นาที):** check ที่ขึ้นนอกช่วง fault ของเซนเซอร์นั้น

ผลออกที่ `analysis/results/<set>/` (per_run.csv, per_scenario.csv, detection.csv, plots/) และ `analysis/comparison/` (comparison.md, .csv, กราฟ)

### ผลการทดลอง

route success ตาม ground truth (5 รอบต่อ scenario, 55 รอบต่อชุด):

| scenario | baseline | rejection | adaptive v1 | **adaptive v2** |
|---|---|---|---|---|
| imu_freeze | 20 % | 20 % | 100 % | **100 %** |
| imu_gyro_bias | 0 % | 40 % | 100 % | **100 %** |
| imu_gyro_drift | 80 % | 40 % | 100 % | **100 %** |
| odom_dropout | 80 % | 80 % | 80 % | **100 %** |
| wheel_slip | 100 % | 100 % | 40 % | **100 %** |
| combined | 80 % | 80 % | 60 % | **100 %** |
| อีก 5 scenario (nominal, imu_spikes, imu_stamp_offset, odom_delay, scan_dropout) | 100 % | 100 % | 100 % | **100 %** |
| **รวม** | 78 % | 78 % | 89 % | **100 %** |

ตัวอย่าง ATE ของ `/odom` เฉลี่ย 5 รอบ: imu_gyro_bias 2.12 m (baseline) → 0.12 m (v2) และ combined 2.82 m → 0.16 m ส่วน AMCL ใน combined 0.59 m → 0.06 m ตารางเต็มอยู่ใน `analysis/comparison/comparison.md`

**ข้อจำกัดของผล (อ่านก่อนอ้างอิง):**
- fault ใส่ที่ค่าที่วัดได้ ไม่ได้ใส่ใน physics ของ Gazebo (เช่น wheel_slip ไม่ได้ทำให้ล้อลื่นจริง)
- v2 ใช้ความเร็วจากคำสั่งแทน ใน simulation หุ่นทำตามคำสั่งเกือบเป๊ะ (RMS 0.007 m/s) จึงได้ผลดีกว่าที่หุ่นจริงจะทำได้
- เส้นทางเดียว แผนที่เดียว 5 รอบต่อ scenario ยังไม่ได้ทดสอบนัยสำคัญทางสถิติ
- ช่วง LiDAR หาย supervisor ปิด scan source ของ collision_monitor เพื่อให้หุ่นวิ่งต่อได้ จึงแลก safety กับ availability
- gyro_drift ยังตรวจเจอช้า (ประมาณ 17 s)
- false positive ตอนเริ่มระบบ 0.24–0.37 ครั้ง/นาทีใน 6 จาก 55 รอบของ v2 (เป็น `timeout` ที่ sim t ≈ 10 s ตอน Nav2 เริ่มทำงาน คาดว่ามาจาก CPU โหลด ยังไม่ได้พิสูจน์ด้วยการทดลองแยก)

รายละเอียดทั้งหมด: [analysis/REPORT.md](analysis/REPORT.md)

### ข้อควรระวังตอนรันการทดลอง

- อย่ารันงานหนัก (เช่น `evaluate.py` ที่ยังไม่มี cache) ระหว่างที่ sim กำลังรัน TF จะหน่วงและผลเพี้ยน
- ประมาณ 6 % ของรอบล้มตอน Nav2 เริ่ม (load_node timeout) แค่รัน `run_batch.sh` ซ้ำ
- `bags/dev_*` และ `bags/scan_dropout_run*`, `bags/combined_run*` (ชุดเก่า) เป็น bag ทดสอบหรือปนเปื้อนจาก gz ที่ค้าง ห้ามใช้ในการวิเคราะห์

---

## โครงสร้างไฟล์

```
src/
├── ftl_bringup/
│   ├── launch/sim.launch.py        Gazebo + bridge + fault injector + EKF + health monitor (+ rosbag)
│   ├── launch/nav.launch.py        sim + Nav2 + RViz + initial pose + route runner
│   ├── launch/mapping.launch.py    sim + slam_toolbox + RViz (สร้างแผนที่)
│   ├── maps/                       แผนที่ที่สร้างเอง (tb3_world.yaml/.pgm)
│   ├── config/gz_bridge.yaml       topic ระหว่าง Gazebo ↔ ROS (gz_bridge_stamped.yaml = แบบ TwistStamped)
│   ├── config/ekf*.yaml            robot_localization (ekf = baseline, _rejection, _adaptive)
│   ├── config/adaptive_fusion*.yaml  ค่าของ gate / supervisor / keeper (v1 และ v2)
│   ├── config/fault_injector.yaml  noise และ covariance ของ odom/IMU
│   ├── config/health_monitor.yaml  threshold ทั้งหมด
│   ├── config/scenarios/*.yaml     สถานการณ์ fault
│   ├── config/routes/*.yaml        เส้นทางทดสอบ
│   └── ftl_bringup/
│       ├── sdf_patcher.py          ดัดแปลง model.sdf ของ TB3
│       ├── frames.py               แปลงพิกัด world ↔ map (ไม่ขึ้นกับ ROS, มี unit test)
│       ├── occupancy.py            อ่านแผนที่ PGM + เขียน PNG (ไม่ขึ้นกับ ROS, มี unit test)
│       ├── check_route.py          ตรวจ waypoint กับแผนที่
│       ├── smoke_test.py           ตรวจระบบตอนรันครั้งแรก
│       ├── initial_pose.py         ส่ง initial pose (0,0,0) ให้ AMCL ตอนเริ่ม
│       ├── route_runner.py         วิ่งตาม waypoint, retry ที่พลาด, เขียน run_summary.json
│       ├── run_summary.py          สรุปผลหนึ่งรอบ (ไม่ขึ้นกับ ROS, มี unit test)
│       └── evaluation.py, bag_reader.py   ตัววัดผล ATE / detection / success (มี unit test)
├── ftl_fault_injector/
│   ├── ftl_fault_injector/faults.py               โมเดล scenario (ไม่ขึ้นกับ ROS, มี unit test)
│   └── ftl_fault_injector/fault_injector_node.py
├── ftl_health_monitor/
│   ├── ftl_health_monitor/checks.py               อัลกอริทึมตรวจจับ (ไม่ขึ้นกับ ROS, มี unit test)
│   ├── ftl_health_monitor/monitor_core.py         ตัวเดียวกับใน node แต่ไม่ผูก ROS ใช้ replay offline
│   └── ftl_health_monitor/health_monitor_node.py
└── ftl_adaptive_fusion/
    └── ftl_adaptive_fusion/
        ├── policy.py, state_machine.py, handover.py, transforms2d.py   (ไม่ขึ้นกับ ROS, มี unit test)
        └── gate_node.py, supervisor_node.py, map_odom_keeper_node.py
scripts/
├── setup_ubuntu.sh        ติดตั้ง + copy จาก Windows + build + test
├── sync_from_windows.sh   ดึงการแก้ไขจาก Windows มา build ใหม่ (ทับไฟล์ที่แก้บน Ubuntu!)
├── copy_to_source.sh      ส่งงานกลับโฟลเดอร์ต้นฉบับ (backup ก่อน)
├── save_map.sh            บันทึกแผนที่ + ตรวจเส้นทาง
├── run_batch.sh           เก็บการทดลองหลายรอบแบบ headless
├── evaluate.py            วัดผลจาก bag
├── replay_health.py       ปรับ threshold ของ health monitor offline
├── demo.sh                รัน demo (Gazebo GUI + RViz) ดู DEMO.md
├── demo_monitor.py        ไทม์ไลน์ใน terminal: fault จริงเทียบกับที่ health_monitor ตรวจเจอ (พร้อม delay)
└── health_plot.py         กราฟ yaw rate / สุขภาพเซนเซอร์ / สถานะระบบ: live ตอน demo หรือสร้างจาก bag
analysis/
├── REPORT.md              รายงานผลการทดลอง (ภาษาไทย)
├── compare_sets.py        เปรียบเทียบ 4 ชุด
├── results/<set>/         ผลรายรอบและรายscenario
├── comparison/            ตารางและกราฟเปรียบเทียบ
├── tuning/                ผลการปรับ threshold ของ health monitor
├── adaptive_v2/           การวิเคราะห์ว่าทำไม v1 แย่ลง และผล v2
└── qa/                    ตรวจคุณภาพข้อมูล
```

---

## ทดสอบ

```bash
colcon build --symlink-install && source install/setup.bash
(cd src/<package> && python3 -m pytest -q test)     # unit test ของแต่ละ package (ไม่ต้องใช้ ROS)
```

unit test ครอบคลุมส่วนที่ไม่ใช้ ROS: fault model, ตัวตรวจจับและ voting, SDF patcher, การแปลง frame, ตัวอ่านแผนที่, state machine, นโยบาย gate, handover, การวัดผล
