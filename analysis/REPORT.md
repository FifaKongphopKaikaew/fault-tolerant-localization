# รายงานผลการทดลอง: Fault-Tolerant Localization for a Mobile Robot using ROS 2

ข้อมูลอัปเดตวันที่ 2026-12-10 ตัวเลขทั้งหมดในรายงานคำนวณจาก rosbag ที่บันทึกไว้จริง
ตารางเต็มอยู่ที่ `analysis/comparison/comparison.md` และ `comparison.csv`
ส่วนผลรายรอบอยู่ที่ `analysis/results/<set>/`

## 1. ภาพรวมระบบ

- **แพลตฟอร์ม:** ROS 2 Jazzy, Gazebo Harmonic, TurtleBot3 Burger ใน turtlebot3_world
- **Pipeline:**
  Gazebo → `fault_injector` (ใส่ fault ลงใน /wheel/odom, /imu/data, /scan)
  → EKF ของ robot_localization (รวม wheel odom กับ IMU เป็น /odom)
  → Nav2 (AMCL ใช้ /scan ทำ map→odom)
- **`health_monitor`:** ตรวจสุขภาพเซนเซอร์แต่ละตัว
  - ตรวจ timeout, rate, latency, ค่าค้าง (frozen) และ spike
  - ใช้การโหวต yaw-rate แบบ 2 ใน 3 (odom / IMU / cmd_vel)
  - เทียบความเร็วเชิงเส้นกับคำสั่ง
- **`ftl_adaptive_fusion`:** ปรับการ fusion ตามผลของ health monitor
  - `fusion_gate`: ปรับ covariance ของแต่ละช่อง
  - `adaptive_supervisor`: state machine ที่มีสถานะ NORMAL / DEGRADED / CRITICAL / RECOVERING และจำกัดความเร็วผ่าน /speed_limit
  - `map_odom_keeper`: ถือ map→odom ไว้ในช่วงที่ LiDAR เสีย
- **Ground truth:** /ground_truth/odom จาก Gazebo ใช้ประเมินผลเท่านั้น ไม่ได้นำไป fuse

## 2. วิธีการทดลอง

### เส้นทางและเงื่อนไข

- **เส้นทาง:** วนรอบ `tb3_world_loop` 2 รอบ เริ่มจากจุดเกิดเดียวกันทุกครั้ง
- **Scenario:** 11 แบบ แต่ละแบบรัน 5 ครั้ง ต่อชุดการทดลอง
  - fault ทุกแบบเริ่มที่ t = 20 s
  - fault ถูกใส่ที่ค่าที่วัดได้ (measurement) ไม่ได้ใส่ใน physics ของ Gazebo

| scenario | fault |
|---|---|
| nominal | ไม่มี fault |
| imu_freeze | IMU ค้างค่าเดิม 15 s |
| imu_gyro_bias | gyro z มี bias +0.15 rad/s นาน 30 s |
| imu_gyro_drift | bias ของ gyro z เพิ่มขึ้น 0.003 rad/s ทุกวินาที นาน 60 s |
| imu_spikes | spike ±1.5 rad/s บน 5% ของข้อความ นาน 30 s |
| imu_stamp_offset | timestamp ของ IMU ย้อนหลัง 0.5 s นาน 20 s |
| odom_delay | wheel odom มาช้า 0.3 s นาน 20 s |
| odom_dropout | wheel odom หายไป 5 s |
| wheel_slip | odom รายงานความเร็ว ×1.5 และการเลี้ยวน้อยลง 40% นาน 15 s |
| scan_dropout | LiDAR หายไป 10 s |
| combined | หลาย fault ต่อกันเป็นลำดับ |

### ชุดการทดลอง

ชุดละ 55 รอบ รวม 220 รอบ

| ชุด | คำอธิบาย |
|---|---|
| **baseline** | EKF กับ Nav2 แบบปกติ ไม่มีการปรับตัว |
| **rejection** | EKF ใช้ Mahalanobis rejection threshold = 4.0 แทนการตัดสินใจจาก health monitor |
| **adaptive (v1)** | gate ปรับ covariance หรือ drop ช่องที่เสีย ร่วมกับ supervisor และ map_odom_keeper |
| **adaptive_v2** | แก้ปัญหาของ v1 (รายละเอียดในหัวข้อ 4) |

### ตัวชี้วัด

- **Route success (GT):** หุ่นไปถึงทุก waypoint จริงตาม ground truth
  - ไม่ใช้ผลที่ Nav2 รายงานเอง เพราะ Nav2 ยังรายงานว่าสำเร็จแม้ localization จะเพี้ยนไปแล้ว
- **ATE RMSE:** ของ /odom (EKF), /amcl_pose และ /wheel/odom เทียบกับ ground truth หลังจัดแนว frame แล้ว
  - แยกคิดช่วงระหว่าง fault และช่วงหลัง fault
- **Detection delay:** เวลาตั้งแต่ fault เริ่มจนถึง event ERROR/WARN แรกของ sensor ที่ถูกต้อง
- **False positive (ครั้ง/นาที):** event ที่เกิดนอกช่วงที่มี fault
- **Route time:** เวลาจริงในการวิ่งครบเส้นทาง

### การปรับ threshold ของ health monitor

ใช้การ replay bag แบบ offline (`scripts/replay_health.py`, ดู `analysis/tuning/tuning.md`):

- yaw_rate_threshold: 0.08 → 0.04
- yaw_rate_rel_threshold: 0.2 → 0.1
- linear_rel_threshold: 0.15 → 0.1

ผลที่ได้: ไม่มี false positive บน baseline ที่ไม่มี fault และ detection delay ของ gyro_drift ลดจาก 32 s เหลือ 17.6 s

## 3. ผลการทดลอง

### 3.1 Route success (ground truth)

| scenario | baseline | adaptive v1 | **adaptive v2** | rejection |
|---|---|---|---|---|
| nominal | 100% | 100% | **100%** | 100% |
| imu_freeze | 20% | 100% | **100%** | 20% |
| imu_gyro_bias | 0% | 100% | **100%** | 40% |
| imu_gyro_drift | 80% | 100% | **100%** | 40% |
| imu_spikes | 100% | 100% | **100%** | 100% |
| imu_stamp_offset | 100% | 100% | **100%** | 100% |
| odom_delay | 100% | 100% | **100%** | 100% |
| odom_dropout | 80% | 80% | **100%** | 80% |
| wheel_slip | 100% | 40% | **100%** | 100% |
| scan_dropout | 100% | 100% | **100%** | 100% |
| combined | 80% | 60% | **100%** | 80% |
| **รวม 55 รอบ** | 78% | 89% | **100%** | 78% |

### 3.2 ATE ของ /odom (EKF) [m] และ /amcl_pose [m]

ค่าในตารางเป็นค่าเฉลี่ยจาก 5 รอบ (ค่า std ดูได้ใน comparison.md)

| scenario | /odom B | /odom v1 | /odom v2 | /odom R | AMCL B | AMCL v1 | AMCL v2 | AMCL R |
|---|---|---|---|---|---|---|---|---|
| nominal | 0.031 | 0.031 | **0.027** | 0.267 | 0.046 | 0.045 | **0.044** | 0.053 |
| imu_freeze | 2.139 | 0.088 | **0.047** | 1.995 | 0.974 | 0.046 | **0.044** | 1.173 |
| imu_gyro_bias | 2.123 | 0.126 | **0.124** | 2.401 | 1.557 | 0.047 | **0.047** | 1.000 |
| imu_gyro_drift | 1.261 | 0.649 | **0.550** | 1.923 | 0.391 | 0.072 | **0.059** | 0.616 |
| imu_spikes | 0.161 | 0.087 | **0.062** | 0.225 | 0.046 | **0.044** | 0.046 | 0.047 |
| imu_stamp_offset | 0.035 | **0.027** | 0.029 | 0.174 | **0.042** | 0.045 | 0.047 | 0.049 |
| odom_delay | **0.075** | 0.202 | 0.088 | 0.559 | 0.049 | 0.066 | **0.047** | 0.058 |
| odom_dropout | 0.341 | 0.769 | **0.037** | 0.350 | 0.245 | 0.517 | **0.043** | 0.135 |
| wheel_slip | 0.679 | 1.225 | **0.139** | 0.768 | 0.110 | 0.902 | **0.052** | 0.106 |
| scan_dropout | **0.020** | 0.035 | 0.034 | 0.359 | **0.048** | 0.247 | 0.059 | 0.057 |
| combined | 2.822 | 1.194 | **0.160** | 2.997 | 0.586 | 0.977 | **0.060** | 0.390 |

### 3.3 Detection, false positives และเวลา

- **Detection delay:** ทุกชุดใช้ health monitor ตัวเดียวกัน จึงได้ค่าใกล้กัน
  - fault ส่วนใหญ่ตรวจเจอภายใน 0.3–1.4 s
  - imu_gyro_drift ใช้ประมาณ 17 s เพราะต้องรอให้ bias โตเกิน threshold
- **False positive:**
  - baseline และ rejection เป็น 0
  - adaptive v1 อยู่ที่ 0.07–0.24 ครั้ง/นาที
  - adaptive v2 อยู่ที่ 0.24–0.37 ครั้ง/นาที เกิดใน 6 จาก 55 รอบ
  - ทุกครั้งเป็น `timeout` ที่ sim t ≈ 10 s ตอนที่ Nav2 กำลัง activate คือ fault_injector หยุดส่งข้อมูล 0.2–0.35 s เพราะ CPU โหลดหนักตอนเริ่ม ไม่ได้เกิดจากตรรกะของ adaptive (ข้อสรุปนี้มาจากการวิเคราะห์ ยังไม่ได้พิสูจน์ด้วยการทดลองแยก)
- **Route time:** adaptive v2 วิ่งครบใน 86–91 s ทุก scenario
  - baseline และ rejection ใช้ถึง 100–175 s ในบาง scenario เพราะหุ่นหลงทางและต้อง retry waypoint

กราฟอยู่ที่ `analysis/comparison/*.png`:
- `success_gt_rate.png`
- `odom_ate_rmse.png`
- `amcl_ate_rmse.png`
- `detection_delay_mean.png`
- `fp_per_min.png`
- `route_time_s.png`

กราฟ trajectory และ error ราย scenario ของ baseline อยู่ที่ `analysis/results/plots/`

## 4. การวิเคราะห์

### 4.1 Baseline พังเพราะอะไร

- fault ของ IMU ทำให้ EKF หมุนผิด จน /odom เพี้ยนประมาณ 2 m
  - fault ที่เป็นปัญหาคือ freeze (ค่า yaw-rate ค้างระหว่างเลี้ยว) และ bias
  - AMCL ใช้ odom เป็น motion model จึงเพี้ยนตามและหลุด
- **rejection แย่กว่า baseline:**
  - ช่วง nominal: /odom ATE เป็น 0.27 m เทียบกับ 0.03 m ของ baseline
  - ช่วงที่มี fault: EKF ตัดข้อมูลที่ถูกต้องทิ้งด้วย แต่ข้อมูลที่ผิดจนสม่ำเสมอ (bias) ยังผ่านเข้าไปได้

### 4.2 Adaptive v1 แก้ IMU ได้ แต่ทำให้ odom/LiDAR แย่ลง

รายละเอียดอยู่ใน `analysis/adaptive_v2/diagnosis.md`

1. **ตัดช่อง wheel odom ทิ้งทำให้ความเร็วเตลิด**
   - wheel odom เป็นแหล่งเดียวของความเร็วเชิงเส้นใน EKF
   - เมื่อ v1 drop ช่องนี้ EKF จะ integrate ค่าความเร่งเก่าต่อไปเรื่อยๆ
   - ตัวอย่าง: wheel_slip_run02 EKF ประมาณความเร็วได้ 1.98 m/s ทั้งที่หุ่นหยุดนิ่ง และ error สูงสุด 4.5 m
2. **LiDAR หายแล้ว AMCL พัง ตอนที่ scan กลับมา**
   - การ dead reckoning ของ keeper แม่นดี (error 0.04 m)
   - แต่ AMCL รับการเคลื่อนที่สะสม 2 m / 2.7 rad ในขั้นเดียว ทำให้ error กระโดดเป็นประมาณ 0.4 m และค้างอยู่อย่างนั้น
3. **gate กันข้อมูลดีออกนานเกินไป**
   - หลัง dropout จบ health monitor ยังแสดง `timeout` อยู่ประมาณ 2 s
   - gate จึงยังไม่ปล่อยข้อมูลที่กลับมาแล้วเข้าไป

### 4.3 สิ่งที่ v2 เปลี่ยน

ตั้งค่าใน `config/adaptive_fusion_v2.yaml` และใช้ผ่าน `fusion:=adaptive_v2`

1. **ใช้ความเร็วจากคำสั่งแทน (speed substitute)**
   - ไม่ drop ความเร็วของ wheel แล้ว
   - เมื่อ wheel odom เป็น ERROR จะใช้ความเร็วจาก /cmd_vel แทน
     - clip ไว้ที่ ±0.5 m/s
     - ถ้าคำสั่งเก่ากว่า 0.5 s ให้ใช้ค่า 0
     - variance 0.05²
   - ถ้า wheel odom หายไปเลย gate จะสร้างข้อความ odometry ทดแทนที่ 30 Hz
2. **gate ไม่สนใจ check `timeout`**
   - ข้อมูลที่กลับมาหลัง dropout ผ่านได้ทันที
   - state machine ยังตอบสนองต่อ timeout ตามเดิม
3. **ส่งต่อ LiDAR ให้ AMCL อย่างนุ่มนวล (handover)**
   - เมื่อ scan กลับมา keeper จะส่ง `/initialpose` ที่ตำแหน่ง dead-reckoned ให้ AMCL เริ่มใหม่
   - AMCL จึงไม่ต้องกระโดดทีเดียวไกลๆ

ผลลัพธ์:
- route success เป็น 100% ทุก scenario
- ATE ดีที่สุดหรือใกล้เคียงที่สุดเกือบทุกช่อง
- combined: ATE ของ /odom ลดจาก 2.82 m (baseline) เหลือ 0.16 m และ AMCL จาก 0.59 m เหลือ 0.06 m

## 5. ข้อจำกัด

1. **fault ใส่ที่ measurement ไม่ใช่ physics**
   - ตัวอย่าง: wheel_slip จำลองเฉพาะค่า odom ที่รายงาน หุ่นจริงใน Gazebo ไม่ได้ลื่น
2. **speed substitute ใช้ความเร็วตามคำสั่ง**
   - ใน simulation หุ่นทำตามคำสั่งเกือบสมบูรณ์ (RMS 0.007 m/s)
   - ผลดีของ v2 ใน slip, dropout และ delay จึงเป็นขอบบน หุ่นจริงจะได้ผลแย่กว่านี้
3. **เส้นทางเดียว แผนที่เดียว ชุดละ 5 รอบ**
   - std ยังกว้างในบาง scenario
   - ยังไม่ได้ทดสอบนัยสำคัญทางสถิติ
4. **เพิ่ม availability แต่เสีย safety บางส่วน**
   - ช่วง LiDAR เสีย supervisor ปิด scan source ของ collision_monitor และลดความเร็วแทน
   - หุ่นจึงวิ่งต่อได้ แต่ในช่วงนั้นไม่มีการหลบสิ่งกีดขวางด้วย LiDAR
5. **gyro_drift ยังตรวจเจอช้า (ประมาณ 17 s)**
   - ต้องใช้ detector แบบอื่น เช่น CUSUM หรือการประมาณ bias
6. **false positive ตอนเริ่มระบบ**
   - เกิดจาก CPU โหลดหนักตอน Nav2 เริ่มทำงาน
   - แก้ได้ด้วยการตั้ง grace period หรือเริ่มนับ timeout หลังจาก Nav2 active แล้ว
7. **scan_dropout และ odom_delay ใน v2 ยังด้อยกว่า baseline เล็กน้อย**
   - scan_dropout: AMCL 0.059 vs 0.048 m เพราะ v2 ให้หุ่นวิ่งต่อระหว่าง LiDAR เสีย
   - odom_delay: /odom 0.088 vs 0.075 m
8. **v2 วิ่งเร็วกว่า fault สุดท้าย**
   - v2 วิ่ง combined จบใน 89 s จึงไม่ได้เจอ fault IMU freeze ที่เริ่มที่ 95 s

## 6. การทำซ้ำ (reproduce)

```bash
colcon build --symlink-install && source install/setup.bash
bash scripts/run_batch.sh --runs 5 --set adaptive_v2 --fusion adaptive_v2 \
  nominal imu_freeze imu_gyro_bias imu_gyro_drift imu_spikes imu_stamp_offset \
  odom_delay odom_dropout wheel_slip scan_dropout combined
python3 scripts/evaluate.py --set adaptive_v2 --out analysis/results
python3 analysis/compare_sets.py --sets baseline adaptive adaptive_v2 rejection
```

**ตำแหน่งข้อมูล**

| ชุด | ที่เก็บ bag |
|---|---|
| baseline | รายชื่ออยู่ใน `analysis/baseline_runs.txt` |
| adaptive v1 | `bags/adaptive/` |
| adaptive v2 | `bags/adaptive_v2/` |
| rejection | `bags/rejection/` |

**ห้ามใช้ bag ต่อไปนี้:** `bags/dev_*` และ `bags/scan_dropout_run*` กับ `bags/combined_run*` ชุดเก่า
