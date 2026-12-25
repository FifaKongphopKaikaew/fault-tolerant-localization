# Demo: Fault-Tolerant Localization

คู่มือสำหรับรัน demo ให้ผู้ฟังเห็นว่า **หุ่นตรวจเจอเซนเซอร์เสียและปรับตัวอย่างไร** ใช้เวลา demo ประมาณ 5 นาที (ไม่รวมเตรียมเครื่อง)

ทุกอย่างรันด้วยคำสั่ง `ros2 ...` และ `python3 ...` ทีละ terminal ตามที่เขียนไว้ ไม่ต้องพึ่งสคริปต์รวม

> **คำแนะนำ:** อัดวิดีโอไว้ล่วงหน้าเป็นตัวหลัก แล้วเก็บการรันสดไว้เป็นตัวเสริม ระบบต้องใช้เวลาเปิด Gazebo + Nav2 ราว 30 วินาที วิ่งครบเส้นทางอีกราว 90 วินาที และประมาณ 6 % ของรอบล้มตอน Nav2 เริ่มทำงาน (ดู [แก้ปัญหาเฉพาะหน้า](#แก้ปัญหาเฉพาะหน้า))

---

## 1. เตรียมก่อน demo

ทำก่อนเริ่มนำเสนออย่างน้อย 10 นาที

```bash
cd ~/ftl_ws
source /opt/ros/jazzy/setup.bash && source install/setup.bash
colcon build --symlink-install          # ถ้าแก้โค้ดล่าสุดไปแล้ว
pgrep -f "[g]z sim" || echo "ไม่มี gz ค้าง: พร้อม"
```

เช็กลิสต์:

- [ ] ไม่มี `gz sim` ค้างอยู่ (ถ้ามี: `pkill -f "[g]z sim"` แล้วเช็กซ้ำ) เพราะ gz ที่ค้างจะทำให้มีหุ่นสองตัวและ scan ปนกัน
- [ ] ปิดโปรแกรมหนักอื่นทั้งหมด (เบราว์เซอร์หลายแท็บ, การ build, `evaluate.py`) ถ้า CPU โหลด TF จะหน่วงและหุ่นหยุดกลางทาง
- [ ] ทุก terminal ใช้ `ROS_DOMAIN_ID` เดียวกัน (`echo $ROS_DOMAIN_ID`)
- [ ] รันลองหนึ่งรอบก่อนขึ้นนำเสนอจริง
- [ ] ตั้งจอ: Gazebo + RViz ฝั่งหนึ่ง, หน้าต่างกราฟและ terminal ไทม์ไลน์อีกฝั่ง ฟอนต์ใหญ่พอให้คนหลังห้องอ่านได้

---

## 2. ลำดับการรัน (ทีละ terminal)

ทุก terminal เริ่มด้วย

```bash
cd ~/ftl_ws
source /opt/ros/jazzy/setup.bash && source install/setup.bash
```

เปิดตามลำดับนี้ **เปิดตัวแสดงผลก่อน ระบบหลักเปิดทีหลังสุด** เพื่อไม่ให้พลาดเหตุการณ์ช่วงต้น

| terminal | คำสั่ง | ทำอะไร |
|---|---|---|
| 1 | `python3 scripts/health_plot.py live --title "imu_gyro_bias / adaptive_v2"` | กราฟสด (รอรับข้อมูล) |
| 2 | `python3 scripts/demo_monitor.py` | ไทม์ไลน์อ่านง่าย (รอรับข้อมูล) |
| 3 | `ros2 launch ftl_bringup nav.launch.py scenario:=imu_gyro_bias fusion:=adaptive_v2 run_route:=true record:=false` | **ระบบหลัก**: Gazebo + RViz + Nav2 + node ของเรา และสั่งให้หุ่นวิ่งเส้นทาง 2 รอบเอง ไม่บันทึก rosbag |

ตัวเลือกของ `nav.launch.py` ที่ใช้บ่อย:

| argument | ความหมาย |
|---|---|
| `scenario:=NAME` | fault ที่จะใส่ (`imu_gyro_bias`, `scan_dropout`, `wheel_slip`, `combined` ฯลฯ ดูใน `src/ftl_bringup/config/scenarios/`) |
| `fusion:=MODE` | `baseline` / `rejection` / `adaptive` / `adaptive_v2` |
| `headless:=true use_rviz:=false` | ไม่เปิดหน้าต่าง Gazebo และ RViz (ใช้ตอนซ้อม ไม่ใช่ตอน demo) |
| `exit_after_route:=true` | ปิด launch เองหลังวิ่งเสร็จ 10 s |

**อันเสริม** (เปิดเมื่อ Nav2 ขึ้นแล้ว):

```bash
# โครงสร้าง node (ดู Demo C)
ros2 run rqt_graph rqt_graph
# event ดิบ (JSON) ของ health_monitor
ros2 topic echo --field data /health_monitor/events
# การเปลี่ยนสถานะของ supervisor (ใช้ events ไม่ใช่ /adaptive_fusion/state ที่ publish 10 ครั้งต่อวินาที terminal จะท่วม)
ros2 topic echo --field data /adaptive_fusion/events
# fault ที่ใส่อยู่ตอนนี้ (เฉลยจริง)
ros2 topic echo --field data /fault_injector/active_faults
```

**ปิดทุกอย่าง** (ทำตามลำดับ):

```bash
# 1) Ctrl+C ใน terminal 3 (ระบบหลัก) ก่อน
# 2) Ctrl+C ใน terminal 1 และ 2 (terminal 2 จะพิมพ์สรุปปิดท้าย)
# 3) ปิด Gazebo ที่ค้าง (จำเป็น เพราะ gz server ไม่ตายเองตอนปิด launch)
pkill -f "[g]z sim"
pgrep -f "[g]z sim" || echo "สะอาด"
```

อย่ารันสองรอบพร้อมกัน รอให้ปิดสนิทและเช็ก `pgrep` ก่อนเริ่มรอบใหม่

---

## 3. โชว์ว่า health_monitor ทำงานได้ดี

health_monitor ทำงานเงียบ ๆ ถ้าไม่มีอะไรให้ดู คนฟังจะไม่เห็นว่ามันเก่งตรงไหน ใช้ 3 อย่างนี้ประกอบกัน

### 3.1 กราฟสด: ภาพเดียวเห็นทั้ง "สัญญาณ" และ "คำตัดสิน"

คือหน้าต่างจาก terminal 1 (`python3 scripts/health_plot.py live`) มี 3 แถบในแกนเวลาเดียวกัน:

| แถบ | แสดงอะไร | ชี้ให้คนฟังดูตรงไหน |
|---|---|---|
| บน | yaw rate 3 แหล่งที่ monitor ใช้โหวต: **wheel odom** (น้ำเงิน), **IMU gyro** (ส้ม), **คำสั่ง /cmd_vel** (เส้นประดำ) แถบสีแดงจางคือช่วงที่ใส่ fault | ปกติสามเส้นซ้อนกัน พอถึงวินาทีที่ 20 เส้นสีส้ม (IMU) **แยกออกไปประมาณ 0.15 rad/s** ส่วนอีกสองเส้นยังตรงกัน นี่คือหลักการโหวต 2 ใน 3: ตัวที่ไม่เห็นด้วยกับอีกสองตัวคือตัวที่เสีย |
| กลาง | สุขภาพของ odom / imu / scan: เขียว OK, เหลือง WARN, แดง ERROR | แถบ imu เปลี่ยนเป็นแดง **ไม่ถึงวินาที** หลัง fault เริ่ม (เส้นประแนวตั้งพร้อมข้อความ `detected +0.70 s`) ส่วน odom กับ scan ยังเขียวอยู่ แปลว่ามันบอกได้ว่า **ตัวไหน** เสีย |
| ล่าง | สถานะระบบ NORMAL / DEGRADED / RECOV. | หลังตรวจเจอ ระบบเข้า DEGRADED แล้วค่อย ๆ กลับ NORMAL หลัง fault จบ |

ช่วงสีเทา "start-up transient" (0–13 s) คือช่วงเริ่มระบบ อาจมีแถบเหลืองหรือแดงโผล่ในช่วงนี้ ซึ่งเป็น false alarm ตอนเริ่มระบบที่รู้อยู่แล้ว (ดู REPORT.md) ไม่ต้องปิดบัง บอกตรง ๆ ได้ว่าเรารู้และเป็นข้อจำกัด

ถ้าอยากเก็บภาพกราฟตอนจบ: `python3 scripts/health_plot.py live --save fig.png` (บันทึกตอนกด Ctrl+C)

**เล่าประกอบ:** "สามเส้นนี้ควรตรงกันตลอด พอ IMU เสียมันแยกออกมา monitor เห็นว่าตัวเดียวที่ไม่ตรงกับอีกสอง เลยฟันธงได้ว่า IMU เสีย ไม่ใช่ล้อ ไม่ใช่คำสั่ง ใช้เวลาไม่ถึงวินาที"

### 3.2 ไทม์ไลน์ใน terminal: ข้อความอ่านง่ายพร้อมตัวเลข delay

คือ terminal 2 (`python3 scripts/demo_monitor.py`) ตัวอย่างผลจริงจากการรันทดสอบ (scan_dropout กับ adaptive v2):

```
[  20.00s] FAULT START lidar_lost  (scan: dropout)
[  20.65s] DETECTED    scan OK -> ERROR  [timeout]   delay 0.65 s
[  20.70s] STATE       NORMAL -> DEGRADED  [scan_error]
[  30.20s] FAULT END   lidar_lost  (detected after 0.65 s)
[  32.10s] STATE       DEGRADED -> RECOVERING  [-]
[  35.10s] STATE       RECOVERING -> NORMAL  [-]
```

ตัวอย่าง baseline (imu_gyro_bias): `DETECTED imu OK -> ERROR [yaw_rate_vote] delay 0.60 s` ตรวจเจอได้เหมือนกัน แต่ไม่มีบรรทัด `STATE` ตามมา เพราะ baseline ไม่มี node ที่เอาผลไปใช้ (ในรอบทดสอบ หุ่นติดอยู่ที่ waypoint 2 ตลอดช่วง fault)

กด Ctrl+C ที่ terminal 2 เพื่อดูสรุปว่า fault ไหนตรวจเจอช้าแค่ไหน และมี false alarm กี่ครั้ง

ความหมายของแต่ละแท็ก: `FAULT START/END` = เฉลยจริงจาก fault_injector, `DETECTED` = monitor ตรวจเจอ (พร้อม delay), `ALSO` = ผลพ่วงบน fused/system, `EASING` = ระดับลดลงระหว่างฟื้นตัว, `FALSE ALARM` = แจ้งทั้งที่ไม่มี fault, `STATE` = supervisor เปลี่ยนสถานะ

### 3.3 กราฟจากข้อมูลจริง (ไม่ต้องรัน sim)

ภาพที่สร้างไว้แล้วใน `analysis/health_timeline/` ใช้ใส่สไลด์หรือเป็นตัวสำรอง:

| ไฟล์ | เล่าอะไร |
|---|---|
| `baseline_imu_gyro_bias.png` | monitor ตรวจเจอ (imu แดง) แต่ baseline ไม่มีตัวปรับ หุ่นหมุนเพี้ยนในช่วง fault |
| `adaptive_v2_imu_gyro_bias.png` | monitor ตรวจเจอแล้วระบบเข้า DEGRADED ตัด IMU ออก หุ่นวิ่งตามคำสั่งต่อได้ |
| `adaptive_v2_scan_dropout.png` | ตรวจเจอ LiDAR หายใน 0.85 s (รอบนี้) ระบบเข้า DEGRADED แล้วฟื้นตัว |

สร้างภาพจาก bag รอบอื่น:

```bash
python3 scripts/health_plot.py bag bags/adaptive_v2/wheel_slip_run02 --out fig.png --xmax 70
```

### 3.4 ตัวเลขสรุปที่ใช้บอกว่า "ทำงานได้ดี"

มาจาก 4 ชุด × 55 รอบ ใน `analysis/comparison/comparison.md`:

- ตรวจเจอ fault ส่วนใหญ่ภายใน **0.3–1.4 s** (ช้าสุดคือ gyro_drift ประมาณ 17 s เพราะ bias ค่อย ๆ โต)
- baseline และ rejection **ไม่มี false alarm** ตลอด 110 รอบ ส่วน adaptive v2 มีใน 6 จาก 55 รอบ (ตอนเริ่มระบบ)
- บอกได้ว่า **เซนเซอร์ตัวไหน** เสีย ไม่ใช่แค่ว่ามีบางอย่างผิด

---

## 4. สถานการณ์ demo ที่แนะนำ

ใช้ terminal 1–2 เหมือนเดิม (ตั้ง `--title` ของกราฟให้ตรงกับรอบ) เปลี่ยนเฉพาะ argument ของ terminal 3

### Demo A: IMU เสีย (`imu_gyro_bias`) เทียบ baseline กับ adaptive v2

**เป้าหมาย:** ให้เห็นว่าเซนเซอร์เสียแล้วหุ่นหลงทางได้จริง และระบบของเราแก้ได้

ใส่ gyro z bias +0.15 rad/s ที่ t = 20 s นาน 30 s รันสองรอบต่อกัน (รันพร้อมกันบนเครื่องเดียวไม่ได้):

```bash
# รอบที่ 1: baseline
ros2 launch ftl_bringup nav.launch.py scenario:=imu_gyro_bias fusion:=baseline run_route:=true record:=false
# Ctrl+C, pkill -f "[g]z sim", เช็ก pgrep ว่าสะอาด แล้วรอบที่ 2: adaptive v2
ros2 launch ftl_bringup nav.launch.py scenario:=imu_gyro_bias fusion:=adaptive_v2 run_route:=true record:=false
```

**สิ่งที่ควรเห็น**

| เวลา (sim) | baseline | adaptive_v2 |
|---|---|---|
| 0–20 s | วิ่งปกติ | วิ่งปกติ |
| 20 s | fault เริ่ม | fault เริ่ม |
| ≈ 20.6–20.7 s | `DETECTED` imu OK → ERROR `yaw_rate_vote` (ตรวจเจอ แต่ไม่มีใครใช้ผล) | `DETECTED` imu OK → ERROR `yaw_rate_vote` |
| ≈ 20.8 s | ไม่มีอะไรเปลี่ยน | `STATE` NORMAL → DEGRADED (`imu_error`) ลดความเร็วเหลือ 60 % และ gate ตัด yaw rate ของ IMU ทิ้ง |
| 20–50 s | ตำแหน่งใน RViz เพี้ยน กลุ่ม particle ของ AMCL ไหลตามไปผิดที่ หุ่นวิ่งเพี้ยนหรือติด (ในรอบทดสอบ ติดอยู่ที่ waypoint 2) | หุ่นวิ่งตามเส้นทางต่อ ตำแหน่งตรงกับของจริง |
| ≈ 50.2 s | fault จบ | fault จบ |
| ≈ 52–55 s | – | `STATE` DEGRADED → RECOVERING (≈ 52.2 s) → NORMAL (≈ 55.2 s) ค่อย ๆ คืนความเชื่อใจ IMU |

ตัวเลขเวลามาจากการรันทดสอบจริงของ adaptive_v2 (ตรวจเจอ 20.70 s, DEGRADED 20.80 s, RECOVERING 52.20 s, NORMAL 55.20 s) และตรงกับ bag `adaptive_v2/imu_gyro_bias_run01` รอบอื่นอาจต่างกันเล็กน้อย

**หมายเหตุสำคัญเรื่อง baseline:** ในการทดลอง baseline ของ scenario นี้ไม่มีรอบไหนวิ่งถึงทุก waypoint ตามตำแหน่งจริง (0 จาก 5) ไม่ต้องรอให้จบ กด Ctrl+C ได้เมื่อเห็นความต่างชัดแล้ว (ประมาณ sim t = 60–80 s)

**เล่าประกอบ:** "ฝั่ง baseline เซนเซอร์ที่เสียถูกเชื่อเต็มที่ EKF เลยหมุนผิด และ AMCL ที่ใช้ odom ของ EKF ก็หลงตาม ฝั่งของเรา health_monitor จับได้ในไม่ถึงวินาที fusion_gate ตัด IMU ออก EKF ใช้ yaw rate จากล้อแทน"

### Demo B: LiDAR หาย (`scan_dropout`) แสดง map_odom_keeper

**เป้าหมาย:** ให้เห็นว่า LiDAR หาย 10 s หุ่นยังวิ่งต่อได้ และ AMCL กลับมาตรงที่ถูกต้อง

```bash
ros2 launch ftl_bringup nav.launch.py scenario:=scan_dropout fusion:=adaptive_v2 run_route:=true record:=false
```

| เวลา (sim) | เหตุการณ์ |
|---|---|
| 20 s | LiDAR หยุดส่ง `/scan` (ใน RViz กลุ่มจุด laser หายไป) |
| ≈ 20.65 s | `DETECTED` scan OK → ERROR `timeout` |
| ≈ 20.7 s | `STATE` NORMAL → DEGRADED และ map_odom_keeper ถือ `map→odom` ไว้ หุ่นวิ่งต่อด้วย EKF |
| ≈ 30 s | scan กลับมา: keeper ส่ง `/initialpose` ให้ AMCL เริ่ม particle ใหม่ในตำแหน่งที่ถูกต้อง (เห็นใน terminal 3 เป็นบรรทัด `LiDAR back after a gap: AMCL re-initialised at the held estimate`) |
| ≈ 32–35 s | `STATE` DEGRADED → RECOVERING → NORMAL |

เทียบกับ `fusion:=baseline`: ไม่มี scan AMCL หยุดส่ง `map→odom` และ Nav2 หยุดหุ่น (หรือสะดุด) ในช่วงนี้ ผลที่วัดได้จาก 5 รอบ: AMCL คลาดเฉลี่ย 0.06 m (v2) เทียบกับ 0.25 m ของ v1 ที่ไม่มีขั้นตอนส่ง `/initialpose`

**เล่าประกอบ:** "ตอน LiDAR หาย AMCL ไม่ได้ทำงาน keeper จึงถือตำแหน่งบนแผนที่ไว้ให้ พอ scan กลับมา แทนที่จะปล่อยให้ AMCL รับการเคลื่อนที่ 2 เมตรในก้าวเดียวแล้วเดาผิด เราบอกตำแหน่งที่ถูกต้องให้ผ่าน `/initialpose`"

### Demo C (ถ้ามีเวลา): ดูโครงสร้าง node

เปิด `ros2 run rqt_graph rqt_graph` หลัง Nav2 ขึ้น (ใช้ `fusion:=adaptive_v2` จะเห็นครบทุก node) แล้วตั้งค่าใน rqt_graph:
1. เปลี่ยน dropdown มุมซ้ายบนเป็น **Nodes/Topics (all)**
2. เอาติ๊ก **Leaf topics** และ **Dead sinks** ออก
3. ติ๊ก **Hide: tf** (และ Debug)
4. ใส่ filter: `/fault_injector,/health_monitor,/fusion_gate,/adaptive_supervisor,/map_odom_keeper,/ekf_filter_node,/amcl` (ถ้าชื่อไม่ตรง ดูชื่อจริงด้วย `ros2 node list`)
5. กดปุ่ม refresh

ถ้ากราฟยังรกเกินไป ใช้สไลด์ "5 node ที่เราเขียนเอง" แทน เพราะอ่านง่ายกว่า (กราฟของ Nav2 มี node และ topic ภายในเยอะมาก)

---

## 5. สิ่งที่ดูใน RViz

RViz ที่เปิดมากับ Nav2 มีส่วนที่เกี่ยวข้องดังนี้:

| สิ่งที่เห็น | ความหมาย |
|---|---|
| Amcl Particle Swarm (จุดลูกศรเล็ก ๆ) | กลุ่ม particle ของ AMCL ถ้ารวมตัวแน่นรอบหุ่น = มั่นใจ ถ้ากระจายหรือไหลออกจากหุ่น = กำลังหลง |
| LaserScan | scan ของ LiDAR หายไปตอน `scan_dropout` |
| Global/Local Costmap, Path | เส้นทางที่ Nav2 วางแผน |
| RobotModel | ตำแหน่งหุ่นตามที่ระบบเชื่อ (เทียบกับหุ่นจริงในหน้าต่าง Gazebo) |

**ความต่างที่น่าชี้ให้ดู:** ในหน้าต่าง Gazebo คือตำแหน่งจริง ใน RViz คือตำแหน่งที่ระบบเชื่อ ถ้าสองที่ไม่ตรงกัน = localization หลง

---

## 6. ดูผลจากข้อมูลที่เก็บไว้แล้ว (ไม่ต้องรัน sim)

ใช้เป็นสำรองถ้ารันสดไม่ได้ หรือเพื่อให้เห็นตัวเลขจากการทดลองจริง 220 รอบ

| อยากเห็น | เปิดไฟล์ |
|---|---|
| ตารางเปรียบเทียบ 4 ชุดทั้งหมด | `analysis/comparison/comparison.md` |
| route success เป็นกราฟ | `analysis/comparison/success_gt_rate.png` |
| ATE ของ `/odom` และ AMCL | `analysis/comparison/odom_ate_rmse.png`, `amcl_ate_rmse.png` |
| เส้นทางจริงเทียบที่ระบบเชื่อ (baseline) | `analysis/results/baseline/plots/traj_imu_gyro_bias.png` |
| เส้นทางเดียวกันของ adaptive v2 | `analysis/results/adaptive_v2/plots/traj_imu_gyro_bias.png` |
| กราฟ error ตามเวลา | `analysis/results/<set>/plots/error_<scenario>.png` |
| กราฟการตรวจจับของ health_monitor | `analysis/health_timeline/*.png` |
| รายงานฉบับเต็ม | `analysis/REPORT.md` |
| ทำไม v1 แย่ลงและ v2 แก้อย่างไร | `analysis/adaptive_v2/diagnosis.md` |

ดูข้อมูลดิบของรอบหนึ่ง: `ros2 bag info bags/adaptive_v2/imu_gyro_bias_run01`

---

## 7. อัดวิดีโอ demo ไว้ล่วงหน้า

1. เปิดโปรแกรมอัดหน้าจอ (เช่น OBS, SimpleScreenRecorder หรือ GNOME screen recorder: `Ctrl+Shift+Alt+R`) ตัวอัดจอกิน CPU ถ้าหุ่นหยุดกลางทาง ให้อัดใหม่
2. รัน Demo A สองรอบ (baseline แล้ว adaptive_v2) ให้เฟรมมี RViz + หน้าต่าง Gazebo + หน้าต่างกราฟ (หรือ terminal ไทม์ไลน์)
3. ตัดเฉพาะช่วง sim t = 15–60 s ของแต่ละรอบ เร่งความเร็ว 2 เท่า
4. วางสองคลิปเทียบกัน ซ้าย baseline ขวา adaptive_v2 ความยาวรวม 1–1.5 นาที
5. ถ้าเตรียม Demo B ด้วย ตัดช่วง sim t = 18–36 s

---

## 8. ลำดับพูดที่แนะนำ (5 นาที)

| นาที | ทำอะไร | สไลด์ที่เกี่ยวข้อง |
|---|---|---|
| 0:00–0:30 | บอกว่ากำลังจะเห็นอะไร: เซนเซอร์เสียตอนวินาทีที่ 20 | – |
| 0:30–2:30 | Demo A (วิดีโอเทียบ หรือรันสด adaptive_v2 อย่างเดียว) ชี้กราฟและ event ตามตารางข้างบน | ลำดับเหตุการณ์ imu_gyro_bias (e2e) |
| 2:30–4:00 | Demo B ชี้จังหวะที่ keeper ส่ง `/initialpose` | ลำดับเหตุการณ์ scan_dropout (handover) |
| 4:00–5:00 | เปิดกราฟเปรียบเทียบ `success_gt_rate.png` สรุปว่าทั้ง 55 รอบ baseline 78 % เทียบกับ v2 100 % | ตาราง route success |

---

## แก้ปัญหาเฉพาะหน้า

| อาการ | สาเหตุ | วิธีแก้ |
|---|---|---|
| มีหุ่นสองตัวใน Gazebo หรือ scan กระตุก | gz ค้างจากรอบก่อน | ปิดทั้งหมด `pkill -f "[g]z sim"` แล้วรันใหม่ |
| Nav2 ไม่ขึ้น หรือหุ่นไม่ออกตัว (ประมาณ 6 % ของรอบ) ใน terminal 3 ขึ้น `amcl/get_state service not available, waiting...` ซ้ำ ๆ | Nav2 เริ่มทำงานไม่สำเร็จ | Ctrl+C, `pkill -f "[g]z sim"` แล้วรันใหม่ ปกติหายทันที |
| หุ่นหยุดกลางทางหรือ TF warning เยอะ | CPU โหลดสูง | ปิดโปรแกรมอื่น แล้วรันใหม่ |
| ไทม์ไลน์/กราฟขึ้นแถบแดงหรือ `timeout` ที่ sim t ≈ 10 s ทั้งที่ยังไม่มี fault | false positive ตอนเริ่มระบบที่รู้อยู่แล้ว (ดู REPORT.md) | อธิบายว่าเป็นข้อจำกัดที่รู้ ไม่ใช่ fault |
| baseline ไม่วิ่งจบ | เป็นผลที่คาดไว้ใน imu_gyro_bias | กด Ctrl+C เมื่อเห็นความต่างแล้ว |
| `rqt_graph`, กราฟ หรือไทม์ไลน์ว่าง | `ROS_DOMAIN_ID` ไม่ตรง หรือยังไม่ source | `source ~/ftl_ws/install/setup.bash` และเช็ก `echo $ROS_DOMAIN_ID` ให้ตรงกับ terminal 3 |
| รัน `ros2 node list` แล้วไม่เห็น `/fusion_gate` ฯลฯ | ใช้ `fusion:=baseline` (ไม่มี node ของส่วนที่ 4) | ใช้ `fusion:=adaptive_v2` |
| terminal 1 ขึ้นคำเตือน `FigureCanvasAgg is non-interactive` | ไม่มีหน้าจอ/ใช้ backend แบบไม่มี GUI | รันจาก terminal ที่อยู่บนเดสก์ท็อป (มี `DISPLAY`) |

---

## หลัง demo

```bash
pgrep -f "[g]z sim" && pkill -f "[g]z sim"
```

demo ไม่ได้บันทึก rosbag (`record:=false`) จึงไม่มีไฟล์ค้างใน `bags/`

> **หมายเหตุ:** `scripts/demo.sh` รวมขั้นตอนข้างบนไว้ในคำสั่งเดียว (`bash scripts/demo.sh --scenario ... --fusion ... --plot --timeline`) ใช้ได้ถ้าสะดวก แต่ไม่จำเป็น
