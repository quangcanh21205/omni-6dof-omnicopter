# Omnicopter 6-DoF — 8 rotor, khung lập phương 360 mm

> A fully-actuated 8-rotor omnicopter: cascade 6-DoF controller designed in MATLAB/Simulink,
> verified in PX4 SITL (Gazebo), and flown on real hardware through ROS 2 offboard control.

Máy bay 8 động cơ **điều khiển được độc lập cả 6 bậc tự do**: có thể giữ vị trí khi thân nghiêng
hay lật, hoặc di chuyển mà vẫn giữ thân phẳng. Dự án đi từ mô hình MATLAB, qua mô phỏng PX4 SITL,
đến máy thật.

```
 GĐ1  MATLAB / Simulink (MIL)  ──►  GĐ2  PX4 SITL + Gazebo + ROS 2  ──►  GĐ3  Phần cứng thật
      tune PID, kịch bản S1-S3        node điều khiển 6-DoF ngoài PX4        cùng node, PX4 1.18
      sinh C++ (MATLAB Coder)         PX4 chỉ làm control allocation        uXRCE-DDS qua USB
```

## Kiến trúc điều khiển

```
 vehicle_odometry ──► cascade 6-DoF (node ROS 2, 200 Hz) ──► [F_b ; τ_b] ──► PX4 control allocation ──► 8 motor
   (PX4 EKF2)         vị trí P → vận tốc PID                 wrench thân      (CA_ROTOR, B⁺,               DShot 3D
                      tư thế P (quaternion) → rate PID       FRD, chuẩn hoá    thrust_and_torque offboard)  (2 chiều)
```

- **Không** dùng 8 PID cho từng motor. Bộ điều khiển xuất lực và mômen mong muốn, PX4 chia ra 8 motor qua ma trận allocation.
- PX4 chạy ở chế độ Offboard `thrust_and_torque`, nhận `vehicle_thrust_setpoint` và `vehicle_torque_setpoint` ở 200 Hz.
- PX4 chuẩn hoá allocator theo từng trục. Node phải bù bằng `thrust_scale ≈ 0.19` và `torque_scale ≈ 1.55` (`px4_alloc.py`).

## Cấu trúc thư mục

| Thư mục | Nội dung |
|---|---|
| `PID_tune_matlab/` | GĐ1, khung 300 mm (đóng băng): mô hình Simulink 6-DoF, tune PID, MIL S1/S2/S3 |
| `PID_tune_matlab_360/` | GĐ1 cho khung thật 360 mm: hình học từ URDF, `run_phase1.m`, `export_gains_json.m` |
| `simulink/` | Bộ điều khiển dạng `#codegen` → **MATLAB Coder sinh C++**, kiểm tra SIL, node ROS 2 C++ `omni_offboard_cpp/`, URDF |
| `sitl/` | GĐ2: script cài PX4 + Gazebo + ROS 2, airframe/model SDF, chạy kịch bản, log CSV, phân tích |
| `sitl/omni360/` | SITL khung 360 mm (`run_360.sh`, model, airframe) |
| `realtime/` | GĐ3, phần cứng thật: node `omni_hw` (`hw_flight`, `teleop_flight`, safety), tham số FC, thẻ SD, công cụ test bench, log bay. Xem [`realtime/README.md`](realtime/README.md) |
| `realtime/bench/` | Công cụ kiểm tra trên bàn: `motor_test.py`, `direction_check.py`, `torque_check.py`, ... Hướng dẫn: [`HUONG_DAN_TEST.md`](realtime/bench/HUONG_DAN_TEST.md) |
| `docs/` | Tài liệu tham khảo |
| `PROJECT_STATE.md` | Nhật ký trạng thái và các quyết định kỹ thuật đã chốt |

## Kết quả

### GĐ1 — MATLAB MIL (khung 300 mm)

| Kịch bản | Mô tả | Kết quả |
|---|---|---|
| S1 | Bước nhảy vị trí X/Y/Z | pos RMSE 13.7 mm, nghiêng tối đa 0.40° |
| S2 | Giữ vị trí khi roll/pitch 90°, lật 180° | lệch tối đa 21.9 mm, sai số góc 0.75° |
| S3 | Quỹ đạo 3D + nhiễu | pos RMSE 13.7 mm, att 0.098° |

Mã C++ sinh bằng MATLAB Coder trùng với MATLAB đến **6.2e-15** (kiểm tra SIL trên S1/S2/S3).

### GĐ2 — PX4 SITL + Gazebo (node 6-DoF)

| Kịch bản | Kết quả |
|---|---|
| S1 | pos RMSE 234 mm (setpoint mượt), thân giữ phẳng |
| S2 | giữ vị trí khi roll 90° (lệch ~1 cm); khung 360: lật 180° trọn vẹn, 41–56 mm / 0.55° |
| S3 | **pos RMSE 25.8 mm, att 1.41°**: đạt chuẩn MIL (≤ 50 mm, ≤ 2°); khung 360: 36.9 mm / 0.13° |

Node C++ sinh từ Simulink cũng bay trọn S3 trong SITL.

### GĐ3 — Phần cứng thật (đang làm)

- PX4 1.18 build riêng `micoair_h743-v2_omni`. Laptop ↔ FC dùng uXRCE-DDS qua USB, odometry ~100 Hz.
- Bảng allocation 8 motor đã kiểm trên máy thật bằng phép thử A/B. Kết quả: cất cánh **thẳng, không nghiêng** (2026-12-29).
- Kiểm tra chiều mômen khi tháo cánh: bộ điều khiển chống lại đúng mọi chiều nghiêng và quay.
- Còn lại: đo Tmax với pin đầy, bay giữ độ cao có điều khiển (tethered), **nguồn vị trí ngang trong nhà** (optical flow / camera + ArUco / mocap).

## Phần cứng

| Thành phần | Chi tiết |
|---|---|
| Khung | Lập phương 360 mm, 8 motor ở 8 đỉnh, trục nghiêng ~45° |
| Khối lượng | 1.5 kg (kể cả pin) |
| Motor / cánh | 8× 2306.5, cánh 3D 5×3.5×3 (đảo chiều được) |
| ESC | 2× BLHeli_32 4-in-1, DShot600 3D |
| FC | MicoAir743v2 (STM32H743), PX4 1.18 |
| Pin | LiPo 6S |
| Điều khiển | Laptop (ROS 2 Humble) qua USB; tay cầm Flydigi Vader 4 Pro |

## Bắt đầu nhanh

**Yêu cầu:** Ubuntu 22.04, ROS 2 Humble, PX4-Autopilot v1.18 (`~/PX4-Autopilot`), Gazebo Harmonic,
Micro XRCE-DDS Agent, MATLAB R2025a (+ Control System Toolbox, MATLAB Coder) cho GĐ1.

```bash
# Cài môi trường SITL
bash sitl/setup/01_install_platform.sh
bash sitl/setup/02_make_ros2_ws.sh

# GĐ1: tune và kiểm tra MIL (trong MATLAB)
#   cd PID_tune_matlab_360; run_phase1

# GĐ2: chạy kịch bản SITL khung 360 mm
bash sitl/omni360/run_360.sh 3

# GĐ3: bản sao SITL của máy thật, rồi máy thật
TMAX=8.0 bash realtime/sitl/run_hw_sitl.sh
MicroXRCEAgent serial --dev /dev/ttyACM0 -b 921600
ros2 run omni_hw teleop_flight --ros-args -p tmax:=8.0
```

Các lệnh test trên máy thật: [`realtime/bench/HUONG_DAN_TEST.md`](realtime/bench/HUONG_DAN_TEST.md).

## An toàn

Bay thử máy thật **luôn buộc dây**, đứng xa ≥ 2 m. Có nút tắt motor (B trên tay cầm). Node tự disarm khi:
odometry quá cũ, vượt hàng rào ảo, sai số góc hoặc vị trí lớn, hay vòng lặp bị trễ. Mất link quá 0.5 s thì PX4 tự disarm.
Không thả máy bay tự do khi chưa có nguồn vị trí ngang.

## Ghi chú kỹ thuật

- PX4 v1.18 dùng tên topic có hậu tố `_vN` cho message có version > 0 (ví dụ `vehicle_status_v5`, `vehicle_command_v1`).
- Cần đặt `COM_DISARM_LAND = -1`, nếu không PX4 sẽ tưởng đã hạ cánh khi thân nghiêng ≥ 90° và tắt motor.
- Build PX4 với CMake 4.x cần `CMAKE_POLICY_VERSION_MINIMUM=3.5`.
- Chi tiết và lịch sử quyết định: [`PROJECT_STATE.md`](PROJECT_STATE.md).
