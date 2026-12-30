# Omnicopter 6-DoF — Project State & Handoff

> **Quy tắc cho AI/Chatbot:** Đọc file này TRƯỚC TIÊN để nắm bối cảnh.
> KHÔNG tự ý quét lại `docs/`, `graphify-out/`, hay `PID_tune_matlab/` trừ khi
> được yêu cầu cụ thể. Cập nhật file này sau mỗi mốc quan trọng.

_Cập nhật: 2026-12-17_

## 1. Kiến trúc thư mục
- `PID_tune_matlab/` — **[ĐÓNG BĂNG]** Mô hình MIL 6-DoF trên MATLAB (3/3 PASS). Chỉ dùng lấy tham số chuẩn & đối chiếu.
- `sitl/` — **[GĐ2]** PX4 SITL + Gazebo + ROS 2. Canonical copy:
  - `setup/` — `01_install_platform.sh`, `02_make_ros2_ws.sh`, `03_run_sitl.sh`, `analyze_log.py`
  - `ros2_ws/omni_offboard` → symlink tới `~/ros2_ws/src/omni_offboard` (code chạy thật)
  - `px4_airframes/` — backup airframe `8012`,`8013` + model SDF `omnicopter_p1`, `omnicopter_mp1`
  - `logs/` — CSV S1/S2/S3 (đã gom gọn từ `phase2_logs/`, xóa `phase2_setup/` và `phase2_logs/`)
- `simulink/` — **[Hướng A — ĐÃ HOÀN THÀNH codegen]** MATLAB R2025a (+ MATLAB Coder + Simulink Coder, đã cài) nối qua MCP (`mcp__matlab__*`).
  - `omni_ctrl_codegen.m` cascade #codegen → **MATLAB Coder sinh C++** (`generated/omni_ctrl_cg/`, 9 cpp + 11 h).
  - **SIL verify (`verify_sil_equivalence.m`): max|Δ|=6.2e-15** trên S1/S2/S3 (mã sinh ≡ MATLAB).
  - `omni_offboard_cpp/` node ROS2 C++ dùng mã sinh (`USE_SIMULINK_CODEGEN`), vendor `tmwtypes.h` self-contained; glue fallback thuần C++ vẫn còn. **colcon build OK**; kiểm số: hover F_b=(0,0,mg), roll90 (0,mg,0).
  - Chạy: `NODE=cpp sitl/run_scenario.sh <scn> gz_omnicopter_mp1 30.37`.
  - ✅ **S3 bay trọn trong SITL bằng node C++ codegen** (arm+offboard+settle+25s+disarm, không lật). Chuỗi Hướng A `.m→MATLAB Coder→C++→ROS2→bay` hoàn tất. (node C++ chưa ghi CSV — số trùng Python theo SIL.)
- `realtime/` — **[GĐ3 — phần cứng thật, 2026-12-21]** xem `realtime/README.md`. Máy 1.5 kg, 6S, cánh 3D 5×3.5×3, DShot 3D trên PX4. Bảng CA_ROTOR theo QGC Motor 1..8 (URDF [1 4 2 3 5 8 6 7]) đã kiểm khớp URDF, cond(Bn) 1.33.
  - Node `omni_hw/hw_flight` (hover: climb/hold/descend/land + safety), gain từ `config/gains_omni360_hw.json`.
  - SITL bản sao máy thật (`sitl/run_hw_sitl.sh`): hover OK, geofence → disarm, node chết → PX4 disarm sau 0.5 s.
  - FC: **PX4 1.18 build `micoair_h743-v2_omni`** (bản default vượt flash 2.7 KB; file `~/PX4-Autopilot/boards/micoair/h743-v2/omni.px4board`). Tham số: `realtime/params/` (`fc_params.py`, backup, `fc_full_state.params`). Thẻ SD đã format lại (FAT hỏng).
  - Laptop ↔ FC: **uXRCE-DDS qua USB /dev/ttyACM0** nhờ `extras.txt` trên SD (`realtime/fc_sd/`); QGC qua USB tắt.
  - Tay cầm Flydigi Vader 4 (XInput, /dev/input/js0, `config/joy_map.json`), node `omni_hw/teleop_flight`: SITL OK (bay/kill/mất tay cầm). **Không nguồn vị trí → trôi ngang + độ cao trôi** (SITL no-GPS).
  - 2026-12-28: tham số FC bị reset về mặc định (phát hiện từ so sánh 24/12) → nạp lại `fc_full_state.params` (SYS_AUTOSTART 8001 trước, reboot, ghi, reboot, ghi lại); diff `omni360_hw.params` & `restore_after_v118.params` = 0, giữ được qua reboot. Đã khôi phục `extras.txt` (DDS qua USB OK, odometry 100 Hz); `extras.txt.bak` vẫn còn trên SD. Backup trước khi nạp: `params/backup/fc_20261228_215136.params`.
  - 2026-12-29: thử công suất hở (motor_test --hover, pin yếu ~3.3 V/cell): nhấc lên ở ~34% nhưng lật (bình thường khi không có vòng thăng bằng); Tmax thô ~8.7 N @18 V. Vị trí 8 motor khớp cấu hình (mũi tên FC = mặt "trái" theo cách gọi của người dùng). Kiểm tra chiều mômen tháo cánh (`bench/torque_check.py`): PX4 thấy đúng tư thế, mômen node chống lại mọi chiều nghiêng/quay → ĐÚNG. Cảm biến dòng đọc chập chờn (chưa xử lý).
  - 2026-12-29 (chiều): **A/B chiều motor: đảo dấu M3–M6 (motor_test --flip 3 4 5 6) → máy nhấc THẲNG, không nghiêng** (cấu hình cũ: lật 90°). ⇒ chiều thật M3–M6 ngược CA_ROTOR2..5 (AX/AY/AZ, KM) trong gen_params/FC — ĐÃ sửa gen_params.py (M3–M6: đảo trục AX/AY/AZ, GIỮ KM = đảo cả cột), sinh lại omni360_hw.params, vá fc_full_state.params (12 CA_ROTOR2..5_A*). Backup: realtime/params/backup/pre_flip_M3-6_20261229_142025/. ĐÃ nạp vào FC 2026-12-29 14:30 (12 tham số, đọc lại khớp, giữ sau reboot; backup trước khi ghi: params/backup/fc_20261229_142928.params). extras.txt khôi phục qua MAVFTP, DDS chạy lại (odometry ~98 Hz). Trên SD còn extras.txt.off + extras.txt.bak (vô hại). Mẫu cất cánh mới ≈ tất cả dương. Node/motor_test đọc gen_params nên tự khớp; gain không đổi (giá trị suy biến B không đổi). Pin ~21 V lúc nghỉ: nấc 37% vẫn yếu. motor_test có --ramp 1.5 s (tránh sụt áp khởi động).
  - 2026-12-29 15:00: bảng mới (không --flip, mẫu cất cánh cả 8 dương) — người dùng xác nhận **cất cánh thẳng OK ở nấc 12 (46%)**; nhấc yếu từ 34%. Pin ~21 V nghỉ/~18.2 V tải ⇒ Tmax ≈ 8.7 N/motor ở 18.3 V (mô hình tuyến tính, nhấc ở 34%); pin đầy dự kiến lớn hơn. 46% chỉ giữ ~4 s trước khi pin chạm 3.0 V/cell. motor_test: hover tối đa 50%, 30 s, chờ dữ liệu PX4 tới 6 s.
  - **Còn thiếu**: Tmax thật (giả định 8 N), THR_MDL_FAC, nguồn vị trí trong nhà (flow+rangefinder / mocap), FC báo "heading invalid / magnetic interference".

- `PID_tune_matlab_360/` — **[Khung thật 360 mm, 2026-12-21]** bản sao GĐ1 với hình học từ `simulink/urdf/omni.urdf`. Control System Toolbox đã cài → chạy `run_phase1.m` (gain chính thức; `run_phase1_no_toolbox.m` chỉ là dự phòng). m, J, chiều quay, motor còn là PLACEHOLDER. MIL 2/3 PASS (S1 settling 3.72 s > 3 do tune dịu). Hình học PX4: `px4_ca_geometry_360.params`.

- `sitl/omni360/` — **[SITL khung 360 mm]** `run_360.sh <1|2|3>` chạy cách ly (không đụng phiên PX4 khác, không sửa PX4). Node: `-p profile:=omni360 -p tmax:=<Tmax>`.
  - S1 112 mm/0.10°, S2 41–56 mm/0.55° (lật 180° trọn vẹn), S3 36.9 mm/0.13° (RMSE).
  - **gz không đảo chiều motor**: lệnh 0 = 550 rad/s → lực lệch nền: p1 13 N + 6.5 N·m (nguyên nhân rất có thể khiến p1 lật), mp1 = 0. Đã khắc phục cho 360 bằng `signed_relay.py`.
  - **Allocator PX4 chuẩn hóa từng trục**: node phải nhân `thrust_scale/torque_scale` (`px4_alloc.py`); profile cũ `p1` không bù.
  - **COM_DISARM_LAND = -1** bắt buộc khi nghiêng ≥ 90° (PX4 tưởng đã hạ cánh và tắt motor giữa trời).

### Vị trí file sống (ngoài Omni/)
- PX4: `~/PX4-Autopilot` (v1.18.0-beta, gz Harmonic). Build: `CMAKE_POLICY_VERSION_MINIMUM=3.5 make px4_sitl gz_<model>`
- ROS 2 ws: `~/ros2_ws` (px4_msgs + omni_offboard). Humble.
- Agent: `/usr/local/bin/MicroXRCEAgent`

## 2. Thông số nền & Bộ điều khiển cốt lõi
- **Vật lý (GĐ1):** Omnicopter 8 rotor, khung lập phương 30×30×30 cm, `m=1.20 kg`, `J=diag(0.020,0.020,0.023) kg·m²`, κ=0.016, Tmax≈6 N/rotor, `cond(B)=1.00`.
- **Điều khiển:** Cascade 6-DoF (12 vòng: 3 P vị trí + 3 P thái-quaternion + 3 PID vận tốc + 3 PID rate) → wrench `[F_b; tau_b]` → Control Allocation `B⁺`. **KHÔNG** dùng 8 PID cho từng motor.
- **Port sang ROS2:** `omni_offboard/controller.py` (cascade) + `offboard_6dof.py` (NED↔ENU, lật FRD, chuẩn hoá wrench/Tmax, publish `vehicle_thrust_setpoint`+`vehicle_torque_setpoint` @200Hz, OffboardControlMode.thrust_and_torque).

## 3. Bảng tiến độ
| Giai đoạn / Cấu hình | Trạng thái | Kết quả đo | Ghi chú |
| :--- | :--- | :--- | :--- |
| GĐ1: MATLAB MIL (S1/S2/S3) | ✅ Xong | 3/3 PASS | Chuẩn đối chiếu (<50mm, tilt≤1°) |
| GĐ2: Stock `8011` + mc_pos_control | ✅ Thử | S1 RMSE 709mm | Khung nặng J=0.085, underactuated |
| GĐ2: `8013 mp1` + mc_pos_control | ⚠️ Dừng | 2.2m/13.2m bimodal | Khung nhẹ không hợp mc_pos |
| GĐ2: `8013 mp1` + **Node 6-DoF** (S1) | ✅ Tốt | **S1 RMSE 234mm** (setpoint mượt) / 393mm (step), att 4.3–8.4° | Tách pha takeoff (settle 6s) + min-jerk ramp 1s cho step (giữ nguyên gain). Giữ thân phẳng. (ban đầu 616mm) |
| GĐ2: `8013 mp1` + Node 6-DoF (S2) | ◐ Một phần | giữ vị trí khi roll 90° (dev ~1cm) ✓; kẹt ở chuỗi flip sau | Hình học stock đủ roll 90° nhưng đuối cho flip 180° đầy đủ. Full S2 cần hình học đẳng hướng p1. |
| GĐ2: `8012 p1` + Node 6-DoF | ❌ Lỗi | Lật 179° | Audit: SDF↔CA_ROTOR & B khớp 100%. **Phép thử 1 (âm tính):** đổi cả 8 về ccw + KM +0.016 vẫn lật → KHÔNG phải dấu cw. mp1 cùng MIN=0 cũng cần 4 rotor âm mà bay được → nghi subtlety thực thi thrust/link-pose của gz cho bộ trục p1 cụ thể. Còn Phép thử 2 (log actuator_motors runtime). Time-box 1–2 buổi. |
| GĐ2: `8013 mp1` + Node 6-DoF (S3) | ✅ **ĐẠT MIL** | **pos RMSE 25.8mm (max 43), att 1.41°** | Quỹ đạo 3D Lissajous + a_ref feedforward. Đạt chuẩn MIL S3 (≤50mm, ≤2°). |
| GĐ3: simulink/ realtime/ | ⏳ Chưa | — | Chờ xong GĐ2 |

### Bảng so sánh MIL (GĐ1) ↔ SITL (GĐ2, mp1 + Node 6-DoF)
| Kịch bản | MIL GĐ1 | SITL mp1 6-DoF | Nhận xét |
| :--- | :--- | :--- | :--- |
| S1 (step X/Y/Z) | pos RMSE 13.7mm; tilt max 0.40° | pos RMSE 393mm (steady-state ~cm), att 4.3° | RMSE dồn ở quá độ step 1m; giữ thân phẳng tốt |
| S2 (hold + roll/pitch 90°, flip 180°) | dev max 21.9mm, góc max 0.75° | giữ vị trí khi roll 90° (dev ~1cm) ✓; kẹt ở flip sau | Full flip cần hình học p1 |
| S3 (3D traj + nhiễu) | pos RMSE 13.7mm, att 0.098° | **pos RMSE 25.8mm, att 1.41°** ✅ | Đạt chuẩn MIL; sát GĐ1 nhất |

## 4. Quyết định đã chốt ("không lặp lại đường cụt")
1. **Không tune lại mc_pos_control của PX4** cho khung GĐ1 (sai bản chất underactuated vs 6-DoF).
2. **Dùng Offboard `thrust_and_torque`** (`/fmu/in/vehicle_thrust_setpoint`+`vehicle_torque_setpoint` @200Hz); **KHÔNG clip cứng [-1,1]** trước khi chia Tmax (wrench 6-DoF vượt ±1 là bình thường).
3. **Không nghi mapping SDF↔CA_ROTOR của p1 nữa** — đã kiểm chứng tĩnh khớp B gốc GĐ1.
4. **PX4 v1.18 dùng topic versioned `_vN`** cho message version>0 (vehicle_command_v1, vehicle_status_v5, vehicle_command_ack_v2, vehicle_attitude_setpoint_v1); version-0 giữ tên gốc (vehicle_odometry, offboard_control_mode, trajectory_setpoint, vehicle_thrust/torque_setpoint).
5. **Build PX4 cần `CMAKE_POLICY_VERSION_MINIMUM=3.5`** (CMake 4.x vs jsoncpp/gz). Cảnh báo: target gz tự chạy sim; nếu lỗi sim spam log vô hạn → luôn chặn/timeout log.

## 5. Việc cần làm tiếp (theo thứ tự)
1. Tách pha takeoff + hiệu chỉnh scale Tmax trục Z trong `omni_offboard` để S1 trên mp1 < 150mm.
2. Chạy + log đủ S2, S3 trên `omnicopter_mp1`, phân tích bằng `analyze_log.py`.
3. (Song song) So plugin reversible-motor SDF giữa stock 8011 và 8012_p1; log `actuator_motors` lúc hover để gỡ p1.
4. ✅ ĐÃ XONG: Chương 8 (bảng đối chiếu 3 tầng MIL↔SITL mc_pos↔SITL 6-DoF cho S1/S2/S3 + điều tra p1) đã ghi vào `Thuyet_Minh_Du_An_Omnicopter_6DoF.docx` (backup: `.bak.docx`; script: `sitl/append_gd2_report.py`).
5. Bước kế: chọn hướng A (`simulink/` co-sim/codegen) hoặc B (`realtime/` port C++ + HIL + bench test ESC 3D theo `docs/BLHeli_32`).

## 6. Lệnh chạy nhanh (4 terminal)
```bash
# T1: cd ~/PX4-Autopilot && CMAKE_POLICY_VERSION_MINIMUM=3.5 make px4_sitl gz_omnicopter_mp1
# T2: MicroXRCEAgent udp4 -p 8888
# T3: source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash; ros2 topic list | grep /fmu/
# T4: ros2 run omni_offboard offboard_6dof --ros-args -p scenario:=1 -p tmax:=30.37
#     (mp1 tmax≈30.37 ; p1 tmax=6.0) → log mặc định trong offboard_6dof cần trỏ về ~/Documents/Omni/sitl/logs/
# phân tích: python3 sitl/setup/analyze_log.py <log.csv>
```
