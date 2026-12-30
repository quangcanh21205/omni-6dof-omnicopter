# GĐ3 — Omnicopter 360 mm trên phần cứng thật

Máy: khung 360 mm, 1.5 kg (đủ pin 6S), 8× 2306.5 + cánh 3D 5×3.5×3, ESC DShot600 3D (PX4 `DSHOT_3D_ENABLE`), MicoAir H743.
Điều khiển: cascade 6-DoF chạy trong node ROS 2 `omni_hw/hw_flight` → PX4 chỉ làm allocator (`thrust_and_torque`).

## Thư mục
| Đường dẫn | Nội dung |
|---|---|
| `params/gen_params.py` | **Nguồn duy nhất** của tham số PX4 (bảng CA_ROTOR theo QGC Motor 1..8 đã đo, an toàn). Sinh `omni360_hw.params` (QGC) + `omni360_hw_nsh.txt` |
| `config/gains_omni360_hw.json` | Gain SI xuất từ `PID_tune_matlab_360` (`export_gains_json.m`) |
| `bench/motor_direction_table.py` | Bảng kiểm tra chiều lực đẩy từng motor khi đã gắn cánh |
| `bench/thrust_fit.py` | Fit `Tmax` và `THR_MDL_FAC` từ phép đo lực đẩy |
| `ros2/omni_hw/` | Node bay thật (symlink vào `~/ros2_ws/src/omni_hw`), `safety.py` + test |
| `sitl/run_hw_sitl.sh` | Bay node thật trên **bản sao SITL của máy thật** (1.5 kg, đúng thứ tự motor/KM, đúng tham số an toàn), cách ly |
| `logs/` | CSV bay (`hw_*.csv`), `logs/sitl/` cho SITL |

## Quy trình (theo thứ tự, không bỏ bước)
1. **Nạp tham số**: `python3 params/gen_params.py` → QGC › Parameters › Tools › Load from file › `params/omni360_hw.params` → reboot.
2. **Chiều lực đẩy** (gắn cánh, buộc chặt khung, thanh trượt ~10 %, từng motor): `python3 bench/motor_direction_table.py`. Lực đẩy phải đúng cột “thrust with + slider”. Sai → đảo chiều motor đó trong BLHeli (không sửa bảng CA).
3. **Đo lực đẩy** 1 motor + cánh 3D trên 6S (cân + QGC Actuators, u = 0.1…0.8, cả chiều âm) → CSV `u,grams` → `python3 bench/thrust_fit.py thrust.csv`.
   - `THR_MDL_FAC` → sửa trong `params/gen_params.py`, nạp lại bước 1.
   - `Tmax` → `P.motor.kT = Tmax/2500^2` trong `PID_tune_matlab_360/params_omnicopter.m` → `run_phase1.m` → `export_gains_json(P, '.../realtime/config/gains_omni360_hw.json')`.
4. **SITL bản sao**: `TMAX=<Tmax> sitl/run_hw_sitl.sh` phải kết thúc `land -> disarmed landed`.
5. **Bay lần đầu** (dây bảo hộ chùng 20 cm, RC có kill switch, người cầm RC sẵn sàng):
   ```bash
   ros2 run omni_hw hw_flight --ros-args -p tmax:=<Tmax> -p hover_alt:=0.4 -p hold_time:=10.0
   ```
   Phi công **tự arm và chuyển Offboard** bằng RC; node: climb → hold → descend → land → disarm.

## Lớp an toàn
| Sự kiện | Phản ứng |
|---|---|
| Odometry cũ > 0.1 s, NaN, vòng lặp trễ > 25 ms | node disarm (force) |
| Ra khỏi hàng rào (0.8 m ngang, +1.0/−0.3 m đứng), sai số vị trí > 0.4 m, sai số góc > 25°, tốc độ góc > 4 rad/s | node disarm |
| Node/ROS chết hoặc mất link | PX4 `COM_OF_LOSS_T 0.5 s` → `COM_OBL_RC_ACT 7` disarm |
| Nghiêng > 45° trong 0.3 s | PX4 failure detector (`FD_TILT_ERROR`; đặt −1 khi bay S2 lật) |
| Phi công rời Offboard | node ngừng điều khiển |
| Hạ cánh | không dựa vào độ cao (baro trôi): lực đứng < 0.5 mg + đứng yên 0.5 s |

Đã kiểm chứng trong SITL bản sao: nhiệm vụ hover đầy đủ; geofence → disarm; tắt node giữa trời → PX4 disarm sau ~0.5 s.

## Ghi chú kỹ thuật (đừng gỡ bỏ)
- PX4 chuẩn hóa ma trận allocator theo từng trục: node nhân `thrust_scale ≈ 0.19`, `torque_scale ≈ 1.55` (`omni_offboard/px4_alloc.py`). Không bù → lực gấp ~5 lần.
- `COM_DISARM_LAND = -1`: nếu không, PX4 tắt motor giữa trời khi thân nghiêng.
- Trong SITL, ước lượng độ cao EKF lệch thấp 3–11 cm so với thật; máy thật (baro) có thể tương tự.

## Bay bằng tay cầm (Flydigi Vader 4, XInput) — `teleop_flight`
Kết nối: laptop ↔ MicoAir USB = uXRCE-DDS (`fc_sd/etc/extras.txt` trên thẻ SD; QGC qua USB tắt khi file còn đó).
```bash
MicroXRCEAgent serial --dev /dev/ttyACM0 -b 921600          # terminal 1
ros2 run omni_hw teleop_flight --ros-args -p tmax:=<Tmax>   # terminal 2
```
| Điều khiển | Chức năng |
|---|---|
| START giữ 1 s + cần trái kéo hết xuống | Offboard + arm (motor vẫn tắt) |
| Cần trái lên/xuống | leo/hạ (≤ 0.5 m/s); đẩy lên lần đầu = cất cánh |
| Cần trái trái/phải | quay yaw (≤ 60°/s) |
| Cần phải | tịnh tiến, thân giữ phẳng |
| LB + cần phải | nghiêng thân (≤ 20°), không tịnh tiến |
| **B** | **KILL — disarm ngay** |
| Thả cần | giữ độ cao (+ giữ vị trí ngang nếu PX4 có vị trí) |
| Cần trái kéo xuống khi đã chạm đất | tự disarm sau 1 s |
| Mất tay cầm khi bay | giữ phẳng, hạ 0.3 m/s, disarm khi chạm đất |

Chế độ ngang tự chọn theo cờ hợp lệ của PX4 (`vehicle_local_position`): `pos` (có vị trí) → `vel` (chỉ vận tốc) → `acc` (không có gì).
**Không có GPS / optical flow / mocap thì chỉ có `acc`: máy trôi ngang và độ cao (chỉ baro) trôi** — SITL cho thấy trôi 1.6–6 m và độ cao lệch tới ±1 m trong 25 s. Bay trong nhà cần nguồn vị trí.

SITL: `JOY_SCRIPT=fly|kill|lost sitl/run_hw_sitl.sh` (thêm `AF_EXTRA=$PWD/sitl/nogps.params` để mô phỏng trong nhà).
