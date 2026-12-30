# Hướng dẫn chạy test trên phần cứng (Omni 360, MicoAir743v2, PX4 1.18)

Cập nhật: 2026-12-30. Bảng motor đã sửa (M3–M6 đảo trục, 2026-12-29): mẫu cất cánh = cả 8 motor lệnh **dương**.

## 0. An toàn (đọc trước mỗi lần chạy motor)

- Máy **buộc dây** 4 góc, bạn đứng xa **≥ 2 m**. Không cầm máy khi motor quay.
- Pin LiPo 6S: chỉ chạy khi pin lúc nghỉ **≥ 3.5 V/cell (21 V)**; muốn treo lâu cần pin đầy (~25 V).
  `motor_test.py` tự cắt khi áp < 3.0 V/cell lúc chạy.
- Cáp USB dài, chùng, buộc dọc dây buộc máy, không đi qua vùng cánh.
- Dừng khẩn cấp: **Ctrl+C** (motor_test/direction_check), nút **B** trên tay cầm (teleop_flight).

## 1. Mở terminal (mỗi terminal mới đều phải chạy)

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
cd ~/Documents/Omni/realtime/bench
```

## 2. Bật cầu nối DDS qua USB (terminal riêng, để chạy suốt buổi)

Chỉ chạy **một** agent. Kiểm tra trước: `pgrep -ax MicroXRCEAgent` (có dòng in ra = đang chạy, bỏ qua bước này).

```bash
MicroXRCEAgent serial --dev /dev/ttyACM0 -b 921600
```

Dừng: Ctrl+C trong terminal đó. Khi agent chạy, **QGroundControl / MAVLink trên USB không dùng được** (xem mục 9).

## 3. Kiểm tra kết nối (chỉ đọc, không quay motor)

```bash
bash check_link.sh                                   # USB, topic, odometry, tư thế
ros2 topic hz /fmu/out/vehicle_odometry              # phải ~100 Hz
ros2 topic echo --once /fmu/out/battery_status_v1 | grep voltage_v   # điện áp pin
```

Nếu script báo `no data from PX4 (agent running?)`: đợi 5 giây sau khi bật agent / cắm pin rồi chạy lại.

## 4. Thử motor (`motor_test.py`) — cánh lắp, máy buộc dây

| Mục đích | Lệnh |
|---|---|
| Từng motor riêng (tối đa 25%, 3 s) | `python3 motor_test.py --motors 1 --value 0.15 --time 3 --min-cell 3.2` |
| Lần lượt cả 8, nghỉ 5 s giữa mỗi motor | `python3 motor_test.py --motors 1 2 3 4 5 6 7 8 --value 0.15 --time 3 --pause 5 --min-cell 3.2` |
| **Mẫu cất cánh** cả 8 motor (nấc) | `python3 motor_test.py --hover --value 0.31 --time 10 --min-cell 3.2` |
| Chỉ một nhóm trong mẫu cất cánh | `python3 motor_test.py --hover --motors 1 2 3 4 --value 0.15 --time 10 --min-cell 3.2` |
| Đảo dấu vài motor (thử A/B chiều quay) | `python3 motor_test.py --hover --flip 3 4 5 6 --value 0.25 --time 3 --min-cell 3.2` |

Các nấc đã dùng (`--value`): 1=0.10, 2=0.14, 3=0.18, 4=0.22, 5=0.25, 6=0.28, 7=0.31, 8=0.34, 9=0.37,
10=0.40, 11=0.43, 12=0.46. Giới hạn `--hover`: value ≤ 0.50, time ≤ 30 s, khởi động mềm `--ramp 1.5` s (mặc định).

Kết quả in ra: điện áp mỗi giây, **dòng trung bình** (tính từ mAh), số lệnh ACCEPTED.
Lưu ý: FC chỉ đo dòng của ESC motor 1–4 → tổng thật ≈ ×2.

Ghi nhận: pin ~21 V lúc nghỉ → nhấc yếu từ 34%, nhấc thẳng rõ ở 46% nhưng chỉ giữ ~10 s trước khi pin chạm 3.0 V/cell.

## 5. Kiểm tra hướng gió từng motor (`direction_check.py`)

```bash
python3 direction_check.py          # Enter = quay motor 10% / 2 s; gõ d/n/k/l; s bỏ qua; q thoát
```

Kết quả: `realtime/logs/direction_check_*.csv`.

## 6. Kiểm tra chiều mômen bộ điều khiển (`torque_check.py`) — **THÁO CÁNH** hoặc chạy song song khi bay

```bash
python3 torque_check.py
```

Nghiêng tay máy lần lượt: chúi mũi, ngóc mũi, lăn phải, lăn trái, quay phải, quay trái (mũi = hướng mũi tên FC).
Mỗi dòng in `PX4 thấy: ... => ĐÚNG/SAI`. Ctrl+C để dừng. Log: `realtime/logs/torque_check_*.csv`.
Script chỉ đọc odometry, **không gửi lệnh motor**, nên chạy cùng lúc với teleop_flight để ghi tư thế khi bay.

## 7. Tay cầm Vader 4 Pro

```bash
ls /dev/input/js*                    # phải có js0
python3 joy_map.py                   # dò lại ánh xạ cần/nút -> realtime/config/joy_map.json
```

## 8. Bay S2 có điều khiển (`teleop_flight`) — giữ thăng bằng + độ cao

Chỉ chạy khi: pin đầy, máy buộc dây, USB chùng, đã đặt `COM_FAIL_ACT_T = 0` (mục 9).

Terminal A (bay):
```bash
ros2 run omni_hw teleop_flight --ros-args -p tmax:=8.0
```
Terminal B (ghi tư thế, kiểm tra không xoay/lăn):
```bash
python3 ~/Documents/Omni/realtime/bench/torque_check.py
```

Điều khiển:
- **START giữ 1 s** khi cần trái kéo hết xuống → Offboard + arm.
- Cần trái lên/xuống: lên/xuống; trái/phải: quay. Cần phải: dịch ngang. Nhả cần = giữ.
- **B = TẮT MOTOR** bất cứ lúc nào.
- Kéo cần trái xuống chạm đất → tự disarm.

Không có GPS/optical flow → không giữ được vị trí ngang tuyệt đối (máy có thể trôi chậm).
`hw_flight` (nhiệm vụ tự động) cần RC để arm và cần vị trí xy → chưa dùng trên máy thật.

## 9. Đổi tham số FC (cần MAVLink → tạm tắt DDS)

1. Dừng agent (Ctrl+C ở mục 2).
2. Tắt DDS: đổi tên `etc/extras.txt` → `etc/extras.txt.off` trên thẻ SD
   (đầu đọc thẻ: thẻ mount tại `/media/$USER/PX4SD`), cắm lại thẻ, khởi động lại FC.
3. Tham số:
   ```bash
   cd ~/Documents/Omni/realtime/params
   python3 fc_params.py backup                     # sao lưu -> params/backup/fc_<ngày>.params
   python3 gen_params.py                           # sinh omni360_hw.params từ bảng motor
   python3 fc_params.py diff  omni360_hw.params    # xem sẽ đổi gì
   python3 fc_params.py write omni360_hw.params    # ghi + đọc lại kiểm tra
   ```
4. Bật lại DDS (không cần rút thẻ, qua MAVFTP):
   ```bash
   cd ~/Documents/Omni/realtime
   python3 fc_sd/sd_tool.py put fc_sd/etc/extras.txt /fs/microsd/etc/extras.txt
   python3 fc_sd/sd_tool.py ls /fs/microsd/etc
   ```
   Khởi động lại FC (rút/cắm USB), rồi bật agent (mục 2).

## 10. File log

| File | Nội dung |
|---|---|
| `realtime/logs/direction_check_*.csv` | kết quả hướng gió |
| `realtime/logs/torque_check_*.csv` | tư thế + mômen node |
| `realtime/params/backup/` | sao lưu tham số FC |
| `PROJECT_STATE.md` | nhật ký trạng thái dự án |
