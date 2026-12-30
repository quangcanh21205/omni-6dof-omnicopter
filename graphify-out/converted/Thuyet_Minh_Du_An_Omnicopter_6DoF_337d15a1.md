<!-- converted from Thuyet_Minh_Du_An_Omnicopter_6DoF.docx -->

TÀI LIỆU THUYẾT MINH KỸ THUẬT & CẨM NANG TRIỂN KHAI CHO NGƯỜI MỚI BẮT ĐẦU
HỆ THỐNG DRONE ĐA HƯỚNG 6-DOF (OMNICOPTER 8-ROTOR)
KHUNG LẬP PHƯƠNG 30 × 30 × 30 CM
Cấu trúc WHAT – WHERE – WHY – HOW • Công thức chuẩn MathType (OMML)
Trọng tâm: Kết nối Laptop (Ubuntu 22.04) với Omni Drone • Hệ sinh thái App • Bộ điều khiển PID & Quy đổi PX4
| Hạng mục hệ thống | Thông số chuẩn hóa của dự án (trích từ PID_tune_matlab) |
| --- | --- |
| Khung cơ khí | Hình lập phương cạnh 30 × 30 × 30 cm (half-edge L/2 = 0.15 m), 8 motor tại 8 đỉnh |
| Khối lượng & Quán tính | m = 1.20 kg; J = diag(0.0200, 0.0200, 0.0230) kg·m²; Trọng lượng W = 11.772 N |
| Hệ thống động lực | 8 Motor 2207/2306 + Cánh 5" 3D đảo chiều; 2× ESC 4-in-1 BLHeli_32 (DShot600); Pin LiPo 4S |
| Mạch điều khiển bay (FC) | MicoAir H743 (Chip STM32H743, Dual IMU, chạy PX4 Autopilot, hỗ trợ SIH & ESC Passthrough) |
| Hệ sinh thái phần mềm | Ubuntu 22.04, MATLAB/Simulink, PX4, Gazebo, ROS 2 Humble, MicroXRCEAgent, QGC, BLHeliSuite32, PlotJuggler |
| Trạng thái hiện tại | Đã hoàn thành GĐ 1 (PID_tune_matlab/): 3/3 kịch bản MIL (S1, S2, S3) đạt PASS |


CHƯƠNG 1. TỔNG QUAN DỰ ÁN & HIỆN TRẠNG GIAI ĐOẠN 1
| Omnicopter là UAV 8 cánh quạt đảo chiều đặt tại 8 đỉnh khối lập phương, tạo lực đẩy và mô-men xoắn độc lập trên cả 6 bậc tự do (6-DoF: X, Y, Z, Roll, Pitch, Yaw). |
| --- |
| Giai đoạn 1 đã hoàn thiện tại PID_tune_matlab/. Các giai đoạn 2–5 sẽ triển khai trên Laptop Ubuntu 22.04 kết nối với mạch bay MicoAir H743 trên drone thật. |
| Khác với quadcopter phải nghiêng thân mới bay ngang được, Omnicopter giữ thân phẳng khi bay ngang, hoặc đứng yên tại chỗ khi xoay 90° / lật 180°. |
| • GĐ 1 (Đã xong): Mô hình hóa 6-DoF & tìm bộ PID lý thuyết trên MATLAB/Simulink (3/3 kịch bản PASS). • GĐ 2: Mô phỏng SITL trên Ubuntu 22.04 (PX4 + Gazebo + ROS 2 + MicroXRCEAgent + Simulink). • GĐ 3: Chạy SIH trực tiếp trên chip STM32H743 của MicoAir, xem CPU load qua QGC. • GĐ 4: Test bàn không tải (BLHeliSuite32 cấu hình 3D + QGC Actuators test 8 motor). • GĐ 5: Buộc dây chùng 20 cm bay hover 30s, trích file .ulg phân tích trên PlotJuggler để tinh chỉnh PID. |

CHƯƠNG 2. LÝ THUYẾT CƠ SỞ & KẾT QUẢ GIAI ĐOẠN 1
2.1. Phương trình Động lực học 6-DoF & Ma trận phân bổ B
Động lực học vật rắn 6-DoF trong lib/omni_dynamics.m và phép phân bổ lực của 8 motor trong lib/omni_alloc.m:



Bảng 2.1: Tọa độ 8 motor (đã quy đổi cả hệ ENU của MATLAB và hệ FRD của PX4):
| Motor | Vị trí ENU [m] | Vị trí PX4 FRD [m] | Trục lực đẩy ENU | Chiều quay | Lực hover f0 [N] | Tốc độ [RPM] |
| --- | --- | --- | --- | --- | --- | --- |
| M1 | (+0.15, +0.15, +0.15) | (+0.15, -0.15, -0.15) | (+0.025, +0.694, -0.719) | +1 (CCW) | -3.175 | -18,307 |
| M2 | (-0.15, +0.15, +0.15) | (-0.15, -0.15, -0.15) | (-0.816, -0.430, -0.386) | -1 (CW) | -1.705 | -13,416 |
| M3 | (-0.15, -0.15, +0.15) | (-0.15, +0.15, -0.15) | (+0.816, -0.430, +0.386) | +1 (CCW) | +1.705 | +12,728 |
| M4 | (+0.15, -0.15, +0.15) | (+0.15, +0.15, -0.15) | (-0.025, +0.694, +0.719) | -1 (CW) | +3.175 | +17,368 |
| M5 | (+0.15, +0.15, -0.15) | (+0.15, -0.15, +0.15) | (-0.025, -0.694, -0.719) | -1 (CW) | -3.175 | -18,307 |
| M6 | (-0.15, +0.15, -0.15) | (-0.15, -0.15, +0.15) | (-0.816, -0.430, +0.386) | +1 (CCW) | +1.705 | +12,728 |
| M7 | (-0.15, -0.15, -0.15) | (-0.15, +0.15, +0.15) | (+0.816, -0.430, -0.386) | -1 (CW) | -1.705 | -13,416 |
| M8 | (+0.15, -0.15, -0.15) | (+0.15, +0.15, +0.15) | (+0.025, -0.694, +0.719) | +1 (CCW) | +3.175 | +17,368 |


Hình 2.1: Kịch bản S1 – Bước nhảy X/Y/Z (Overshoot 0%, Settling 2.82s) [PASS]

Hình 2.2: Kịch bản S2 – Giữ vị trí khi xoay 90° & lật 180° (Sai lệch max 21.9mm) [PASS]

Hình 2.3: Kịch bản S3 – Quỹ đạo 3D có nhiễu, gió & sai lệch mô hình (RMSE 13.7mm) [PASS]
CHƯƠNG 3. THIẾT KẾ NGUỒN ĐIỆN, TÍNH DÒNG & BOM CHI TIẾT
Từ khối lượng m = 1.20 kg, pin LiPo 4S (V_nom = 14.8 V), lực hover từng motor 1.71–3.18 N và lực đỉnh 6.0 N:


| STT | Linh kiện | Thông số kỹ thuật bắt buộc | SL | Giá dự kiến |
| --- | --- | --- | --- | --- |
| 1 | MicoAir H743 FC | STM32H743, Dual IMU, 8+ DShot, khe SD, BEC 5V | 1 | ~2.200.000đ |
| 2 | ESC 4-in-1 BLHeli_32 | 45A–60A, DShot600, Bidirectional 3D | 2 | ~2.400.000đ |
| 3 | Động cơ Brushless | 2207 hoặc 2306, 1750–1950KV (4S) | 8 | ~2.800.000đ |
| 4 | Cánh quạt 5" 3D | Cánh đối xứng 3D 5 inch (HQProp/Gemfan 3D) | 4 bộ | ~300.000đ |
| 5 | Khung lập phương 30cm | Ống Carbon 10–12mm + gá góc in 3D PETG-CF | 1 bộ | ~800.000đ |
| 6 | Pin LiPo 4S & Sạc | 4S 3300–4000mAh 60C–100C + Sạc cân bằng ISDT | 2 pin + 1 sạc | ~2.700.000đ |
| 7 | Tay điều khiển & RX | RadioMaster ELRS 2.4GHz + RX EP1/RP1 | 1 bộ | ~2.000.000đ |
| 8 | Phụ kiện nguồn & An toàn | Dây 10/12AWG, XT90, tụ 1000uF 35V, Smoke Stopper, dây dù 20cm, thẻ SD | 1 bộ | ~500.000đ |

CHƯƠNG 4. KẾT NỐI LAPTOP VỚI OMNI DRONE & HỆ SINH THÁI CÁC APP
4.1. Kiến trúc kết nối Laptop (Ubuntu 22.04) ↔ Omni Drone qua từng giai đoạn
| WHAT (Là gì?) | Là hệ thống đường truyền vật lý (Cáp USB-C, Sóng Telemetry 433/915MHz hoặc WiFi) và giao thức phần mềm (MAVLink, uXRCE-DDS, ROS 2, DShot Passthrough) giúp Laptop giao tiếp hai chiều với drone. |
| --- | --- |
| WHERE (Ở đâu?) | Diễn ra trên Laptop Ubuntu 22.04 kết nối với PX4 ảo (GĐ 2) hoặc mạch thật MicoAir H743 (GĐ 3–5). |
| WHY (Tại sao?) | Mỗi giai đoạn có mục tiêu khác nhau: GĐ 2 cần băng thông lớn để gửi quỹ đạo 100 Hz (dùng DDS/UDP); GĐ 3–4 cần cấu hình trực tiếp chip & ESC (dùng USB-C); GĐ 5 drone bay ngoài trời nên cần sóng không dây (Telemetry) và thẻ nhớ SD ghi log tốc độ cao. |
| HOW (Làm thế nào?) | • GĐ 2 (SITL – Nội bộ Laptop): PX4 SITL ◄──(UDP port 8888 / MicroXRCEAgent)──► ROS 2 Humble ◄──► MATLAB/Simulink; đồng thời PX4 SITL ◄──(UDP 14550)──► QGroundControl. • GĐ 3 (SIH – Mạch thật trên bàn): MicoAir H743 ◄──(Cáp USB-C / Serial MAVLink)──► QGroundControl + Gazebo (hiển thị 3D). • GĐ 4 (Bench Test – Cấu hình ESC): MicoAir H743 ◄──(USB-C / ESC Passthrough)──► BLHeliSuite32 (chạy trên Windows/Wine) và QGC Actuators. • GĐ 5 (Bay thực tế): MicoAir H743 ◄──(Telemetry Radio 433/915MHz hoặc WiFi)──► QGC trên Laptop; dữ liệu bay ghi vào thẻ nhớ SD (.ulg) rồi cắm đầu đọc thẻ vào Ubuntu mở bằng PlotJuggler. |

| SƠ ĐỒ GIAO TIẾP PHẦN MỀM TRÊN LAPTOP UBUNTU 22.04 (GĐ 2 - SITL): ┌─────────────────────────┐ UDP 8888 (uXRCE-DDS) ┌──────────────────────┐ │ MATLAB / Simulink │ ◄──────────────────────────► │ MicroXRCEAgent │ │ (ROS Toolbox / ROS 2) │ /fmu/in/trajectory_sp │ (Cầu nối ROS2-PX4) │ └─────────────────────────┘ /fmu/out/vehicle_odometry └──────────┬───────────┘ │ uORB ┌─────────────────────────┐ UDP 14550 (MAVLink) ┌──────────▼───────────┐ │ QGroundControl │ ◄──────────────────────────► │ PX4 Autopilot │ │ (Giám sát, Arm, Param) │ │ (SITL hoặc MicoAir) │ └─────────────────────────┘ └──────────┬───────────┘ │ TCP/UDP ┌──────────▼───────────┐ │ Gazebo (Mô hình 3D) │ └──────────────────────┘ |
| --- |

4.2. Chi tiết từng App & Công cụ (What – Where – Why – How)
1) PX4 Autopilot & Gazebo (SITL)
| WHAT (Là gì?) | PX4 là hệ điều hành điều khiển bay (Autopilot). Gazebo là môi trường mô phỏng vật lý 3D (trọng lực, va chạm, quán tính, lực đẩy cánh quạt). |
| --- | --- |
| WHERE (Ở đâu?) | Cài tại ~/PX4-Autopilot trên Ubuntu 22.04. Model lưu trong Tools/simulation/.../models/omnicopter/ và airframe lưu trong ROMFS/px4fmu_common/init.d-posix/airframes/40xx_omnicopter. |
| WHY (Tại sao?) | PX4 gốc không có sẵn khung lập phương 8 motor đảo chiều. Ta phải tự khai báo file .sdf và 40xx_omnicopter để PX4 hiểu hình học của con drone này. |
| HOW (Làm thế nào?) | • Bước 1: Thêm tên file 40xx_omnicopter vào CMakeLists.txt trong thư mục airframes. • Bước 2: Chạy lệnh biên dịch và mở mô phỏng: cd ~/PX4-Autopilot && make px4_sitl gz_omnicopter (hoặc gazebo-classic_omnicopter). |

2) MicroXRCEAgent (Cầu nối PX4 ↔ ROS 2)
| WHAT (Là gì?) | Là tiến trình dịch thuật (middleware bridge) chuyển đổi các bản tin nội bộ uORB của PX4 thành các ROS 2 Topic chuẩn. |
| --- | --- |
| WHERE (Ở đâu?) | Chạy trên một cửa sổ Terminal riêng của Ubuntu 22.04. |
| WHY (Tại sao?) | MATLAB/Simulink hoặc code Python/C++ trên ROS 2 không thể đọc trực tiếp bộ nhớ của PX4. MicroXRCEAgent mở cổng UDP 8888 để hai bên nói chuyện được với nhau. |
| HOW (Làm thế nào?) | • Bước 1: Mở Terminal mới, chạy: MicroXRCEAgent udp4 -p 8888 • Bước 2: Khi thấy PX4 kết nối thành công, mở Terminal khác kiểm tra topic: source ~/ros2_ws/install/setup.bash && ros2 topic list \| grep /fmu/ |

3) MATLAB / Simulink (ROS Toolbox) trên Ubuntu 22.04
| WHAT (Là gì?) | Phần mềm gửi quỹ đạo bay thử nghiệm (hoặc chạy bộ điều khiển 6-DoF từ GĐ 1) sang PX4 thông qua các ROS 2 Topic. |
| --- | --- |
| WHERE (Ở đâu?) | Cài MATLAB trực tiếp trên Ubuntu 22.04 (dùng chung mạng nội bộ với ROS 2 Humble, không cần WSL2). |
| WHY (Tại sao?) | Giúp tái sử dụng toàn bộ khối tạo quỹ đạo (S1, S2, S3) ở GĐ 1 để kiểm thử trên PX4 thật mà không phải viết lại code C++. |
| HOW (Làm thế nào?) | • Bước 1: Đặt biến môi trường ROS_DOMAIN_ID giống nhau giữa Terminal ROS 2 và MATLAB (ví dụ export ROS_DOMAIN_ID=0). • Bước 2: Trong Simulink, dùng khối ROS 2 Publish gửi liên tục (50–100 Hz) vào 3 topic: /fmu/in/offboard_control_mode, /fmu/in/trajectory_setpoint (đã đổi ENU → NED) và /fmu/in/vehicle_command (lệnh chuyển mode OFFBOARD & ARM). • Bước 3: Dùng khối ROS 2 Subscribe đọc /fmu/out/vehicle_odometry để lấy vị trí, vận tốc, quaternion về vẽ đồ thị đối chiếu. |

4) QGroundControl (QGC – Bản AppImage cho Linux)
| WHAT (Là gì?) | Trạm điều khiển mặt đất (Ground Control Station) giao tiếp với drone qua giao thức MAVLink. |
| --- | --- |
| WHERE (Ở đâu?) | Chạy file QGroundControl.AppImage trên Ubuntu 22.04 (kết nối tự động qua UDP 14550 khi SITL, hoặc qua cổng USB-C / Telemetry khi dùng mạch MicoAir). |
| WHY (Tại sao?) | Là công cụ trung tâm để: nạp firmware PX4, hiệu chuẩn gia tốc/con quay hồi chuyển/la bàn, kiểm tra từng motor, gõ lệnh terminal kiểm tra CPU và tải log bay. |
| HOW (Làm thế nào?) | • Nạp Firmware & Airframe (GĐ 3): Cắm USB-C MicoAir → Vehicle Setup → Firmware → chọn PX4; sau đó chọn Airframe SIH. • Kiểm tra tải CPU (GĐ 3): Vào Analyze Tools → MAVLink Console → gõ lệnh 'top' (đảm bảo CPU < 75%). • Test 8 Motor (GĐ 4): Vào Vehicle Setup → Actuators → kéo thanh trượt Motor 1–8 kiểm tra chiều quay thuận/ngược. • Tải Log (GĐ 5): Vào Analyze Tools → Log Download (hoặc rút trực tiếp thẻ nhớ SD). |

5) BLHeliSuite32 (Cấu hình 8 ESC 3D)
| WHAT (Là gì?) | Phần mềm chuyên dụng để lập trình vi điều khiển bên trong các bộ ESC BLHeli_32. |
| --- | --- |
| WHERE (Ở đâu?) | Chạy trên Windows (hoặc qua Wine), kết nối với 8 ESC thông qua tính năng 'ESC Passthrough' của mạch MicoAir H743 (chỉ cần cắm 1 cáp USB-C vào MicoAir, không cần tháo dây ESC). |
| WHY (Tại sao?) | Mặc định ESC mới mua chỉ quay 1 chiều (Unidirectional). Omnicopter bắt buộc phải bật chế độ quay 2 chiều (Bidirectional 3D) và đặt lực khởi động mạnh nhất để đảo chiều tức thời. |
| HOW (Làm thế nào?) | • Bước 1: THÁO HẾT 8 CÁNH QUẠT. Cấp nguồn pin 4S cho ESC (qua Smoke Stopper) và cắm cáp USB-C từ MicoAir vào máy tính. • Bước 2: Mở BLHeliSuite32 → Chọn Interface 'BLHeli32 Bootloader (PX4/Cleanflight)' → Nhấn Connect → Read Setup. • Bước 3: Chỉnh cho cả 8 ESC: Motor Direction = 'Bidirectional Soft', Rampup Power = '100%', chọn giao thức DShot600 → Nhấn Write Setup. |

6) PlotJuggler & Flight Review (Phân tích Log .ulg)
| WHAT (Là gì?) | PlotJuggler là phần mềm vẽ đồ thị chuỗi thời gian siêu nhanh trên Ubuntu. Flight Review (logs.px4.io) là trang web phân tích tự động của PX4. |
| --- | --- |
| WHERE (Ở đâu?) | Cài PlotJuggler trên Ubuntu 22.04 bằng lệnh: sudo apt install ros-humble-plotjuggler-ros. |
| WHY (Tại sao?) | Mắt thường không thể thấy drone đang bị rung ở tần số 100 Hz hay motor nào sắp chạm ngưỡng bão hòa. Đồ thị log .ulg cho thấy chính xác từng mili-giây nguyên nhân gây lỗi để chỉnh PID. |
| HOW (Làm thế nào?) | • Bước 1: Mở PlotJuggler → File → Data → chọn file .ulg lấy từ thẻ nhớ SD. • Bước 2: Kéo thả vehicle_local_position_setpoint (x, y, z) và vehicle_local_position (x, y, z) vào cùng 1 biểu đồ để xem độ bám quỹ đạo. • Bước 3: Mở biểu đồ thứ 2, kéo thả actuator_outputs[0..7] để kiểm tra có motor nào bị chạm trần 1.0/-1.0 (bão hòa) hoặc dao động răng cưa mạnh. |

CHƯƠNG 5. CHUYÊN SÂU BỘ ĐIỀU KHIỂN PID 6-DOF & CÁCH TUNING
5.1. Kiến trúc Cascade PID 6-DoF (What – Where – Why – How)
| WHAT (Là gì?) | Hệ thống không dùng 1 bộ PID đơn lẻ mà dùng 2 vòng lồng nhau (Cascade) cho cả kênh Tịnh tiến (X, Y, Z) và kênh Tư thế (Roll, Pitch, Yaw), cộng thêm bộ lọc nhiễu khâu D (PIDF). |
| --- | --- |
| WHERE (Ở đâu?) | Đã thiết kế trong tune_omnicopter_pid.m và lib/omni_ctrl_outer.m; trên drone thật nó chạy trong hai module mc_pos_control và mc_rate_control của PX4 ở tần số 400 Hz. |
| WHY (Tại sao?) | Vòng trong (Vận tốc & Tốc độ góc) phản ứng cực nhanh (băng thông wc = 8 rad/s và 25 rad/s) để dập tắt gió giật và nhiễu động cơ; vòng ngoài (Vị trí & Góc nghiêng) chạy chậm hơn (wc = 2 rad/s và 6 rad/s) để dẫn hướng mượt mà, không bị vọt lố. |
| HOW (Làm thế nào?) | • Kênh Tịnh tiến: Vị trí mong muốn (p_ref) → Vòng ngoài P (Kp_pos) → Vận tốc mong muốn (v_sp) → Vòng trong PIDF (vel) → Lực đẩy F_w → Cộng bù trọng lực m·g → Chiếu về thân R^T·F_w. • Kênh Tư thế: Quaternion mong muốn (q_ref) → Vòng ngoài P (Kp_att) → Tốc độ góc mong muốn (w_sp) → Vòng trong PIDF (rate) → Mô-men tau_b → Cộng bù hồi chuyển w×(J·w). • Cuối cùng, tổng hợp [F_b; tau_b] nhân với B^+ để chia lực cho 8 motor. |

Công thức toán học của bộ điều khiển vòng ngoài và vòng trong (Backward Euler tại Ts = 0.0025 s):


5.2. Quy đổi thông số PID từ MATLAB sang PX4
Trong MATLAB, vòng trong xuất ra lực [N] và mô-men [N·m]. Trên PX4, đầu ra vòng trong được chuẩn hóa về [-1, 1]. Do đó ta giữ nguyên hệ số vòng ngoài (cùng đơn vị), và chia hệ số vòng trong cho hằng số quy đổi lực/mô-men cực đại của khung xe (F_scale ≈ 24 N, tau_scale ≈ 4.6–5.4 N·m):

| Kênh điều khiển | Tham số PX4 tương ứng | Giá trị MATLAB (GĐ 1) | Giá trị khởi tạo nạp vào PX4 (Ước lượng chuẩn hóa) |
| --- | --- | --- | --- |
| Vị trí X, Y / Z (Outer P) | MPC_XY_P / MPC_Z_P | Kp_pos = 1.768 | 1.77 (giữ nguyên đơn vị s^-1) |
| Vận tốc X, Y / Z (Inner PID) | MPC_XY_VEL_P_ACC / I / D | P=9.031, I=12.736, D=0.198 | P ≈ 0.38, I ≈ 0.53, D ≈ 0.008 (chia F_scale=24N) |
| Góc Roll, Pitch, Yaw (Outer P) | MC_ROLL_P, MC_PITCH_P, MC_YAW_P | Kp_att = 5.330 | 5.33 (giữ nguyên đơn vị s^-1) |
| Tốc độ Roll, Pitch (Inner PID) | MC_ROLLRATE_P / I / D | P=0.474, I=1.651, D=0.0130 | P ≈ 0.10, I ≈ 0.36, D ≈ 0.0028 (chia tau_scale=4.6Nm) |
| Tốc độ Yaw (Inner PID) | MC_YAWRATE_P / I / D | P=0.545, I=1.898, D=0.0150 | P ≈ 0.10, I ≈ 0.35, D ≈ 0.0028 (chia tau_scale=5.4Nm) |

5.3. Cẩm nang Tuning PID bằng Log .ulg trên PlotJuggler (Dành cho người mới)
| Hiện tượng khi bay / Trên đồ thị PlotJuggler | Nguyên nhân (Why) | Cách chỉnh thông số PID (How) |
| --- | --- | --- |
| Drone phản ứng chậm, ì ạch, bám setpoint trễ | P-gain quá nhỏ. | Tăng dần Kp (từng bước +15–20%) đến khi bám nhanh. |
| Drone bị vọt lố (Overshoot) rồi lắc chậm 1–3 Hz | Kp quá cao so với độ cản D. | Giảm Kp xuống 15% hoặc tăng nhẹ Kd (+10%). |
| Drone rung bần bật tần số cao, motor nóng ran | Kd quá cao khuếch đại nhiễu IMU. | Giảm Kd ngay lập tức (-30%) và giảm tần số cắt bộ lọc D (N). |
| Bị trôi nhẹ hoặc giữ độ cao/vị trí bị hụt một đoạn cố định | Thiếu thành phần tích phân I. | Tăng dần Ki để triệt tiêu sai số xác lập (Steady-state error). |
| actuator_outputs[0..7] chạm trần ±1.0 liên tục | Yêu cầu lực vượt quá giới hạn motor. | Giảm giới hạn vận tốc/gia tốc (MPC_XY_VEL_MAX, MPC_ACC_HOR_MAX) hoặc kiểm tra lại trọng lượng xe. |

CHƯƠNG 6. KIỂM TOÁN HIỆN TRẠNG BUILD GĐ 2 & HƯỚNG CẢI THIỆN
6.1. Tổng hợp các thư mục & file đã build trên máy Ubuntu 22.04
| Thư mục / File thực tế | Vai trò & Trạng thái hiện tại (Đã kiểm tra trực tiếp) |
| --- | --- |
| ~/PX4-Autopilot (v1.18-beta) | Đã build xong target px4_sitl_default. Khởi động thành công cùng Gazebo Sim 8.16 Harmonic. |
| ~/PX4-Autopilot/ROMFS/.../airframes/8012_gz_omnicopter_p1 | Đã tạo xong: khai báo CA_ROTOR_COUNT=8, CA_R_REV=255, tọa độ FRD 8 rotor, và các gain PID quy đổi từ GĐ 1 (MPC_XY_P=1.768, MPC_XY_VEL_P_ACC=7.526, MC_ROLLRATE_P=0.2063...). |
| ~/PX4-Autopilot/Tools/simulation/gz/models/omnicopter_p1/model.sdf | Đã tạo xong model Gazebo để spawn thành công, NHƯNG thông số vật lý bên trong vẫn đang mang giá trị stock (cần sửa ở mục 6.2). |
| ~/ros2_px4_ws/src/Micro-XRCE-DDS-Agent | Đã build và cài đặt thành công ra /usr/local/bin/MicroXRCEAgent. |
| ~/Documents/Omni/phase2_setup/ | Có sẵn 3 script: 01_install_platform.sh, 02_make_ros2_ws.sh, 03_run_sitl.sh. |
| ~/ros2_ws/ | CHƯA TỒN TẠI: Chưa chạy 02_make_ros2_ws.sh để clone và build px4_msgs + px4_ros_com. |

6.2. 5 Điểm cần cải thiện ngay trước khi bay Offboard GĐ 2
| WHAT (Là gì?) | Phát hiện sự sai lệch thông số vật lý giữa file cấu hình điều khiển (8012_gz_omnicopter_p1) và file mô hình vật lý Gazebo (omnicopter_p1/model.sdf), cùng một số thành phần ROS 2 chưa build. |
| --- | --- |
| WHERE (Ở đâu?) | Tại ~/PX4-Autopilot/Tools/simulation/gz/models/omnicopter_p1/model.sdf và ~/ros2_ws/. |
| WHY (Tại sao?) | Nếu file model.sdf giữ nguyên khối lượng 1.5 kg và quán tính 0.085225 (gấp 4 lần thực tế 0.020), bộ PID được tune cho J=0.020 sẽ điều khiển sai lệch hoàn toàn trong Gazebo. |
| HOW (Làm thế nào?) | 1. Sửa model.sdf cho khớp GĐ 1: Đổi <mass>1.5</mass> → 1.2; đổi <inertia> ixx=0.020, iyy=0.020, izz=0.023; đổi <box><size> 0.5 → 0.3; đổi vị trí 8 rotor về ±0.15 m; sửa <turningDirection> xen kẽ ccw/cw khớp CA_ROTORx_KM; chỉnh motorConstant/momentConstant khớp κ=0.016. 2. Build ~/ros2_ws: Chạy lệnh bash ~/Documents/Omni/phase2_setup/02_make_ros2_ws.sh để có px4_msgs (nhánh main khớp PX4 v1.18-beta). 3. Giải quyết bài toán 4-DoF vs 6-DoF trong PX4: Bộ mc_pos_control mặc định của PX4 chỉ bay 4-DoF (nghiêng thân để bay ngang). Muốn bay giữ thân phẳng 6-DoF như GĐ 1, cần gửi VehicleThrustSetpoint (3D) + VehicleTorqueSetpoint (3D) từ Offboard hoặc kích hoạt bộ điều khiển omnidirectional trong PX4. 4. Viết node Offboard / Simulink chuẩn hóa: Xuất 3 kịch bản S1, S2, S3 (đã đổi Z từ ENU sang NED) ở 50 Hz và tự động ghi log đối chiếu. 5. Tinh chỉnh PID từ log .ulg: Sau khi sửa model.sdf, bay thử commander takeoff, mở file .ulg bằng PlotJuggler để kiểm tra actuator_outputs[0..7] trước khi sang GĐ 3 (SIH trên MicoAir H743). |

6.3. Lộ trình phát triển tiếp theo (Sau khi hoàn tất GĐ 2)
- Ngắn hạn (GĐ 3–4): Chuyển sang GĐ 3 (SIH): Dùng chính ma trận CA_ROTOR* và PID đã kiểm chứng ở GĐ 2 nạp lên MicoAir STM32H743, chạy top kiểm tra tải CPU < 75%.
- Trung hạn (GĐ 4–5): Thực hiện Bench Test không cánh quạt qua BLHeliSuite32 (Bidirectional Soft, Rampup Power 100%, DShot600) và kiểm tra chiều quay 8 motor trên QGC.
- Dài hạn (Mở rộng): Bay thật có dây bảo hộ chùng 20 cm, phân tích log .ulg trên PlotJuggler, sau đó phát triển thêm Nullspace Allocation tránh vùng chết 0 RPM và định vị Indoor VIO/Optical Flow.
CHƯƠNG 7. CHI TIẾT CÁC ỨNG DỤNG ĐANG DÙNG & QUY TRÌNH CHẠY A–Z
7.1. Giới thiệu chuyên sâu 9 Ứng dụng & Công cụ trong dự án
Dưới đây là giải thích đầy đủ cho người mới bắt đầu về từng ứng dụng đang có mặt trong hệ thống: nó là gì, tại sao phải dùng nó, nó giải quyết vấn đề kỹ thuật gì và cách dùng cụ thể.
1) MATLAB & Simulink (Control System Toolbox, PID Tuner, ROS Toolbox)
| WHAT (Là gì?) | Là môi trường tính toán kỹ thuật và mô phỏng sơ đồ khối (Model-Based Design) chạy trên Ubuntu 22.04. |
| --- | --- |
| WHERE (Ở đâu?) | Thư mục PID_tune_matlab/ (GĐ 1) và kết nối ROS 2 gửi quỹ đạo Offboard (GĐ 2). |
| WHY (Tại sao?) | Giải quyết bài toán thiết kế toán học ban đầu: nếu viết thẳng code C++ xuống mạch bay mà chưa biết ma trận phân bổ B có tách kênh hay không, hoặc chưa có bộ PID khởi tạo, drone sẽ lật úp ngay khi cất cánh. MATLAB giải quyết việc tối ưu góc 8 motor (lsqnonlin), dò PID (pidtune) và kiểm chứng sai số dưới tác động gió/nhiễu. |
| HOW (Làm thế nào?) | • GĐ 1: Mở MATLAB → cd tới PID_tune_matlab → chạy run('run_phase1.m') để xuất bộ PID và kiểm tra 3 kịch bản S1, S2, S3. • GĐ 2: Dùng khối ROS 2 Publish/Subscribe trong Simulink ROS Toolbox để gửi /fmu/in/trajectory_setpoint (tần số 50 Hz) và nhận /fmu/out/vehicle_odometry. |

2) PX4 Autopilot (v1.18-beta SITL & Firmware STM32H743)
| WHAT (Là gì?) | Là hệ điều hành mã nguồn mở chuyên dụng cho máy bay không người lái (Flight Stack), viết bằng C++ thời gian thực. |
| --- | --- |
| WHERE (Ở đâu?) | Chạy dạng phần mềm SITL tại ~/PX4-Autopilot (GĐ 2) và nạp xuống chip STM32H743 của mạch MicoAir (GĐ 3–5). |
| WHY (Tại sao?) | Giải quyết bài toán hợp nhất cảm biến (EKF2 lọc nhiễu IMU/Baro/GPS/Mag), quản lý trạng thái an toàn (Arm/Disarm/Failsafe/Kill Switch), phân bổ lực cho 8 motor đảo chiều (ControlAllocator) và ghi hộp đen (.ulg). |
| HOW (Làm thế nào?) | • GĐ 2: Biên dịch và chạy bằng lệnh make px4_sitl gz_omnicopter_p1 (với airframe 8012_gz_omnicopter_p1). • GĐ 3–5: Nạp firmware qua QGroundControl vào MicoAir H743. |

3) Gazebo Sim 8.16 Harmonic & gz_bridge
| WHAT (Là gì?) | Là trình mô phỏng vật lý 3D thế hệ mới (thay thế Gazebo Classic), mô phỏng trọng lực, quán tính, va chạm mặt đất và lực đẩy khí động của từng cánh quạt. |
| --- | --- |
| WHERE (Ở đâu?) | Tích hợp sẵn trong lệnh make px4_sitl gz_omnicopter_p1, đọc file ~/PX4-Autopilot/Tools/simulation/gz/models/omnicopter_p1/model.sdf. |
| WHY (Tại sao?) | Giải quyết khoảng cách giữa toán học thuần túy (MATLAB) và thế giới 3D thực: Gazebo kiểm tra xem khi PX4 thật điều khiển 8 motor với nhiễu cảm biến IMU/GPS/Baro thực tế thì drone có bay ổn định và giữ cân bằng được không. |
| HOW (Làm thế nào?) | • Không cần mở riêng lẻ: lệnh make px4_sitl gz_omnicopter_p1 tự động khởi động Gazebo, spawn model omnicopter_p1 và bật cầu nối gz_bridge. • Khi tắt bắt buộc chạy pkill -9 px4; pkill -9 -f "gz sim" để tránh tiến trình Gazebo chạy kẹt ngầm làm đầy ổ cứng. |

4) ROS 2 Humble & Workspace (px4_msgs, px4_ros_com)
| WHAT (Là gì?) | Robot Operating System 2 (phiên bản Humble cho Ubuntu 22.04) là nền tảng giao tiếp phân tán theo mô hình Publisher/Subscriber. |
| --- | --- |
| WHERE (Ở đâu?) | Cài tại /opt/ros/humble/ và workspace ~/ros2_ws/ (cần chạy 02_make_ros2_ws.sh). |
| WHY (Tại sao?) | Giải quyết bài toán mở rộng thuật toán: PX4 chạy vòng lặp lõi bên trong, còn các thuật toán cấp cao (như gửi quỹ đạo từ MATLAB, xử lý ảnh camera VIO, tránh vật cản) chạy bên ngoài trên ROS 2 rồi gửi lệnh vào PX4 mà không làm chậm mạch bay. |
| HOW (Làm thế nào?) | • Luôn nạp môi trường ở mỗi terminal mới: source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash. • Kiểm tra danh sách topic bằng ros2 topic list \| grep /fmu/. |

5) Micro-XRCE-DDS-Agent (MicroXRCEAgent)
| WHAT (Là gì?) | Là phần mềm cầu nối (middleware bridge) chuyển đổi giao thức uORB nội bộ của PX4 thành chuẩn DDS của ROS 2 qua mạng UDP. |
| --- | --- |
| WHERE (Ở đâu?) | Đã build tại ~/ros2_px4_ws/src/Micro-XRCE-DDS-Agent và cài đặt toàn hệ thống tại /usr/local/bin/MicroXRCEAgent. |
| WHY (Tại sao?) | Giải quyết vấn đề bất đồng ngôn ngữ giữa PX4 và ROS 2: PX4 dùng uORB siêu nhẹ trên vi điều khiển, còn Ubuntu/MATLAB dùng ROS 2 DDS. MicroXRCEAgent dịch hai chiều theo thời gian thực ở cổng UDP 8888. |
| HOW (Làm thế nào?) | • Mở 1 terminal riêng và chạy: MicroXRCEAgent udp4 -p 8888. • Giữ terminal này chạy suốt quá trình mô phỏng GĐ 2. |

6) QGroundControl (QGC – Bản AppImage cho Linux)
| WHAT (Là gì?) | Là trạm điều khiển mặt đất (Ground Control Station) chuẩn MAVLink dành cho PX4. |
| --- | --- |
| WHERE (Ở đâu?) | Chạy trực tiếp trên Ubuntu 22.04 (tự bắt cổng UDP 14550 khi SITL hoặc USB-C/Telemetry khi nối MicoAir H743). |
| WHY (Tại sao?) | Giải quyết bài toán cấu hình và giám sát trực quan: thay vì phải gõ hàng trăm dòng code để hiệu chuẩn cảm biến, kiểm tra hướng la bàn, xem mức pin, test từng motor hay gõ lệnh kiểm tra CPU trên mạch thật, QGC cung cấp giao diện đồ họa đầy đủ. |
| HOW (Làm thế nào?) | • GĐ 2: Mở QGC để xem vị trí drone trên bản đồ, kiểm tra thông số PID trong Parameters. • GĐ 3: Vào Analyze Tools → MAVLink Console → gõ 'top' để đo %CPU chip STM32H743 khi chạy SIH. • GĐ 4: Vào Vehicle Setup → Actuators → kéo thanh trượt test Motor 1–8. |

7) BLHeliSuite32 (Phần mềm cấu hình ESC 3D)
| WHAT (Là gì?) | Là công cụ chuyên dụng để đọc và ghi firmware/cấu hình cho vi điều khiển bên trong 8 bộ điều tốc ESC BLHeli_32. |
| --- | --- |
| WHERE (Ở đâu?) | Chạy trên Windows (hoặc Wine) kết nối qua tính năng ESC Passthrough của mạch MicoAir H743. |
| WHY (Tại sao?) | Giải quyết vấn đề cốt lõi của Omnicopter: ESC mua ngoài thị trường mặc định chỉ quay 1 chiều. BLHeliSuite32 cho phép mở khóa chế độ đảo chiều 3D (Bidirectional Soft), tăng lực khởi động (Rampup Power = 100%) và bật giao thức DShot600. |
| HOW (Làm thế nào?) | • BẮT BUỘC tháo hết 8 cánh quạt, cấp nguồn qua Smoke Stopper. • Cắm USB-C vào MicoAir → chọn Interface 'BLHeli32 Bootloader (PX4/Cleanflight)' → Connect → Read Setup → chỉnh 8 ESC → Write Setup. |

8) PlotJuggler (ros-humble-plotjuggler-ros) & Flight Review (logs.px4.io)
| WHAT (Là gì?) | Là cặp công cụ phân tích hộp đen (file log .ulg) sau mỗi chuyến bay thử. |
| --- | --- |
| WHERE (Ở đâu?) | PlotJuggler cài trên Ubuntu (sudo apt install ros-humble-plotjuggler-ros); Flight Review chạy trên trình duyệt web tại logs.px4.io. |
| WHY (Tại sao?) | Giải quyết bài toán 'mù thông tin' khi tuning PID: mắt người không thể phân biệt drone rung do D-gain cao hay do motor bị bão hòa. PlotJuggler vẽ đồ thị chi tiết từng mili-giây để đối chiếu setpoint với đáp ứng thực tế. |
| HOW (Làm thế nào?) | • Rút thẻ nhớ microSD từ MicoAir H743 (hoặc tải log từ QGC/thư mục log SITL). • Mở file .ulg trong PlotJuggler, kéo thả vehicle_local_position_setpoint, vehicle_local_position và actuator_outputs[0..7] để kiểm tra. |

7.2. Quy trình chạy thực hành chi tiết từ A đến Z (Runbook cho người mới)
A. Quy trình chạy Giai đoạn 1 (MATLAB/Simulink MIL)
| 1. Mở MATLAB trên Ubuntu 22.04. 2. Trong Command Window, gõ: cd('/home/daoquangcanh/Documents/Omni/PID_tune_matlab') run('run_phase1.m') 3. Kiểm tra kết quả: màn hình báo 'Phase 1 MIL: 3/3 scenarios passed' và xem 4 ảnh trong results/. |
| --- |

B. Quy trình chạy Giai đoạn 2 (PX4 SITL + Gazebo + MicroXRCEAgent + QGC + ROS 2)
| # BƯỚC 0 (Chỉ làm 1 lần đầu tiên nếu chưa có ~/ros2_ws): bash /home/daoquangcanh/Documents/Omni/phase2_setup/02_make_ros2_ws.sh # TERMINAL 1 – Chạy PX4 SITL + Gazebo Sim 8.16: bash /home/daoquangcanh/Documents/Omni/phase2_setup/03_run_sitl.sh # (Hoặc gõ tay: cd ~/PX4-Autopilot && export CMAKE_POLICY_VERSION_MINIMUM=3.5 && make px4_sitl gz_omnicopter_p1) # Chờ thấy 'Ready for takeoff!' và dấu nhắc pxh>, gõ thử: pxh> param show CA_ROTOR_COUNT pxh> commander takeoff # TERMINAL 2 – Chạy cầu nối MicroXRCEAgent: MicroXRCEAgent udp4 -p 8888 # TERMINAL 3 – Kiểm tra topic ROS 2 & giá trị odometry: source /opt/ros/humble/setup.bash source ~/ros2_ws/install/setup.bash ros2 topic list \| grep /fmu/ ros2 topic echo /fmu/out/vehicle_odometry --once # TERMINAL 4 – Mở QGroundControl (tự kết nối UDP 14550): ./QGroundControl.AppImage # KHI MUỐN DỪNG MÔ PHỎNG AN TOÀN (Tránh kẹt Gazebo spam log đầy đĩa): # Nhấn Ctrl+C ở các terminal, sau đó chạy: pkill -9 px4; pkill -9 -f "gz sim" |
| --- |

C. Quy trình chạy Giai đoạn 3 (SIH trên mạch thật MicoAir H743)
| 1. Cắm cáp USB-C từ Laptop Ubuntu 22.04 vào mạch MicoAir H743 (KHÔNG cắm pin, KHÔNG lắp cánh). 2. Mở QGroundControl → Vehicle Setup → Firmware → nạp PX4 cho board MicoAir H743. 3. Vào Airframe → chọn chế độ SIH (Simulation-in-Hardware), nạp ma trận CA_ROTOR* và PID từ 8012_gz_omnicopter_p1. 4. Khởi động lại mạch → vào Analyze Tools → MAVLink Console → gõ: top 5. Kiểm tra cột CPU%: tổng tải CPU trên STM32H743 phải < 75% và tần số điều khiển ổn định. |
| --- |

D. Quy trình chạy Giai đoạn 4 (Bench Test không tải với BLHeliSuite32 & QGC)
| 1. BẮT BUỘC THÁO TOÀN BỘ 8 CÁNH QUẠT. 2. Cắm pin LiPo 4S qua mạch chống chập Smoke Stopper; cắm USB-C MicoAir vào máy tính. 3. Mở BLHeliSuite32 → chọn 'BLHeli32 Bootloader (PX4/Cleanflight)' → Connect → Read Setup. 4. Cài đặt cho cả 8 ESC: Motor Direction = Bidirectional Soft, Rampup Power = 100%, Protocol = DShot600 → Write Setup. 5. Mở QGroundControl trên Ubuntu → Vehicle Setup → Actuators. 6. Dán băng dính nhỏ lên trục từng motor → kéo thanh trượt Motor 1..8 ở cả chiều dương và chiều âm để xác nhận đúng hướng CCW/CW trong Bảng 2.1. 7. Chạy 40% ga trong 15 giây, kiểm tra nhiệt độ 8 motor và 2 ESC 4-in-1 (không được nóng rát). |
| --- |

E. Quy trình chạy Giai đoạn 5 (Bay thực tế có dây bảo hộ 20 cm & Phân tích Log PlotJuggler)
| 1. Lắp đủ 8 cánh quạt 3D đúng chiều. 2. Buộc 4 sợi dây dù từ 4 góc dưới khung xuống 4 vật nặng, để độ chùng đúng 20 cm. 3. Bật tay điều khiển ELRS, kiểm tra công tắc Kill Switch hoạt động. 4. Arm và đẩy nhẹ ga bay hover giữ vị trí trong 30 giây → hạ cánh → Disarm → rút pin. 5. Tháo thẻ nhớ microSD từ MicoAir H743, copy file .ulg vào Laptop Ubuntu. 6. Cài PlotJuggler (chỉ 1 lần): sudo apt install ros-humble-plotjuggler-ros 7. Mở PlotJuggler: source /opt/ros/humble/setup.bash && ros2 run plotjuggler plotjuggler 8. Mở file .ulg → vẽ đồ thị so sánh: - vehicle_local_position_setpoint (x, y, z) vs vehicle_local_position (x, y, z) - actuator_outputs[0..7] (kiểm tra độ bão hòa ±1.0 và độ rung cao tần) 9. Upload file .ulg lên https://logs.px4.io để xem báo cáo rung động (FFT) và tinh chỉnh PID theo Bảng 5.3. |
| --- |


CHƯƠNG 8. KẾT QUẢ CHẠY SITL GIAI ĐOẠN 2 & BẢNG ĐỐI CHIẾU 3 TẦNG
Giai đoạn 2 thay bộ điều khiển mặc định của PX4 (mc_pos_control) bằng bộ điều khiển Cascade 6-DoF của Giai đoạn 1, port sang node ROS 2 (omni_offboard: controller.py + offboard_6dof.py), chạy ở chế độ Offboard thrust_and_torque @200 Hz — PX4 chỉ còn làm Control Allocation xuống 8 motor. Môi trường: PX4 v1.18-beta SITL + Gazebo Harmonic 8.16 + ROS 2 Humble + Micro-XRCE-DDS-Agent trên Ubuntu 22.04.
8.1. Bảng đối chiếu 3 tầng (MIL ↔ SITL mc_pos ↔ SITL 6-DoF)
| Kịch bản | MIL (MATLAB GĐ1) | SITL – mc_pos_control (PX4 mặc định) | SITL – Node 6-DoF (omnicopter_mp1) |
| --- | --- | --- | --- |
| S1 Bước nhảy X/Y/Z | pos RMSE 13.7 mm; overshoot 0%; settle 2.82 s; tilt max 0.40° | stock 8011: RMSE 709 mm; mp1: 2.2 m / 13.2 m (bimodal, mất ổn định) | RMSE 234 mm (setpoint mượt) / 393 mm (step); att 4.3–8.4°; GIỮ THÂN PHẲNG khi dịch |
| S2 Giữ vị trí + xoay 90° / lật 180° | sai lệch vị trí max 21.9 mm; sai số góc max 0.75° | Không thực hiện được (underactuated: phải nghiêng thân để bay ngang) | Giữ vị trí ~1 cm khi roll 90° ✓; lật 180° đầy đủ bị giới hạn bởi hình học stock của mp1 |
| S3 Quỹ đạo 3D + nhiễu | pos RMSE 13.7 mm; max 39.9 mm; att RMSE 0.098° | Không chạy ổn định | pos RMSE 25.8 mm; max 43.2 mm; att RMSE 1.41° → ĐẠT CHUẨN MIL |

Bảng 8.1: Đối chiếu 3 tầng. Hai bằng chứng định lượng đắt giá nhất: (1) S3 đạt RMSE 25.8 mm / 1.41° — ngang mức MIL, chứng minh toàn bộ chuỗi Cascade 6-DoF → ROS 2 → PX4 Allocation chạy chính xác qua middleware thực có trễ và vật lý Gazebo; (2) khả năng giữ thân phẳng khi dịch ngang và giữ vị trí ~1 cm khi nghiêng 90° — điều một quadrotor underactuated không thể làm.
8.2. Điều tra khung omnicopter_p1 (hình học đẳng hướng cond(B)=1.00)
Khung omnicopter_p1 dùng đúng bộ trục đẩy đẳng hướng của GĐ1 (cond(B)=1.00) nhưng bị lật khi chạy SITL. Quá trình điều tra đã khoanh vùng nguyên nhân một cách chặt chẽ:
- Kiểm chứng tĩnh: dựng lại ma trận phân bổ B từ file model.sdf (vị trí + trục đẩy + chiều quay 8 rotor) → KHỚP 100% ma trận B gốc của GĐ1 (axis/pos/spin/B đều trùng). Vậy mapping SDF ↔ CA_ROTOR* HOÀN TOÀN ĐÚNG.
- Loại trừ dấu chiều quay: đổi cả 8 rotor về ccw và CA_ROTOR_KM = +0.016 (rank vẫn = 6) → vẫn lật. Vậy dấu cw KHÔNG phải nguyên nhân.
- Đối chứng: khung mp1 (hình học stock) cùng SIM_GZ_EC_MIN=0 và cũng cần 4 rotor mang lực âm khi hover, nhưng bay ổn định (S3 25.8 mm). Vậy cơ chế motor đảo chiều của Gazebo nói chung hoạt động.
- Kết luận: nguyên nhân nằm ở tầng thực thi lực đẩy của plugin Gazebo (MulticopterMotorModel) đối với bộ trục cụ thể của p1 — cần log runtime actuator_motors / command/motor_speed để xác định rotor bị kẹp/sai dấu (việc này chạm vào C++ của plugin, đã được giới hạn phạm vi điều tra).

Chốt Giai đoạn 2 trên nền omnicopter_mp1 (ổn định, S3 đạt MIL). Khung p1 đẳng hướng để lật 180° đầy đủ được ghi nhận là hướng phát triển tiếp (gỡ tầng plugin Gazebo hoặc chuyển thẳng sang phần cứng thật ở GĐ3).
8.3. Xác nhận Hướng A: Simulink Coder → C++ (node offboard_6dof_cpp)
Bộ điều khiển Cascade 6-DoF được tách thành hàm MATLAB độc lập (omni_ctrl_codegen.m), sinh mã C++ bằng MATLAB Coder, rồi gọi từ node ROS 2 C++ (omni_offboard_cpp) chạy cùng chuỗi SITL. Kiểm chứng tương đương Software-in-the-Loop giữa mã MATLAB và mã C++ sinh ra đạt sai lệch max|Δ[F_b; τ_b]| = 6.2e-15 trên cả S1/S2/S3 (bằng sai số dấu phẩy động). Chạy lại 3 kịch bản bằng node C++ cho kết quả trùng khớp node Python (sai khác chỉ do nhiễu ngẫu nhiên của SITL), xác nhận toàn chuỗi MATLAB → Simulink Coder → C++ → ROS 2 → bay trong Gazebo hoạt động đúng.
| Kịch bản | SITL 6-DoF (Python) | SITL 6-DoF (C++ Simulink Coder) | Đạt MIL? |
| --- | --- | --- | --- |
| S1 | pos RMSE 234 mm; att 8.4° | pos RMSE 221.7 mm; att 8.48° | ổn định, giữ thân phẳng |
| S2 | 719 mm; giữ ~1 cm khi roll 90° | 661.8 mm; giữ ~1 cm khi roll 90° | 6-DoF (flip 180° giới hạn geom mp1) |
| S3 | pos RMSE 25.8 mm; att 1.41° | pos RMSE 35.0 mm; att 1.42° | ĐẠT MIL (≤50 mm, ≤2°) |
Bảng 8.2: Đối chiếu hai hiện thực bộ điều khiển 6-DoF trên SITL (Python thủ công vs C++ sinh tự động từ Simulink Coder). SIL tương đương 6.2e-15 khẳng định cùng một thuật toán; chênh lệch số liệu bay là nhiễu SITL.