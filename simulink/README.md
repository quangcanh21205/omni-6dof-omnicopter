# Hướng A — Simulink Coder → C++ node ROS 2 (controller 6-DoF)

Mục tiêu: tách **khối Controller 6-DoF** của GĐ1 ra model Simulink thuần, sinh mã
C++ bằng Simulink Coder, rồi gọi từ một node ROS 2 C++ (chạy cùng chuỗi SITL đã
kiểm chứng ở GĐ2). Tầng allocation `B⁺` do PX4 làm — model chỉ xuất wrench
`[F_b; tau_b]`.

> **Các bước 1–3 chạy trong MATLAB** (cần Simulink + Simulink Coder/Embedded
> Coder). Bước 4 (C++ ROS 2) đã viết sẵn trong `omni_offboard_cpp/`.

## Luồng dữ liệu (khớp node Python đã kiểm chứng GĐ2)
```
/fmu/out/vehicle_odometry (NED/FRD)
  → đổi ENU/FLU → rtU.xm[13] = [p; v; q; w]
  + refgen S1/S2/S3 → rtU.{p_ref,v_ref,a_ref,q_ref,w_ref}
  → omni_ctrl.step()  → rtY.F_b[3], rtY.tau_b[3]   (ENU body, N & N·m)
  → lật FRD [x,-y,-z] → chia tmax (mp1≈30.37) → clip ±4
  → /fmu/in/vehicle_thrust_setpoint + /fmu/in/vehicle_torque_setpoint
```

## Bước 1–3 (MATLAB)
```matlab
cd ~/Documents/Omni/simulink
addpath('../PID_tune_matlab','../PID_tune_matlab/lib');
export_controller_codegen      % Bước 1+3: dựng model controller-only + sinh C++
verify_sil_equivalence         % Bước 2: so Simulink gốc vs C++ codegen (sai số ~0)
```
Kết quả: thư mục `omni_ctrl_6dof_codegen_grt_rtw/` → copy vào `generated/`.
Giao diện C++ sinh ra: `omni_ctrl_6dof_codegen.h` với `initialize()`, `step()`,
và các struct `rtU` (inputs), `rtY` (outputs). Kiểm tra tên trường thực tế rồi
cập nhật `omni_offboard_cpp/src/controller_glue.cpp` nếu lệch.

## Bước 4 (ROS 2 C++) — đã viết sẵn
```bash
cp -r ~/Documents/Omni/simulink/generated/*_rtw ~/ros2_ws/src/omni_offboard_cpp/generated   # mã Simulink Coder
cp -r ~/Documents/Omni/simulink/omni_offboard_cpp ~/ros2_ws/src/
cd ~/ros2_ws && colcon build --packages-select omni_offboard_cpp
ros2 run omni_offboard_cpp offboard_6dof_cpp --ros-args -p scenario:=3 -p tmax:=30.37
```
Chạy lại S1/S2/S3 qua `../sitl/run_scenario.sh` (đổi lệnh node sang C++) và đối
chiếu 3 tầng: **MIL (Simulink) ↔ Python (offboard_6dof) ↔ C++ (Simulink Coder)**.

## Cấu trúc
```
simulink/
├── README.md
├── export_controller_codegen.m   # Bước 1+3
├── verify_sil_equivalence.m      # Bước 2
├── generated/                    # mã C++ Simulink Coder (user copy vào đây)
└── omni_offboard_cpp/            # node ROS 2 C++ (Bước 4, viết sẵn)
    ├── package.xml  CMakeLists.txt
    ├── src/offboard_6dof_cpp.cpp
    └── src/controller_glue.{h,cpp}
```

## Ghi chú
- Gain/PID lấy đúng từ `PID_tune_matlab` (Ts=1/200 hoặc 1/400). Backward-Euler.
- Nếu chưa có Simulink Coder: `controller_glue.cpp` có sẵn một **fallback thuần
  C++** port lại cascade (tương đương `controller.py`) để node C++ chạy được
  ngay, thay cho `step()` của Simulink cho tới khi có mã codegen.
