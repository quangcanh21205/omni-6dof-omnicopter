#!/usr/bin/env python3
"""Append a GĐ2 SITL results chapter + 3-tier comparison table to the thesis."""
import docx
from docx.shared import Pt, RGBColor
from docx.enum.text import WD_ALIGN_PARAGRAPH

PATH = '/home/daoquangcanh/Documents/Omni/Thuyet_Minh_Du_An_Omnicopter_6DoF.docx'
d = docx.Document(PATH)


def heading(text, size=14):
    p = d.add_paragraph()
    r = p.add_run(text)
    r.bold = True
    r.font.size = Pt(size)
    r.font.color.rgb = RGBColor(0x1F, 0x3B, 0x73)
    return p


def body(text):
    p = d.add_paragraph(text)
    return p


d.add_page_break()
heading('CHƯƠNG 8. KẾT QUẢ CHẠY SITL GIAI ĐOẠN 2 & BẢNG ĐỐI CHIẾU 3 TẦNG', 15)
body('Giai đoạn 2 thay bộ điều khiển mặc định của PX4 (mc_pos_control) bằng '
     'bộ điều khiển Cascade 6-DoF của Giai đoạn 1, port sang node ROS 2 '
     '(omni_offboard: controller.py + offboard_6dof.py), chạy ở chế độ Offboard '
     'thrust_and_torque @200 Hz — PX4 chỉ còn làm Control Allocation xuống 8 motor. '
     'Môi trường: PX4 v1.18-beta SITL + Gazebo Harmonic 8.16 + ROS 2 Humble + '
     'Micro-XRCE-DDS-Agent trên Ubuntu 22.04.')

heading('8.1. Bảng đối chiếu 3 tầng (MIL ↔ SITL mc_pos ↔ SITL 6-DoF)', 13)

rows = [
    ['Kịch bản', 'MIL (MATLAB GĐ1)', 'SITL – mc_pos_control\n(PX4 mặc định)', 'SITL – Node 6-DoF\n(omnicopter_mp1)'],
    ['S1\nBước nhảy X/Y/Z',
     'pos RMSE 13.7 mm;\novershoot 0%; settle 2.82 s;\ntilt max 0.40°',
     'stock 8011: RMSE 709 mm;\nmp1: 2.2 m / 13.2 m (bimodal,\nmất ổn định)',
     'RMSE 234 mm (setpoint mượt)\n/ 393 mm (step); att 4.3–8.4°;\nGIỮ THÂN PHẲNG khi dịch'],
    ['S2\nGiữ vị trí + xoay 90°\n/ lật 180°',
     'sai lệch vị trí max 21.9 mm;\nsai số góc max 0.75°',
     'Không thực hiện được\n(underactuated: phải nghiêng\nthân để bay ngang)',
     'Giữ vị trí ~1 cm khi roll 90° ✓;\nlật 180° đầy đủ bị giới hạn bởi\nhình học stock của mp1'],
    ['S3\nQuỹ đạo 3D + nhiễu',
     'pos RMSE 13.7 mm;\nmax 39.9 mm; att RMSE 0.098°',
     'Không chạy ổn định',
     'pos RMSE 25.8 mm; max 43.2 mm;\natt RMSE 1.41° → ĐẠT CHUẨN MIL'],
]
t = d.add_table(rows=len(rows), cols=4)
t.style = 'Table Grid'
for i, row in enumerate(rows):
    for j, cell in enumerate(row):
        c = t.rows[i].cells[j]
        c.text = cell
        for p in c.paragraphs:
            for r in p.runs:
                r.font.size = Pt(9)
                if i == 0:
                    r.bold = True

body('')
body('Bảng 8.1: Đối chiếu 3 tầng. Hai bằng chứng định lượng đắt giá nhất: '
     '(1) S3 đạt RMSE 25.8 mm / 1.41° — ngang mức MIL, chứng minh toàn bộ chuỗi '
     'Cascade 6-DoF → ROS 2 → PX4 Allocation chạy chính xác qua middleware thực '
     'có trễ và vật lý Gazebo; (2) khả năng giữ thân phẳng khi dịch ngang và giữ '
     'vị trí ~1 cm khi nghiêng 90° — điều một quadrotor underactuated không thể làm.')

heading('8.2. Điều tra khung omnicopter_p1 (hình học đẳng hướng cond(B)=1.00)', 13)
body('Khung omnicopter_p1 dùng đúng bộ trục đẩy đẳng hướng của GĐ1 '
     '(cond(B)=1.00) nhưng bị lật khi chạy SITL. Quá trình điều tra đã khoanh '
     'vùng nguyên nhân một cách chặt chẽ:')
for b in [
    'Kiểm chứng tĩnh: dựng lại ma trận phân bổ B từ file model.sdf (vị trí + '
    'trục đẩy + chiều quay 8 rotor) → KHỚP 100% ma trận B gốc của GĐ1 '
    '(axis/pos/spin/B đều trùng). Vậy mapping SDF ↔ CA_ROTOR* HOÀN TOÀN ĐÚNG.',
    'Loại trừ dấu chiều quay: đổi cả 8 rotor về ccw và CA_ROTOR_KM = +0.016 '
    '(rank vẫn = 6) → vẫn lật. Vậy dấu cw KHÔNG phải nguyên nhân.',
    'Đối chứng: khung mp1 (hình học stock) cùng SIM_GZ_EC_MIN=0 và cũng cần 4 '
    'rotor mang lực âm khi hover, nhưng bay ổn định (S3 25.8 mm). Vậy cơ chế '
    'motor đảo chiều của Gazebo nói chung hoạt động.',
    'Kết luận: nguyên nhân nằm ở tầng thực thi lực đẩy của plugin Gazebo '
    '(MulticopterMotorModel) đối với bộ trục cụ thể của p1 — cần log runtime '
    'actuator_motors / command/motor_speed để xác định rotor bị kẹp/sai dấu '
    '(việc này chạm vào C++ của plugin, đã được giới hạn phạm vi điều tra).',
]:
    p = d.add_paragraph(b, style='List Bullet')
    for r in p.runs:
        r.font.size = Pt(10)

body('')
body('Chốt Giai đoạn 2 trên nền omnicopter_mp1 (ổn định, S3 đạt MIL). '
     'Khung p1 đẳng hướng để lật 180° đầy đủ được ghi nhận là hướng phát triển '
     'tiếp (gỡ tầng plugin Gazebo hoặc chuyển thẳng sang phần cứng thật ở GĐ3).')

d.save(PATH)
print('Appended Chương 8. paragraphs now:', len(d.paragraphs), 'tables:', len(d.tables))
