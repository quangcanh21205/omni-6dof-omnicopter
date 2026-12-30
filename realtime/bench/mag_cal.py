#!/usr/bin/env python3
"""Compass (magnetometer) calibration over MAVLink on USB /dev/ttyACM0.
Needs MAVLink on USB (extras.txt NOT active) and QGC closed. Motors never spin.
Run in a real terminal:  python3 realtime/bench/mag_cal.py
Ctrl+C cancels the calibration on the FC."""
import os, re, struct, sys, time
from pymavlink import mavutil

DEV = os.environ.get('FC_DEV', '/dev/ttyACM0')
CMD_CAL = mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION

SIDE = {'up': 'ĐỂ PHẲNG, mặt trên hướng lên (như khi bay)',
        'down': 'LẬT NGỬA, mặt trên úp xuống đất',
        'front': 'DỰNG ĐỨNG, mũi (phía trước) chúc xuống đất',
        'back': 'DỰNG ĐỨNG, đuôi (phía sau) chúc xuống đất',
        'left': 'NGHIÊNG, cạnh trái úp xuống đất',
        'right': 'NGHIÊNG, cạnh phải úp xuống đất'}


def vn(text):
    t = text.lower()
    if 'pending' in t:
        left = [s for s in SIDE if s in t]
        return 'Còn các mặt: ' + ', '.join(left)
    m = re.search(r'(\w+) orientation detected', t)
    if m:
        return f'Đã nhận mặt "{m.group(1)}". XOAY CHẬM quanh trục thẳng đứng (360°, vài vòng) đến khi báo xong.'
    m = re.search(r'(\w+) side done', t)
    if m:
        return f'XONG mặt "{m.group(1)}". Chuyển sang mặt khác và giữ yên.'
    m = re.search(r'(\w+) side already completed', t)
    if m:
        return f'Mặt "{m.group(1)}" đã làm rồi, chuyển sang mặt khác.'
    if 'hold vehicle still' in t:
        return 'Giữ máy ĐỨNG YÊN ở một mặt mới.'
    if 'rotate' in t:
        return 'Xoay chậm quanh trục thẳng đứng.'
    m = re.search(r'progress <(\d+)>', t)
    if m:
        return f'Tiến độ {m.group(1)}%'
    if 'calibration done' in t:
        return 'HIỆU CHỈNH XONG.'
    if 'failed' in t:
        return 'THẤT BẠI.'
    return ''


def param(m, name):
    m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
    r = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=2)
    while r is not None and r.param_id != name:
        r = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=2)
    if r is None:
        return None
    if r.param_type in (1, 2, 3, 4, 5, 6):
        return struct.unpack('<i', struct.pack('<f', r.param_value))[0]
    return r.param_value


def main():
    m = mavutil.mavlink_connection(DEV, baud=115200, source_system=255, source_component=190)
    hb = m.wait_heartbeat(timeout=10)
    if hb is None:
        sys.exit(f'Không có MAVLink trên {DEV} (extras.txt đang bật DDS, hoặc QGC chiếm cổng?)')
    if hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
        sys.exit('Máy đang ARM: từ chối.')
    print(__doc__)
    print('Chuẩn bị: THÁO DÂY BUỘC, cầm máy cách laptop / nguồn / sắt thép ít nhất 1 m.')
    input('Nhấn Enter để bắt đầu...')
    m.mav.command_long_send(m.target_system, m.target_component, CMD_CAL, 0, 0, 1, 0, 0, 0, 0, 0)
    print('Mặt cần làm:')
    for k, v in SIDE.items():
        print(f'  {k:6s} = {v}')
    print()
    result, last = None, ''
    try:
        t0 = time.time()
        while time.time() - t0 < 300:
            x = m.recv_match(type=['STATUSTEXT', 'COMMAND_ACK'], blocking=True, timeout=1)
            if x is None:
                continue
            if x.get_type() == 'COMMAND_ACK':
                if x.command == CMD_CAL and x.result not in (0, 5):
                    print('FC từ chối lệnh hiệu chỉnh, result =', x.result)
                    result = False
                    break
                continue
            text = x.text
            if not text.startswith('[cal]') or text == last:
                continue
            last = text
            line = vn(text)
            if line.startswith('Tiến độ'):
                print('\r  ' + line + '   ', end='', flush=True)
                continue
            print(f'\n{text}' + (f'\n  >>> {line}' if line else ''), flush=True)
            if 'calibration done' in text:
                result = True
                break
            if 'calibration failed' in text or 'calibration cancelled' in text:
                result = False
                break
    except KeyboardInterrupt:
        m.mav.command_long_send(m.target_system, m.target_component, CMD_CAL, 0, 0, 0, 0, 0, 0, 0, 0)
        print('\nĐã gửi lệnh huỷ hiệu chỉnh.')
        result = False
    print()
    if result:
        time.sleep(1)
        for i in range(4):
            dev = param(m, f'CAL_MAG{i}_ID')
            if not dev:
                continue
            rot = param(m, f'CAL_MAG{i}_ROT')
            off = [param(m, f'CAL_MAG{i}_{a}OFF') for a in 'XYZ']
            pri = param(m, f'CAL_MAG{i}_PRIO')
            print(f'MAG{i}: id={dev} rot={rot} prio={pri} offset=' + ', '.join(f'{v:+.3f}' for v in off))
        print('Xong. Reboot FC trước khi bay.')
    elif result is None:
        print('Hết thời gian chờ (5 phút).')


if __name__ == '__main__':
    main()
