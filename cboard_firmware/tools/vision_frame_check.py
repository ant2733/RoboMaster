#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""C 板 <-> 视觉 43/29 字节帧检查工具。

用法:
    python vision_frame_check.py COM15                # 只读，打印 C 板上报
    python vision_frame_check.py /dev/gimbal
    python vision_frame_check.py COM15 --sweep        # 同时发 29 字节指令，yaw 慢扫
    python vision_frame_check.py --selftest           # 不需要硬件，验证解析逻辑

注意:
  * 串口同一时刻只能被一个程序打开。跑 --sweep 前先关掉视觉程序。
  * --sweep 会真的驱动云台，先把弹卸了、手离开机构。
  * USB CDC 的波特率随便填，虚拟串口不看这个值。
"""

import argparse
import math
import struct
import sys
import time

# ---------------------------------------------------------------------------
# CRC16：CRC-16/MCRF4XX，初值 0xFFFF，反射多项式 0x8408
# 和固件 unicomm.c、视觉 tools/crc.cpp 用的是同一张表
# ---------------------------------------------------------------------------
def _build_crc_table():
    table = []
    for i in range(256):
        crc = 0
        c = i
        for _ in range(8):
            if (crc ^ c) & 1:
                crc = (crc >> 1) ^ 0x8408
            else:
                crc >>= 1
            c >>= 1
        table.append(crc & 0xFFFF)
    return table


CRC_TABLE = _build_crc_table()


def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc = ((crc >> 8) ^ CRC_TABLE[(crc ^ b) & 0xFF]) & 0xFFFF
    return crc


# ---------------------------------------------------------------------------
# 帧长
# ---------------------------------------------------------------------------
TX_SIZE = 43   # 板 -> 视觉
RX_SIZE = 29   # 视觉 -> 板


def decode_tx(frame):
    """解析 43 字节上报帧，CRC 不对返回 None。"""
    mode, q0, q1, q2, q3, yaw, yaw_vel, pitch, pitch_vel, bullet_speed, count, crc = \
        struct.unpack('<B9fHH', frame[2:])
    if crc16(frame[:41]) != crc:
        return None
    return {
        'mode': mode,
        'q': (q0, q1, q2, q3),
        'yaw': yaw,
        'yaw_vel': yaw_vel,
        'pitch': pitch,
        'pitch_vel': pitch_vel,
        'bullet_speed': bullet_speed,
        'bullet_count': count,
    }


def parse_stream(buf):
    """从字节缓冲里尽量多地取出合法帧，返回 (frames, crc_errors)。"""
    frames = []
    errors = 0
    while True:
        i = buf.find(b'SP')
        if i < 0:
            # 留住最后一个字节，防止 'S' 被截断在上一批
            if len(buf) > 1:
                del buf[:-1]
            return frames, errors
        del buf[:i]
        if len(buf) < TX_SIZE:
            return frames, errors
        frame = bytes(buf[:TX_SIZE])
        data = decode_tx(frame)
        if data is not None:
            frames.append(data)
            del buf[:TX_SIZE]
        else:
            # 假帧头或者丢字节，丢 1 字节重新找
            errors += 1
            del buf[:1]


def build_command(mode, yaw, yaw_vel=0.0, yaw_acc=0.0, pitch=0.0, pitch_vel=0.0, pitch_acc=0.0):
    """组 29 字节下行帧。"""
    body = struct.pack('<2sB6f', b'SP', mode,
                       yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc)
    return body + struct.pack('<H', crc16(body))


# ---------------------------------------------------------------------------
# 自检：不需要串口
# ---------------------------------------------------------------------------
def selftest():
    # 1) 正常帧
    body = struct.pack('<2sB9fH', b'SP', 1,
                       1.0, 0.0, 0.0, 0.0,      # q
                       1.5, 0.25, -0.3, 0.05,   # yaw, yaw_vel, pitch, pitch_vel
                       22.0,                    # bullet speed
                       7)                       # bullet count
    frame = body + struct.pack('<H', crc16(body))
    assert len(frame) == TX_SIZE, len(frame)
    d = decode_tx(frame)
    assert d is not None
    assert abs(d['yaw'] - 1.5) < 1e-6 and abs(d['pitch'] + 0.3) < 1e-6
    assert d['bullet_count'] == 7 and abs(d['bullet_speed'] - 22.0) < 1e-6

    # 2) 带垃圾前缀和坏 CRC 的流
    bad = bytearray(frame)
    bad[10] ^= 0xFF
    stream = bytearray(b'\xab\xcd' + frame + bytes(bad) + frame)
    frames, errors = parse_stream(stream)
    assert len(frames) == 2, len(frames)
    assert errors >= 1, errors

    # 3) 下行帧长度和 CRC
    cmd = build_command(1, 0.3, 0.1, 0.0, -0.2, 0.0, 0.0)
    assert len(cmd) == RX_SIZE, len(cmd)
    assert struct.unpack('<H', cmd[27:29])[0] == crc16(cmd[:27])

    print('selftest OK: 43B 解析 / 重同步 / 29B 组帧全部通过')


# ---------------------------------------------------------------------------
# 主循环
# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description='C 板视觉帧检查')
    ap.add_argument('port', nargs='?', help='COM15 或 /dev/gimbal')
    ap.add_argument('--sweep', action='store_true', help='发 29 字节指令，yaw 慢扫 ±0.3 rad')
    ap.add_argument('--pitch', action='store_true', help='配合 --sweep，pitch 也扫 ±0.2 rad')
    ap.add_argument('--freq', type=float, default=0.1, help='扫掠频率 Hz，默认 0.1')
    ap.add_argument('--amplitude', type=float, default=0.3, help='yaw 幅值 rad，默认 0.3')
    ap.add_argument('--selftest', action='store_true', help='不连硬件，跑解析自检')
    args = ap.parse_args()

    if args.selftest:
        selftest()
        return 0

    if not args.port:
        ap.error('需要串口名，例如 COM15 或 /dev/gimbal')

    try:
        import serial
    except ImportError:
        print('缺少 pyserial:  python -m pip install pyserial')
        return 1

    try:
        ser = serial.Serial(args.port, 115200, timeout=0.005)
    except Exception as exc:  # noqa: BLE001
        print(f'打开 {args.port} 失败: {exc}')
        return 1

    print(f'已打开 {args.port}，Ctrl+C 退出')
    if args.sweep:
        print('!! 扫掠模式：会真的驱动云台，确认已拆弹、手离开机构')

    buf = bytearray()
    frames = 0
    errors = 0
    t0 = time.time()
    last_report = 0.0
    last = None
    next_send = 0.0

    try:
        while True:
            now = time.time()
            chunk = ser.read(256)
            if chunk:
                buf.extend(chunk)
                got, err = parse_stream(buf)
                frames += len(got)
                errors += err
                if got:
                    last = got[-1]

            if args.sweep and now >= next_send:
                t = now - t0
                w = 2.0 * math.pi * args.freq
                yaw = args.amplitude * math.sin(w * t)
                yaw_vel = args.amplitude * w * math.cos(w * t)
                pitch = 0.2 * math.sin(w * t) if args.pitch else 0.0
                ser.write(build_command(1, yaw, yaw_vel, 0.0, pitch, 0.0, 0.0))
                next_send = now + 0.01  # 100 Hz

            if last is not None and now - last_report >= 0.25:
                last_report = now
                fps = frames / max(now - t0, 1e-6)
                q = last['q']
                deg = math.degrees
                print(
                    'mode={m:d} q=({q0:+.3f},{q1:+.3f},{q2:+.3f},{q3:+.3f}) '
                    'yaw={yawdeg:+7.2f}deg pitch={pitchdeg:+7.2f}deg bs={bs:.1f} '
                    'cnt={cnt:d} fps={fps:.1f} crcerr={err:d}'.format(
                        m=last['mode'], q0=q[0], q1=q[1], q2=q[2], q3=q[3],
                        yawdeg=deg(last['yaw']), pitchdeg=deg(last['pitch']),
                        bs=last['bullet_speed'], cnt=last['bullet_count'],
                        fps=fps, err=errors))
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()

    if frames == 0:
        print('一帧都没收到：检查固件是否烧了、USB 线是否连的是 C 板虚拟串口')
    return 0


if __name__ == '__main__':
    sys.exit(main())
