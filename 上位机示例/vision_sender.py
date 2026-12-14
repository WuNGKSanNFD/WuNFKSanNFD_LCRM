#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Sentry-MDK-27 视觉链路 · 上位机发送示例

帧格式（modules/protocol.c）:
    ┌──────┬────────────┬──────┬──────┬────────┬─────────┬────────┐
    │ SOF  │  data_len  │ seq  │ CRC8 │ cmd_id │  data   │ CRC16  │
    │ 1 B  │   2 B (LE) │ 1 B  │ 1 B  │ 2 B LE │ ≤30 B   │ 2 B LE │
    └──────┴────────────┴──────┴──────┴────────┴─────────┴────────┘
     └──────── CRC8 只覆盖前 4 字节 ────────┘
                                             └── CRC16 覆盖除末 2 字节外全部 ──┘

上位机 -> 本板: data_len = 20，5 个 float32（小端）
    forward, turn, rotate, yaw, pitch
本板 -> 上位机: data_len = 12，3 个 float32（小端）
    yaw, pitch, free_data        （cmd_id 位置放的是 底盘/云台/发射 状态位）

串口: USART1，默认 115200（改成 961200 时这里同步改）

依赖: pip install pyserial
"""

import struct
import sys
import time
import threading

# ---------------------------------------------------------------- CRC

def _crc8_table():
    """对应 modules/crc.c 的 CRC8_TAB：反射多项式 0x8C(0x31)，初值 0xFF。"""
    table = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = (c >> 1) ^ 0x8C if (c & 1) else (c >> 1)
        table.append(c)
    return table


def _crc16_table():
    """对应 modules/crc.c 的 wCRC_Table：反射多项式 0x8408(0x1021)，初值 0xFFFF。"""
    table = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = (c >> 1) ^ 0x8408 if (c & 1) else (c >> 1)
        table.append(c)
    return table


CRC8_TAB = _crc8_table()
CRC16_TAB = _crc16_table()


def crc8(data: bytes) -> int:
    crc = 0xFF
    for b in data:
        crc = CRC8_TAB[crc ^ b]
    return crc


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc = (crc >> 8) ^ CRC16_TAB[(crc ^ b) & 0xFF]
    return crc


# ---------------------------------------------------------------- 打包 / 解包

SOF_VISION = 0x11
MAX_DATA_LEN = 30


def build_frame(ssof: int, cmd_id: int, payload: bytes, seq: int = 0) -> bytes:
    """按协议打包一帧。payload 长度即 data_len。"""
    if len(payload) > MAX_DATA_LEN:
        raise ValueError("payload 超过 %d 字节" % MAX_DATA_LEN)

    head = struct.pack('<BHB', ssof, len(payload), seq)   # SOF + data_len(LE) + seq
    frame = bytearray(head)
    frame.append(crc8(head))                              # CRC8 覆盖前 4 字节
    frame += struct.pack('<H', cmd_id & 0xFFFF)           # cmd_id 小端
    frame += payload
    frame += struct.pack('<H', crc16(bytes(frame)))       # CRC16 覆盖除末 2 字节外全部
    return bytes(frame)


def parse_frame(buf: bytes):
    """返回 (sof, cmd_id, seq, payload)；校验失败返回 None。"""
    if len(buf) < 9:
        return None
    if crc8(buf[0:4]) != buf[4]:
        return None

    data_len = struct.unpack('<H', buf[1:3])[0]
    if data_len > MAX_DATA_LEN:
        return None
    total = 9 + data_len
    if len(buf) < total:
        return None

    frame = buf[:total]
    if crc16(frame[:-2]) != struct.unpack('<H', frame[-2:])[0]:
        return None

    cmd_id = struct.unpack('<H', frame[5:7])[0]
    return frame[0], cmd_id, frame[3], frame[7:7 + data_len]


# ---------------------------------------------------------------- 业务层

# modules/vision.h 的 vision_cmd_e
VISION_CMD_OFF              = 0x0000
VISION_CHASSIS_NO_FOLLOWING = 0x0001
VISION_CHASSIS_FOLLOWING    = 0x0002
VISION_GIMBAL_ENABLE        = 0x0010
VISION_GIMBAL_SMALL_TOP     = 0x0020
VISION_SHOOT_FRICTION_ON    = 0x0100
VISION_SHOOT_FIRE           = 0x0200
VISION_SHOOT_FIRE_SINGLE    = 0x0300
VISION_GIMBAL_UP            = 0x1000


def build_cmd(cmd_id: int, forward: float = 0.0, turn: float = 0.0,
              rotate: float = 0.0, yaw: float = 0.0, pitch: float = 0.0) -> bytes:
    """上位机 -> 本板：5 个 float32 小端"""
    payload = struct.pack('<5f', forward, turn, rotate, yaw, pitch)
    return build_frame(SOF_VISION, cmd_id, payload)


def parse_feedback(payload: bytes):
    """本板 -> 上位机：yaw, pitch, free_data"""
    if len(payload) < 12:
        return None
    return struct.unpack('<3f', payload[:12])


# ---------------------------------------------------------------- 串口

def run(port: str, baud: int = 115200, cmd_id: int = 0x0011, rate_hz: float = 50.0):
    import serial  # pyserial

    ser = serial.Serial(port, baud, bytesize=8, parity='N', stopbits=1, timeout=0)
    stop = threading.Event()

    def reader():
        """收：本板 4 ms 一帧，21 字节；带简单 SOF 重同步"""
        buf = bytearray()
        while not stop.is_set():
            chunk = ser.read(64)
            if chunk:
                buf += chunk
            while len(buf) >= 9:
                if buf[0] != SOF_VISION:
                    buf.pop(0)
                    continue
                data_len = struct.unpack('<H', bytes(buf[1:3]))[0]
                if data_len > MAX_DATA_LEN:
                    buf.pop(0)
                    continue
                total = 9 + data_len
                if len(buf) < total:
                    break
                res = parse_frame(bytes(buf[:total]))
                if res is None:
                    buf.pop(0)
                    continue
                _, status, _, payload = res
                fb = parse_feedback(payload)
                if fb:
                    print("status=0x%04X  yaw=%8.3f  pitch=%8.3f  free=%.1f"
                          % (status, fb[0], fb[1], fb[2]))
                del buf[:total]
            time.sleep(0.001)

    th = threading.Thread(target=reader, daemon=True)
    th.start()

    period = 1.0 / rate_hz
    try:
        while True:
            t0 = time.time()
            # 云台使能 + 底盘跟随，目标 yaw/pitch 按正弦给一点动作
            frame = build_cmd(cmd_id,
                              forward=0.0, turn=0.0, rotate=0.0,
                              yaw=30.0 * __import__('math').sin(t0 * 0.5),
                              pitch=10.0 * __import__('math').sin(t0 * 0.8))
            ser.write(frame)
            time.sleep(max(0.0, period - (time.time() - t0)))
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        th.join(timeout=1.0)
        ser.close()


# ---------------------------------------------------------------- 自检

def _selftest():
    # 与本板实际发出的帧逐字节对齐（全 0 数据）
    f = build_frame(SOF_VISION, 0x0000, b'\x00' * 12)
    expect = bytes([0x11, 0x0C, 0x00, 0x00, 0xE7, 0x00, 0x00]
                   + [0x00] * 12 + [0xB4, 0x74])
    assert f == expect, "帧不一致:\n got %s\n exp %s" % (f.hex(' '), expect.hex(' '))

    res = parse_frame(f)
    assert res is not None and res[1] == 0 and res[3] == b'\x00' * 12

    # 上位机 -> 本板 29 字节
    cmd = VISION_GIMBAL_ENABLE | VISION_CHASSIS_FOLLOWING      # 0x0012
    c = build_cmd(cmd, forward=1.5, turn=-0.5, rotate=2.0, yaw=90.0, pitch=-15.0)
    assert len(c) == 29, len(c)
    r = parse_frame(c)
    assert r is not None and r[1] == cmd
    assert struct.unpack('<5f', r[3]) == (1.5, -0.5, 2.0, 90.0, -15.0)

    # 坏校验必须被拒
    bad = bytearray(c)
    bad[-1] ^= 0xFF
    assert parse_frame(bytes(bad)) is None

    print("selftest OK")
    print("  MCU -> PC  21B:", f.hex(' '))
    print("  PC  -> MCU 29B:", c.hex(' '))


if __name__ == '__main__':
    if len(sys.argv) >= 2 and sys.argv[1] == 'selftest':
        _selftest()
    else:
        argv_port = sys.argv[1] if len(sys.argv) >= 2 else 'COM3'
        argv_baud = int(sys.argv[2]) if len(sys.argv) >= 3 else 115200
        run(argv_port, argv_baud)
