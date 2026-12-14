#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
六足遥控协议 v1 —— PC 端与 ESP32 端共用这份定义
=================================================
UDP 包 16 字节，小端序，50Hz。

  偏移  字段      类型     说明
  ----  --------  ------   --------------------------------------------
   0    magic     2B       b'HX'  固定标识，用来丢掉乱包
   2    version   1B       0x01
   3    seq       1B       0-255 循环，丢包/乱序检测
   4    flags     1B       bit0=STOP 急停  bit1=GAIT 换步态  bit2=HOME 回中  bit3=STAND 站立撑起
   5    vx        2B int16 前后平移  -32767(退) ~ +32767(进)
   7    vy        2B int16 左右横移  -32767(左) ~ +32767(右)
   9    omega     2B int16 原地转向  -32767(逆时针) ~ +32767(顺时针)
  11    body      2B int16 身体高度  -32767(低) ~ +32767(高)
  13    speed     1B       0-255  速度系数
  14    gait      1B       0=三角步态 1=波纹步态
  15    checksum  1B       前面 15 字节按字节异或

ESP32 端必须实现的保命逻辑：
  连续 500ms 没收到新包（或 magic/checksum 不对）→ 立刻回站姿、速度归零。
  绝不允许"保持上一个速度继续走"。
"""
import struct

MAGIC = b"HX"
VERSION = 1
FMT = "<2sBBBhhhhBB"
BODY_SIZE = struct.calcsize(FMT)   # 15 字节（含 magic，不含校验）
PKT_SIZE = BODY_SIZE + 1           # 16 字节（含 1 字节校验）

# flags 位
F_STOP = 0x01     # 急停：立刻回站姿
F_GAIT = 0x02     # 换步态
F_HOME = 0x04     # 高度回中
F_STAND = 0x08    # ★ X 键：停止迈步，六腿归位撑起身体（STAND 站姿）

GAIT_TRIPOD = 0
GAIT_RIPPLE = 1


def _xor(b: bytes) -> int:
    x = 0
    for v in b:
        x ^= v
    return x & 0xFF


def pack(seq, vx=0, vy=0, omega=0, body=0, speed=0, gait=0, flags=0) -> bytes:
    """打包。所有摇杆量 -32767..32767"""
    clamp = lambda v, lo=-32767, hi=32767: max(lo, min(hi, int(v)))
    b = struct.pack(FMT, MAGIC, VERSION, seq & 0xFF, flags & 0xFF,
                    clamp(vx), clamp(vy), clamp(omega), clamp(body),
                    max(0, min(255, int(speed))), max(0, min(255, int(gait))))
    assert len(b) == BODY_SIZE
    return b + bytes([_xor(b)])


def unpack(data: bytes):
    """解包。返回 dict 或 None（长度/标识/校验失败）"""
    if len(data) != PKT_SIZE:
        return None
    body, chk = data[:-1], data[-1]
    if _xor(body) != chk:
        return None
    (magic, ver, seq, flags, vx, vy, omega, body_h, speed, gait) = \
        struct.unpack(FMT, body)
    if magic != MAGIC or ver != VERSION:
        return None
    return dict(seq=seq, flags=flags, vx=vx, vy=vy, omega=omega,
                body=body_h, speed=speed, gait=gait,
                stop=bool(flags & F_STOP),
                gait_switch=bool(flags & F_GAIT),
                home=bool(flags & F_HOME),
                stand=bool(flags & F_STAND))


if __name__ == "__main__":
    print(f"包长 {PKT_SIZE} 字节")
    p = pack(seq=7, vx=12000, vy=-3000, omega=8000, body=1500, speed=200, gait=0)
    print("打包:", p.hex(" "))
    print("解包:", unpack(p))
    bad = bytearray(p); bad[5] ^= 0xFF
    print("坏包被拒:", unpack(bytes(bad)) is None)
    print("缺包被拒:", unpack(p[:-1]) is None)
