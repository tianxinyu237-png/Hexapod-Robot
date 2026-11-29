# -*- coding: utf-8 -*-
"""验证超时：发一包单舵机后静默 40 秒，看固件还在不在调试模式"""
import time

import serial

DBG_SET_ONE, DBG_PING = 0x02, 0x04


def pack(cmd, servo=0, angle=0):
    b = bytearray(8)
    b[0], b[1], b[2] = ord('H'), ord('X'), 0x02
    b[3], b[4], b[5], b[6] = cmd & 0xFF, servo & 0xFF, angle & 0xFF, 0
    chk = 0
    for i in range(7):
        chk ^= b[i]
    b[7] = chk
    return bytes(b)


s = serial.Serial("COM17", 115200, timeout=0.2)


def sample(sec=2.0):
    s.reset_input_buffer()
    buf = b""
    t = time.time()
    while time.time() - t < sec:
        buf += s.read(4096)
    txt = buf.decode(errors="replace").replace("\r", "")
    lines = [x for x in txt.split("\n") if x.strip()]
    dbg = sum(1 for x in lines if "dbg " in x)
    cyc = sum(1 for x in lines if "cyc=" in x)
    return dbg, cyc, lines[:2]


s.reset_input_buffer()
s.write(pack(DBG_SET_ONE, 3, 100))
s.flush()
time.sleep(0.4)

d, c, ex = sample(2.0)
print(f"[t=0.4s] dbg 行={d}  cyc 行={c}   样本: {ex[:1]}")

print("[等 40 秒，期间一个字节都不发] ...")
time.sleep(40.0)

d, c, ex = sample(2.0)
print(f"[t=42s ] dbg 行={d}  cyc 行={c}   样本: {ex[:1]}")
if d > c:
    print("[PASS] 40 秒过去仍在调试模式 -> 新固件生效，其他腿不会被步态拽走")
else:
    print("[FAIL] 已退回步态主循环 -> 还是旧固件（30 秒超时）")

# 再验 PING 续命：只发心跳，8 秒后应仍在调试模式
for _ in range(2):
    s.write(pack(DBG_PING))
    s.flush()
    time.sleep(4.0)
d, c, ex = sample(2.0)
print(f"[ping ] dbg 行={d}  cyc 行={c}   ->", "PING 生效" if d > c else "PING 无响应")
s.close()
