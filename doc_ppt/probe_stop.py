# -*- coding: utf-8 -*-
"""急停验证：全站起跑到一半按停 -> 应立刻 HALT；随后单舵机命令应能恢复"""
import time

import serial

ALL_90, SET_ONE, EXIT, PING, STOP = 0x01, 0x02, 0x03, 0x04, 0x05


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
buf = bytearray()
t0 = time.time()


def drain(sec):
    end = time.time() + sec
    while time.time() < end:
        buf.extend(s.read(4096))


def lines():
    txt = bytes(buf).decode(errors="replace").replace("\r", "")
    return [x for x in txt.split("\n") if x.strip() and "cyc=" not in x]


s.reset_input_buffer()
buf.clear()

print("-> 全站起 (ALL_90)")
s.write(pack(ALL_90))
drain(1.2)

print("-> 停止 (STOP)  [全站起本应跑 3.5 秒]")
s.write(pack(STOP))
t_stop = time.time() - t0
drain(1.0)

print(f"\n注意：按停发生在第 {t_stop:.1f} 秒，全站起全程要 3.5 秒")
print("串口序列：")
for ln in lines()[-8:]:
    print("   ", ln)

halted = any("HALT" in x for x in lines())
print("\n[%s] 收到 HALT 回显" % ("PASS" if halted else "FAIL"))

# 急停期间应该纹丝不动：再等 3 秒，不应出现任何新的 dbg 指令行
buf.clear()
drain(3.0)
extra = [x for x in lines() if x.startswith("dbg")]
print(f"[{'PASS' if not extra else 'FAIL'}] 急停后 3 秒内无新指令行（实际 {len(extra)} 条）")

# 点单舵机 -> 恢复
buf.clear()
print("\n-> 单舵机 servo=5 deg=120（应解除急停并执行）")
s.write(pack(SET_ONE, 5, 120))
drain(1.5)
rec = [x for x in lines() if x.startswith("dbg")]
for ln in rec[:3]:
    print("   ", ln)
print(f"[{'PASS' if any('ONE' in x for x in rec) else 'FAIL'}] 已恢复响应")

s.close()
