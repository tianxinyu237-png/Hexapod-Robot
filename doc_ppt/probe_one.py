# -*- coding: utf-8 -*-
"""单舵机直连探针：自己发包、自己看回显，判断是不是复位循环"""
import sys
import time

import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM17"
SERVO = int(sys.argv[2]) if len(sys.argv) > 2 else 3
ANGLE = int(sys.argv[3]) if len(sys.argv) > 3 else 100

DBG_ALL_90, DBG_SET_ONE, DBG_EXIT, DBG_PING = 0x01, 0x02, 0x03, 0x04


def dbg_pack(cmd, servo=0, angle=0):
    b = bytearray(8)
    b[0], b[1], b[2] = ord('H'), ord('X'), 0x02
    b[3], b[4], b[5], b[6] = cmd & 0xFF, servo & 0xFF, angle & 0xFF, 0
    chk = 0
    for i in range(7):
        chk ^= b[i]
    b[7] = chk
    return bytes(b)


ser = serial.Serial(PORT, 115200, timeout=0.2)
print(f"[open] {PORT} 115200")

# 先听 1.5 秒基线，看有没有 boot 横幅在刷
t0 = time.time()
base = b""
while time.time() - t0 < 1.5:
    base += ser.read(4096)
print(f"[baseline] 1.5s 收到 {len(base)} 字节，boot 横幅 {base.count(b'hexapod')} 次")

ser.reset_input_buffer()
print(f"[send] SET_ONE servo={SERVO} angle={ANGLE}")
ser.write(dbg_pack(DBG_SET_ONE, SERVO, ANGLE))
ser.flush()

t0 = time.time()
raw = b""
while time.time() - t0 < 4.0:
    raw += ser.read(4096)

print(f"[recv] 4.0s 共 {len(raw)} 字节")
print(f"[!!] boot 横幅出现 {raw.count(b'hexapod')} 次  <- >0 就是 MCU 复位了")
txt = raw.decode(errors="replace")
lines = [ln.rstrip() for ln in txt.replace("\r", "").split("\n") if ln.strip()]
for ln in lines[:25]:
    print("   ", ln)
if len(lines) > 25:
    print(f"    ... 还有 {len(lines) - 25} 行")

# 测新固件才有的 PING（0x04）：老固件会走 default，无任何回显
ser.reset_input_buffer()
ser.write(dbg_pack(DBG_PING))
ser.flush()
time.sleep(1.0)
pong = ser.read(4096).decode(errors="replace").replace("\r", "").strip().split("\n")
print(f"[ping] 0x04 之后 1s 回显 {len([x for x in pong if x.strip()])} 行")
for ln in [x for x in pong if x.strip()][:5]:
    print("   ", ln)

ser.close()
print("[done]")
