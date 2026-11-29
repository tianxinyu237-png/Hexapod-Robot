# -*- coding: utf-8 -*-
"""被动监听：只看 bridge 有没有把串口数据推回网页（不发任何控制指令）"""
import base64
import json
import os
import socket
import struct
import time

s = socket.create_connection(("127.0.0.1", 8765), timeout=3)
key = base64.b64encode(os.urandom(16)).decode()
s.sendall(
    f"GET / HTTP/1.1\r\nHost: 127.0.0.1:8765\r\nUpgrade: websocket\r\n"
    f"Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\n"
    f"Sec-WebSocket-Version: 13\r\n\r\n".encode()
)
b = b""
while b"\r\n\r\n" not in b:
    b += s.recv(4096)

s.settimeout(0.3)
buf, msgs = b"", []
end = time.time() + 2.5
while time.time() < end:
    try:
        buf += s.recv(16384)
    except socket.timeout:
        continue
    while len(buf) >= 2:
        ln = buf[1] & 0x7F
        off = 2
        if ln == 126:
            if len(buf) < 4:
                break
            ln = struct.unpack(">H", buf[2:4])[0]
            off = 4
        if len(buf) < off + ln:
            break
        msgs.append(buf[off:off + ln].decode(errors="replace"))
        buf = buf[off + ln:]

ser = [m for m in msgs if '"serial"' in m]
print(f"2.5 秒收到 {len(msgs)} 条消息，其中串口转发 {len(ser)} 条")
for m in ser[:3]:
    print("   ", m[:150])
print("[%s] 串口数据已推到网页" % ("PASS" if ser else "FAIL"))
s.close()
