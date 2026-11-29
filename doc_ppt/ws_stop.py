# -*- coding: utf-8 -*-
"""走网页同一条 WS 通道验急停"""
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


def send(obj):
    d = json.dumps(obj).encode()
    h = bytearray([0x81])
    if len(d) < 126:
        h.append(0x80 | len(d))
    else:
        h.append(0x80 | 126)
        h += struct.pack(">H", len(d))
    m = os.urandom(4)
    h += m
    s.sendall(bytes(h) + bytes(c ^ m[i % 4] for i, c in enumerate(d)))


def recv(sec=1.5):
    s.settimeout(0.3)
    end, buf, out = time.time() + sec, b"", []
    while time.time() < end:
        try:
            buf += s.recv(8192)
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
            out.append(buf[off:off + ln].decode(errors="replace"))
            buf = buf[off + ln:]
    return out


print("-> 全站起")
send({"t": "all90"})
time.sleep(1.0)
print("-> 停止")
send({"t": "stop"})
msgs = recv(2.0)
for m in msgs[:6]:
    print("   ", m)
print("[%s] 收到 stop 的 ack" % ("PASS" if any('"stop"' in m for m in msgs) else "FAIL"))
s.close()
