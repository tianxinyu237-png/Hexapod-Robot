# -*- coding: utf-8 -*-
"""从网页走的同一条路：发单舵机命令，看 bridge 回的 state"""
import base64
import json
import os
import socket
import struct
import time

HOST, PORT = "127.0.0.1", 8765


def ws_connect():
    s = socket.create_connection((HOST, PORT), timeout=3)
    key = base64.b64encode(os.urandom(16)).decode()
    s.sendall(
        f"GET / HTTP/1.1\r\nHost: {HOST}:{PORT}\r\nUpgrade: websocket\r\n"
        f"Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\n"
        f"Sec-WebSocket-Version: 13\r\n\r\n".encode()
    )
    buf = b""
    while b"\r\n\r\n" not in buf:
        buf += s.recv(4096)
    return s


def send_text(s, obj):
    data = json.dumps(obj).encode()
    hdr = bytearray([0x81])
    ln = len(data)
    if ln < 126:
        hdr.append(0x80 | ln)
    else:
        hdr.append(0x80 | 126)
        hdr += struct.pack(">H", ln)
    mask = os.urandom(4)
    hdr += mask
    s.sendall(bytes(hdr) + bytes(b ^ mask[i % 4] for i, b in enumerate(data)))


def read_msgs(s, seconds=2.5):
    s.settimeout(0.3)
    end, buf, out = time.time() + seconds, b"", []
    while time.time() < end:
        try:
            buf += s.recv(8192)
        except socket.timeout:
            continue
        while len(buf) >= 2:
            b1 = buf[1] & 0x7F
            off = 2
            if b1 == 126:
                if len(buf) < 4:
                    break
                b1 = struct.unpack(">H", buf[2:4])[0]
                off = 4
            if len(buf) < off + b1:
                break
            payload, buf = buf[off:off + b1], buf[off + b1:]
            out.append(payload.decode(errors="replace"))
    return out


s = ws_connect()
print("已连接 8765")
print("hello:", read_msgs(s, 1.0)[:1])

for deg in (110, 125):
    send_text(s, {"t": "servo", "id": 3, "deg": deg})
    print(f"-> servo id=3 deg={deg}")
    time.sleep(0.8)

msgs = read_msgs(s, 2.5)
seen = {}
for m in msgs:
    seen[m] = seen.get(m, 0) + 1
print("收到回包：")
for m, c in list(seen.items())[:6]:
    print(f"  x{c:<3} {m}")

send_text(s, {"t": "ping"})
print("-> ping")
print("ping 后 1.5s:", read_msgs(s, 1.5)[:2])
s.close()
