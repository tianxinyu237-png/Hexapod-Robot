# -*- coding: utf-8 -*-
"""只读探针：连 8765 收 3 秒消息，不发任何指令"""
import base64
import os
import socket
import struct
import time

HOST, PORT = "127.0.0.1", 8765


def handshake(s):
    key = base64.b64encode(os.urandom(16)).decode()
    req = (
        f"GET / HTTP/1.1\r\nHost: {HOST}:{PORT}\r\nUpgrade: websocket\r\n"
        f"Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\n"
        f"Sec-WebSocket-Version: 13\r\n\r\n"
    )
    s.sendall(req.encode())
    buf = b""
    while b"\r\n\r\n" not in buf:
        buf += s.recv(4096)
    return buf.split(b"\r\n")[0].decode(errors="replace")


def read_frames(s, seconds=3.0):
    s.settimeout(0.4)
    end = time.time() + seconds
    buf = b""
    out = []
    while time.time() < end:
        try:
            chunk = s.recv(8192)
            if not chunk:
                break
            buf += chunk
        except socket.timeout:
            continue
        except OSError:
            break
        while len(buf) >= 2:
            b0, b1 = buf[0], buf[1]
            ln = b1 & 0x7F
            off = 2
            if ln == 126:
                if len(buf) < 4:
                    break
                ln = struct.unpack(">H", buf[2:4])[0]
                off = 4
            elif ln == 127:
                if len(buf) < 10:
                    break
                ln = struct.unpack(">Q", buf[2:10])[0]
                off = 10
            if len(buf) < off + ln:
                break
            payload = buf[off:off + ln]
            buf = buf[off + ln:]
            if b0 & 0x0F == 0x1:
                out.append(payload.decode(errors="replace"))
    return out


with socket.create_connection((HOST, PORT), timeout=3) as s:
    print("握手:", handshake(s))
    msgs = read_frames(s, 3.0)
print(f"3 秒收到 {len(msgs)} 条：")
seen = {}
for m in msgs:
    seen[m] = seen.get(m, 0) + 1
for m, c in list(seen.items())[:8]:
    print(f"  x{c:<4} {m}")
