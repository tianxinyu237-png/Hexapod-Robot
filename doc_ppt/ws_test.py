# -*- coding: utf-8 -*-
"""最小 WebSocket 客户端：验证 bridge 的调试命令通道"""
import socket, base64, os, json, struct, time

HOST, PORT = "127.0.0.1", 8765


def ws_connect():
    s = socket.create_connection((HOST, PORT), timeout=5)
    key = base64.b64encode(os.urandom(16)).decode()
    req = (f"GET / HTTP/1.1\r\nHost: {HOST}:{PORT}\r\n"
           "Upgrade: websocket\r\nConnection: Upgrade\r\n"
           f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n")
    s.sendall(req.encode())
    buf = b""
    while b"\r\n\r\n" not in buf:
        d = s.recv(4096)
        if not d:
            raise RuntimeError("握手时连接被关闭")
        buf += d
    head = buf.split(b"\r\n\r\n", 1)[0].decode("latin1")
    if "101" not in head.split("\r\n")[0]:
        raise RuntimeError("握手失败: " + head.split("\r\n")[0])
    return s


def ws_send(s, text):
    p = text.encode()
    mask = os.urandom(4)
    n = len(p)
    if n < 126:
        hdr = struct.pack("!BB", 0x81, 0x80 | n)
    elif n < 65536:
        hdr = struct.pack("!BBH", 0x81, 0x80 | 126, n)
    else:
        hdr = struct.pack("!BBQ", 0x81, 0x80 | 127, n)
    s.sendall(hdr + mask + bytes(b ^ mask[i % 4] for i, b in enumerate(p)))


def _recv_exact(s, n):
    b = b""
    while len(b) < n:
        d = s.recv(n - len(b))
        if not d:
            raise RuntimeError("连接关闭")
        b += d
    return b


def ws_recv(s):
    h = _recv_exact(s, 2)
    op = h[0] & 0x0F
    ln = h[1] & 0x7F
    if ln == 126:
        ln = struct.unpack("!H", _recv_exact(s, 2))[0]
    elif ln == 127:
        ln = struct.unpack("!Q", _recv_exact(s, 8))[0]
    data = _recv_exact(s, ln) if ln else b""
    if op == 8:
        raise RuntimeError("服务端关闭连接")
    return data.decode("utf-8", "replace")


s = ws_connect()
print("✓ 握手成功")

s.settimeout(1.5)
try:
    print("hello:", ws_recv(s)[:200])
except Exception as e:
    print("hello: (无)", e)

for cmd in ({"t": "all90"}, {"t": "servo", "id": 0, "deg": 45}):
    ws_send(s, json.dumps(cmd))
    print("→ 发:", json.dumps(cmd, ensure_ascii=False))
    time.sleep(0.5)
    got = []
    end = time.time() + 2.5
    while time.time() < end:
        try:
            got.append(ws_recv(s))
        except socket.timeout:
            break
        except Exception as e:
            print("  读异常:", e)
            break
    print("  回:", got[:3] if got else "(无)")
s.close()
print("✓ 测试结束")
