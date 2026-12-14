"""极简 WebSocket 服务 —— 六足调试台用，纯标准库，零第三方依赖。

   浏览器 (http://110.42.249.198/hexapod)
        ↓ ws://127.0.0.1:8765
   本模块（后台线程）
        ↓ queue
   pc_pad_bridge.py 主循环
        ↓ 串口 115200
   CH340 → USART2 → STM32

为什么自己写握手而不是挂 websockets 库：
   bridge 主循环是 50Hz 的同步阻塞循环，改成 asyncio 等于整个重写；
   升级握手 + 帧解析其实就 100 行，还省一个依赖。

浏览器侧命令（JSON 文本帧）::

    {"t":"all90"}                  18 路全部到 90°（机械基准 / 全站起）
    {"t":"servo","id":3,"deg":90}  单舵机 id 0~17, deg 0~180
    {"t":"exit"}                   退出调试，回 STAND
    {"t":"ping"}                   心跳

服务端回（JSON 文本帧）::

    {"t":"hello","ser":"COM19"}    连上时的握手回包
    {"t":"ack","cmd":"all90"}      命令已被接受（还没进串口）
    {"t":"state","dbg":1,"srv":3,"ang":90,"ser":1}
    {"t":"err","msg":"..."}
"""
from __future__ import annotations

import base64
import hashlib
import json
import socket
import struct
import threading
import queue

_WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


# ---------------------------------------------------------------- 帧编解码
def _make_frame(payload: bytes, opcode: int = 0x1) -> bytes:
    """服务端 -> 客户端。服务端发出的帧不加掩码。"""
    n = len(payload)
    head = bytearray([0x80 | opcode])
    if n < 126:
        head.append(n)
    elif n < 65536:
        head.append(126)
        head += struct.pack(">H", n)
    else:
        head.append(127)
        head += struct.pack(">Q", n)
    return bytes(head) + payload


def _recv_exact(sock: socket.socket, n: int):
    buf = b""
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            return None
        buf += chunk
    return buf


def _read_frame(sock: socket.socket):
    """客户端 -> 服务端。客户端帧必须带掩码。返回 (opcode, payload) 或 None。"""
    hdr = _recv_exact(sock, 2)
    if hdr is None:
        return None
    b0, b1 = hdr[0], hdr[1]
    opcode = b0 & 0x0F
    masked = (b1 & 0x80) != 0
    ln = b1 & 0x7F
    if ln == 126:
        ext = _recv_exact(sock, 2)
        if ext is None:
            return None
        ln = struct.unpack(">H", ext)[0]
    elif ln == 127:
        ext = _recv_exact(sock, 8)
        if ext is None:
            return None
        ln = struct.unpack(">Q", ext)[0]

    mask = _recv_exact(sock, 4) if masked else b"\x00\x00\x00\x00"
    if mask is None:
        return None

    payload = _recv_exact(sock, ln) if ln else b""
    if payload is None:
        return None
    if masked:
        payload = bytes(payload[i] ^ mask[i % 4] for i in range(len(payload)))
    return opcode, payload


# ---------------------------------------------------------------- WS 服务
class WSServer:
    """局域网本机调试用的极简 WS 服务。

    on_msg(dict) 会在**接收线程**里被调用，只允许往 queue 里塞东西，
    不要在里面做串口/舵机操作。
    """

    def __init__(self, host: str = "127.0.0.1", port: int = 8765):
        self.host = host
        self.port = port
        self.clients = []                 # [socket]
        self.lock = threading.Lock()
        self.running = False
        self._srv: socket.socket | None = None
        self._hello = {}                  # 连上时回给浏览器的附加信息

    # ---- 生命周期 ----
    def start(self):
        self._srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._srv.bind((self.host, self.port))
        self._srv.listen(4)
        self._srv.settimeout(1.0)
        self.running = True
        t = threading.Thread(target=self._accept_loop, name="ws-accept", daemon=True)
        t.start()
        return self

    def stop(self):
        self.running = False
        try:
            if self._srv:
                self._srv.close()
        except Exception:
            pass
        with self.lock:
            for c in list(self.clients):
                try:
                    c.close()
                except Exception:
                    pass
            self.clients.clear()

    def set_hello(self, **kv):
        self._hello.update(kv)

    @property
    def n_clients(self) -> int:
        with self.lock:
            return len(self.clients)

    # ---- 广播 ----
    def broadcast(self, obj: dict):
        data = _make_frame(json.dumps(obj, ensure_ascii=False).encode("utf-8"))
        dead = []
        with self.lock:
            for c in self.clients:
                try:
                    c.sendall(data)
                except Exception:
                    dead.append(c)
            for c in dead:
                try:
                    c.close()
                except Exception:
                    pass
                self.clients.remove(c)

    # ---- 内部 ----
    def _accept_loop(self):
        while self.running:
            try:
                conn, _addr = self._srv.accept()
            except socket.timeout:
                continue
            except Exception:
                break
            threading.Thread(target=self._client_loop, args=(conn,),
                             name="ws-client", daemon=True).start()

    def _handshake(self, conn: socket.socket) -> bool:
        """读 HTTP 升级请求，回 101。"""
        conn.settimeout(3.0)
        raw = b""
        while b"\r\n\r\n" not in raw:
            chunk = conn.recv(2048)
            if not chunk:
                return False
            raw += chunk
            if len(raw) > 16384:
                return False

        key = ""
        for line in raw.decode("latin-1").split("\r\n"):
            if line.lower().startswith("sec-websocket-key:"):
                key = line.split(":", 1)[1].strip()
                break
        if not key:
            conn.sendall(b"HTTP/1.1 400 Bad Request\r\n\r\n")
            return False

        accept = base64.b64encode(
            hashlib.sha1((key + _WS_GUID).encode("latin-1")).digest()
        ).decode("ascii")

        conn.sendall((
            "HTTP/1.1 101 Switching Protocols\r\n"
            "Upgrade: websocket\r\n"
            "Connection: Upgrade\r\n"
            f"Sec-WebSocket-Accept: {accept}\r\n\r\n"
        ).encode("latin-1"))
        conn.settimeout(None)
        return True

    def _client_loop(self, conn: socket.socket):
        try:
            if not self._handshake(conn):
                conn.close()
                return
            with self.lock:
                self.clients.append(conn)
            # 握手回包：告诉浏览器串口状态
            try:
                hello = {"t": "hello"}
                hello.update(self._hello)
                conn.sendall(_make_frame(json.dumps(hello, ensure_ascii=False).encode()))
            except Exception:
                pass

            while self.running:
                fr = _read_frame(conn)
                if fr is None:
                    break
                opcode, payload = fr
                if opcode == 0x8:            # close
                    break
                if opcode == 0x9:            # ping -> pong
                    try:
                        conn.sendall(_make_frame(payload, opcode=0xA))
                    except Exception:
                        break
                    continue
                if opcode not in (0x1, 0x2):
                    continue
                try:
                    obj = json.loads(payload.decode("utf-8"))
                except Exception:
                    self._send_to(conn, {"t": "err", "msg": "bad json"})
                    continue
                if obj.get("t") == "ping":
                    self._send_to(conn, {"t": "pong"})
                    continue
                self._send_to(conn, {"t": "ack", "cmd": obj.get("t")})
                self.on_msg(obj)
        except Exception:
            pass
        finally:
            with self.lock:
                if conn in self.clients:
                    self.clients.remove(conn)
            try:
                conn.close()
            except Exception:
                pass

    def _send_to(self, conn, obj: dict):
        try:
            conn.sendall(_make_frame(json.dumps(obj, ensure_ascii=False).encode()))
        except Exception:
            pass

    def on_msg(self, obj: dict):
        """默认实现，由外部覆盖。"""
        pass
