#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ESP32-S3 摄像头 UDP 画面接收工具 (零依赖版)

使用方法:
  python udp_camera_viewer.py
  浏览器打开 http://127.0.0.1:8080  (主页即 MJPEG 流)

协议 (与 CAMERA.c 的 camera_udp_send_task 一致, 大端序):
  6 字节头: [帧号 2B][总包数 2B][包号 2B][JPEG 数据...]   <- 当前固件
  4 字节头: [总包数 2B][包号 2B][JPEG 数据...]             <- 老固件, 自动兼容
  每包数据最多 1400 字节
"""

import argparse
import json
import socket
import struct
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

# ==================== 配置 ====================
UDP_IP = "0.0.0.0"
UDP_PORT = 7777          # 与 CAMERA.h 的 UDP_SERVER_PORT 一致
HTTP_PORT = 8080
CHUNK_SIZE = 1400
FRAME_TIMEOUT = 2.0
BOUNDARY = "frame"


class FrameReassembler:
    """把 UDP 分包重组成完整 JPEG 帧。带帧号时就按帧号切, 老固件退回按序号猜。"""

    def __init__(self):
        self.lock = threading.Lock()
        self.header_len = None      # 自动探测: 6 或 4
        self.cur_key = None         # 当前组装中的帧
        self.buf = {}
        self.total = None
        self.last_time = 0.0
        self.complete_frame = None
        self.frame_count = 0
        self.packet_count = 0
        self.error_count = 0
        self.dropped_frames = 0
        self.new_frame_event = threading.Event()

    def feed(self, data):
        if len(data) < 6:
            with self.lock:
                self.error_count += 1
            return

        with self.lock:
            self.packet_count += 1

            if self.header_len is None:
                self.header_len = self._probe(data)
                if self.header_len is None:
                    self.error_count += 1
                    return

            now = time.time()

            if self.header_len == 6:
                frame_id, total, index = struct.unpack(">HHH", data[:6])
                payload = data[6:]
                key = frame_id
            else:
                total, index = struct.unpack(">HH", data[:4])
                payload = data[4:]
                key = None

            if total == 0 or total > 4000 or index >= total:
                self.error_count += 1
                if self.header_len == 6:
                    self.header_len = None   # 判错了, 下次重新探测
                return

            if key is None:
                # 4 字节头没有帧号, 只能靠"包号回头/超时/总包数变化"判断新帧
                if (self.cur_key is None
                        or now - self.last_time > FRAME_TIMEOUT
                        or index in self.buf
                        or self.total != total):
                    self._rollover()
                    self.cur_key = now
            else:
                if self.cur_key != key:
                    if self.cur_key is not None:
                        self.dropped_frames += 1     # 上一帧没收齐就来了新帧
                    self._rollover()
                    self.cur_key = key

            self.buf[index] = payload
            self.total = total
            self.last_time = now

            if len(self.buf) >= total:
                jpeg = b"".join(self.buf[i] for i in range(total))
                self._rollover()
                if jpeg[:2] == b"\xff\xd8" or jpeg[:2] == b"BM":
                    self.complete_frame = jpeg
                    self.frame_count += 1
                    self.new_frame_event.set()
                else:
                    self.error_count += 1
            elif now - self.last_time > FRAME_TIMEOUT:
                self._rollover()

    def _probe(self, data):
        """猜头部长度: 两种都解一遍, 看哪个像样"""
        try:
            _, total6, index6 = struct.unpack(">HHH", data[:6])
            if 0 < total6 <= 4000 and index6 < total6 and (len(data) - 6) <= 1400:
                return 6
        except struct.error:
            pass
        try:
            total4, index4 = struct.unpack(">HH", data[:4])
            if 0 < total4 <= 4000 and index4 < total4 and (len(data) - 4) <= 1400:
                return 4
        except struct.error:
            pass
        return None

    def _rollover(self):
        self.buf = {}
        self.total = None
        self.cur_key = None

    def get_frame(self):
        with self.lock:
            return self.complete_frame

    def get_stats(self):
        with self.lock:
            return {
                "frames": self.frame_count,
                "packets": self.packet_count,
                "errors": self.error_count,
                "dropped": self.dropped_frames,
                "header": self.header_len or 0,
                "frame_size": len(self.complete_frame) if self.complete_frame else 0,
            }


class UDPReceiver(threading.Thread):
    def __init__(self, assembler, port=UDP_PORT):
        super().__init__(daemon=True)
        self.assembler = assembler
        self.port = port
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        # 注意：这里不要设 SO_REUSEADDR。Windows 上它的语义和 Linux 不同，
        # 在某些状态下反而会抛 WinError 10013（权限不允许）。
        # UDP 没有 TIME_WAIT，进程真退出后端口立刻可用；
        # 之前撞的 10048 是确实还有旧接收端在跑，不是端口没释放。
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
        self.sock.bind((UDP_IP, self.port))
        self.running = True

    def run(self):
        print(f"[UDP] 监听 {UDP_IP}:{self.port} ...")
        while self.running:
            try:
                data, _ = self.sock.recvfrom(65535)
                self.assembler.feed(data)
            except OSError:
                break
            except Exception as e:
                print(f"[UDP] 接收错误: {e}")


class MJPEGHandler(BaseHTTPRequestHandler):
    assembler = None

    def log_message(self, fmt, *args):
        pass

    def do_GET(self):
        if self.path.startswith("/stream"):
            self._stream()
        elif self.path == "/stats":
            self._json(self.assembler.get_stats())
        elif self.path in ("/", "/index.html"):
            self._index()
        else:
            self.send_error(404)

    def _stream(self):
        self.send_response(200)
        self.send_header("Content-Type",
                         f"multipart/x-mixed-replace; boundary={BOUNDARY}")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Connection", "close")
        self.end_headers()
        try:
            while True:
                self.assembler.new_frame_event.wait(timeout=5)
                self.assembler.new_frame_event.clear()
                frame = self.assembler.get_frame()
                if not frame:
                    continue
                mime = "image/bmp" if frame[:2] == b"BM" else "image/jpeg"
                self.wfile.write(f"--{BOUNDARY}\r\n".encode())
                self.wfile.write(f"Content-Type: {mime}\r\n".encode())
                self.wfile.write(f"Content-Length: {len(frame)}\r\n\r\n".encode())
                self.wfile.write(frame)
                self.wfile.write(b"\r\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            # Windows 上浏览器切页/刷新抛的是 ConnectionAbortedError(10053)，
            # 只捕 BrokenPipe/Reset 会漏掉，每刷一次页面就刷一屏 traceback。
            pass

    def _json(self, obj):
        body = json.dumps(obj).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        # 调试台在 :3000，从这里取 /stats 属于跨域，没有这个头浏览器会直接拦掉
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)

    def _index(self):
        html = """<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="UTF-8"><title>ESP32-S3 摄像头监控</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { font-family: -apple-system,"Segoe UI","Microsoft YaHei",sans-serif;
         background: #0f1419; color: #e6edf3; display: flex; flex-direction: column;
         align-items: center; min-height: 100vh; padding: 24px; }
  h1 { font-size: 20px; font-weight: 500; margin-bottom: 8px; }
  .subtitle { color: #8b949e; font-size: 13px; margin-bottom: 20px; }
  .view { background: #000; border: 1px solid #30363d; border-radius: 8px;
          padding: 8px; line-height: 0; max-width: 100%; }
  img { max-width: 100%; max-height: 70vh; border-radius: 4px; }
  .stats { display: flex; gap: 24px; margin-top: 16px; font-size: 13px; color: #8b949e; }
  .stat b { color: #58a6ff; font-weight: 500; }
</style></head>
<body>
  <h1>ESP32-S3 摄像头实时画面</h1>
  <div class="subtitle">UDP :7777 &rarr; MJPEG 流 &middot; 等待 ESP32 发送数据...</div>
  <div class="view"><img id="cam" src="/stream" alt="摄像头画面"></div>
  <div class="stats">
    <div class="stat">接收帧 <b id="frames">0</b></div>
    <div class="stat">数据包 <b id="packets">0</b></div>
    <div class="stat">错误包 <b id="errors">0</b></div>
    <div class="stat">丢帧 <b id="dropped">0</b></div>
    <div class="stat">帧大小 <b id="size">0</b> B</div>
    <div class="stat">协议头 <b id="header">-</b> B</div>
  </div>
<script>
  setInterval(async () => {
    try {
      const s = await (await fetch('/stats')).json();
      for (const k of ['frames','packets','errors','dropped','size']) {
        document.getElementById(k).textContent = s[k === 'frames' ? 'frames' : k];
      }
      document.getElementById('header').textContent = s.header || '-';
    } catch (e) {}
  }, 1000);
</script>
</body></html>"""
        body = html.encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)


def _find_free_http_port(start=HTTP_PORT, tries=20):
    """M3 端口自愈：8080 被占就往后顺延。

    原来写死 8080，撞上别的程序（另一个调试台、别的 MJPEG 服务）
    就是一句 OSError: [WinError 10048]，人看到根本想不到是端口冲突。
    """
    for p in range(start, start + tries):
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            s.bind(("0.0.0.0", p))
            return p
        except OSError:
            continue
        finally:
            s.close()
    raise RuntimeError(
        f"HTTP 端口 {start}~{start + tries - 1} 全被占用，检查有没有残留的接收端进程"
    )


def main():
    ap = argparse.ArgumentParser(description="ESP32-S3 摄像头 UDP 画面接收端")
    ap.add_argument("--http-port", type=int, default=HTTP_PORT,
                    help=f"网页端口，默认 {HTTP_PORT}；被占用会自动往后顺延")
    ap.add_argument("--udp-port", type=int, default=UDP_PORT,
                    help=f"接收 ESP32 推流的 UDP 端口，默认 {UDP_PORT}")
    args = ap.parse_args()

    assembler = FrameReassembler()
    MJPEGHandler.assembler = assembler

    udp = UDPReceiver(assembler, port=args.udp_port)
    udp.start()

    http_port = _find_free_http_port(args.http_port)
    if http_port != args.http_port:
        print(f"[HTTP] 端口 {args.http_port} 被占用，改用 {http_port}")
    server = ThreadingHTTPServer(("0.0.0.0", http_port), MJPEGHandler)
    print(f"[HTTP] 浏览器打开 http://127.0.0.1:{http_port}")
    print("[提示] 按 Ctrl+C 退出\n")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n正在退出...")
        udp.running = False
        udp.sock.close()
        server.shutdown()


if __name__ == "__main__":
    main()
