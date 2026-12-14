#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
端口自愈工具（M3）

背景：
    8765（WebSocket）、8888（UDP 控制）、8080（摄像头 MJPEG）都是固定端口。
    一旦被别的程序占了（上次就撞过：旧 bridge 进程用错 IP 占着 8765 不退），
    新进程起来就 bind 失败，表现是"网页连不上 / 车不动"，
    而人根本看不出是端口问题 —— 只会看到一堆 ConnectionRefused。

做法：
    从首选端口往后试，第一个能绑上的就用。绑完立刻释放，交给真正要用的代码去绑。
    这里有个极小的竞态窗口（绑了释放再被别人抢），但实际场景足够。
    TCP 和 UDP 分开判断，因为两者端口空间独立。

同时把最终用到的端口写进 runtime.json，别的脚本（重启后的 bridge、
    自检面板、启动器）读它就知道该连哪。
"""

import json
import os
import socket
import sys
import time

# ★ 打包成 exe 后本文件躺在 PyInstaller 的临时解压目录里，
#   写在那儿每次启动都是一个新目录，界面永远读不到。
#   frozen 时统一写到 exe 旁边。
if getattr(sys, "frozen", False):
    _APP_DIR = os.path.dirname(os.path.abspath(sys.executable))
else:
    _APP_DIR = os.path.dirname(os.path.abspath(__file__))
RUNTIME_FILE = os.path.join(_APP_DIR, "runtime.json")


def _try_bind_tcp(port):
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        # Windows 上 SO_REUSEADDR 会让 TIME_WAIT 的端口也能绑上，
        # 那样检测就失真了，所以这里明确不设
        s.bind(("127.0.0.1", port))
        return True
    except OSError:
        return False
    finally:
        s.close()


def _try_bind_udp(port):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.bind(("0.0.0.0", port))
        return True
    except OSError:
        return False
    finally:
        s.close()


def find_free_port(preferred, max_tries=20, proto="tcp"):
    """从 preferred 开始往上找，返回第一个可用的端口号。

    proto: 'tcp' | 'udp'
    全被占时抛 RuntimeError —— 20 个连续端口都占满，这不正常，应该报出来。
    """
    probe = _try_bind_tcp if proto == "tcp" else _try_bind_udp
    for p in range(preferred, preferred + max_tries):
        if p > 65535:
            break
        if probe(p):
            return p
    raise RuntimeError(
        f"{proto.upper()} 端口 {preferred}~{preferred + max_tries - 1} 全被占用，"
        f"检查有没有残留的 bridge / 调试台进程"
    )


def is_port_free(port, proto="tcp"):
    probe = _try_bind_tcp if proto == "tcp" else _try_bind_udp
    return probe(port)


def write_runtime(host, udp_port, ws_port, camera_port=None, extra=None):
    """把当前实际使用的端点写进 runtime.json，供其他脚本读取。"""
    data = {
        "host": host,
        "udp_port": udp_port,
        "ws_port": ws_port,
        "ws_url": f"ws://127.0.0.1:{ws_port}",
        "updated": time.strftime("%Y-%m-%d %H:%M:%S"),
        "pid": os.getpid(),
    }
    if camera_port is not None:
        data["camera_port"] = camera_port
        data["camera_url"] = f"http://127.0.0.1:{camera_port}/stream"
    if extra:
        data.update(extra)

    tmp = RUNTIME_FILE + ".tmp"
    try:
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(data, f, ensure_ascii=False, indent=2)
        os.replace(tmp, RUNTIME_FILE)   # 原子替换，读的一方不会读到半个文件
    except OSError as e:
        print(f"[portutil] 写 runtime.json 失败: {e}")
        return None
    return data


def read_runtime():
    """读 runtime.json；不存在或损坏返回 None。"""
    try:
        with open(RUNTIME_FILE, "r", encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def scan_ws_port(start=8765, count=20, timeout=0.3):
    """扫一遍谁在监听的 WebSocket 端口。

    前端用这个：不知道 bridge 换了哪个端口时，从 8765 往后试连，
    第一个连得上的就是。
    """
    alive = []
    for p in range(start, start + count):
        if p > 65535:
            break
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.settimeout(timeout)
        try:
            s.connect(("127.0.0.1", p))
            alive.append(p)
        except OSError:
            pass
        finally:
            s.close()
    return alive


if __name__ == "__main__":
    import sys
    if len(sys.argv) > 1 and sys.argv[1] == "scan":
        ports = scan_ws_port()
        print(f"监听的 WebSocket 端口: {ports or '(无)'}")
        rt = read_runtime()
        print(f"runtime.json: {json.dumps(rt, ensure_ascii=False, indent=2) if rt else '(无)'}")
    else:
        for proto in ("tcp", "udp"):
            base = 8765 if proto == "tcp" else 8888
            free = find_free_port(base, proto=proto)
            status = "空闲" if free == base else f"被占，改用 {free}"
            print(f"{proto.upper()} {base}: {status}")
