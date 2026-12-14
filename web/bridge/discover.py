#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
六足机器人设备发现（M2）

背景：ESP32 走 DHCP，每次上电拿到的 IP 都不一样（实测 .153 → .72 → .152）。
      所有写死 IP 的地方迟早失效，所以让车自己报位置。

原理：
    PC 往 UDP 8899 广播 "HEXAPOD?"
    ESP32 收到后回 "HEXAPOD!<自己的IP>\n"

用法：
    python discover.py              # 打印发现的设备
    python discover.py --json       # 只输出 JSON
    python discover.py --timeout 3  # 自定义等待秒数

被其他脚本 import：
    from discover import discover
    ip = discover()          # 返回 '192.168.137.152' 或 None
"""

import json
import socket
import struct
import sys
import time
import argparse
import subprocess
import re

PORT = 8899
QUERY = b"HEXAPOD?"
REPLY_PREFIX = "HEXAPOD!"


def _local_broadcasts():
    """算出本机各网段的有向广播地址，比如 192.168.137.255。

    只发 255.255.255.255 有时会被 Windows 的弱主机模型丢掉，
    发到具体网段的广播地址更可靠。
    """
    addrs = set()

    # 优先用 psutil（能拿到掩码，算得准）
    try:
        import psutil  # noqa
        for name, info in psutil.net_if_addrs().items():
            for a in info:
                if a.family == socket.AF_INET and a.address and a.netmask:
                    try:
                        ip_i = struct.unpack("!I", socket.inet_aton(a.address))[0]
                        mask_i = struct.unpack("!I", socket.inet_aton(a.netmask))[0]
                        bcast = socket.inet_ntoa(struct.pack("!I", (ip_i & mask_i) | (~mask_i & 0xFFFFFFFF)))
                        # 跳过环回
                        if not a.address.startswith("127."):
                            addrs.add(bcast)
                    except OSError:
                        pass
    except ImportError:
        pass

    # 兜底：解析 ipconfig，凑出常见网段的 .255
    if not addrs:
        try:
            out = subprocess.run(["ipconfig"], capture_output=True, timeout=5)
            text = out.stdout.decode("gbk", "replace")
            for m in re.finditer(r"IPv4[^:]*:\s*([0-9.]+)", text):
                ip = m.group(1)
                if ip.startswith("127."):
                    continue
                parts = ip.split(".")
                addrs.add(".".join(parts[:3]) + ".255")
        except Exception:
            pass

    addrs.add("255.255.255.255")
    return sorted(addrs)


def discover(timeout=2.5, verbose=False):
    """广播找车，返回 IP 字符串；没找到返回 None。"""
    targets = _local_broadcasts()
    if verbose:
        print(f"[discover] 广播目标: {', '.join(targets)}", file=sys.stderr)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.settimeout(0.4)

    found = {}
    try:
        # 连发三轮，UDP 广播会丢包，发一次不保险
        for _ in range(3):
            for t in targets:
                try:
                    sock.sendto(QUERY, (t, PORT))
                except OSError:
                    pass

        deadline = time.time() + timeout
        while time.time() < deadline:
            try:
                data, addr = sock.recvfrom(256)
            except socket.timeout:
                continue
            except OSError:
                break

            text = data.decode("utf-8", "replace").strip()
            if text.startswith(REPLY_PREFIX):
                ip = text[len(REPLY_PREFIX):]
                # 兜底：万一包里没写 IP，用源地址
                if not ip:
                    ip = addr[0]
                found[ip] = addr[0]
                if verbose:
                    print(f"[discover] 收到应答 {addr[0]} -> {ip}", file=sys.stderr)
    finally:
        sock.close()

    if not found:
        return None
    # 多个就挑第一个（同场景一般只有一台）
    return sorted(found.keys())[0]


def main():
    ap = argparse.ArgumentParser(description="六足机器人设备发现")
    ap.add_argument("--timeout", type=float, default=2.5, help="等待秒数（默认 2.5）")
    ap.add_argument("--json", action="store_true", help="只输出 JSON")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()

    ip = discover(timeout=args.timeout, verbose=args.verbose)

    if args.json:
        print(json.dumps({"found": ip is not None, "ip": ip}, ensure_ascii=False))
        return 0 if ip else 1

    if ip:
        print(f"找到六足机器人: {ip}")
        return 0
    print("没找到。检查：①车通电了吗 ②连的是同一个 WiFi 吗 ③防火墙有没有拦 UDP 8899")
    return 1


if __name__ == "__main__":
    sys.exit(main())
