#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
假 ESP32 —— 本地收包验证器
==========================
在没板子的时候证明「协议 + 链路 + 超时保命」都是通的。

  python test_receiver.py --port 9999 --seconds 5

它会打印：收包率、seq 丢包、超时触发、以及解析出来的摇杆量。
"""
import argparse
import socket
import sys
import time

sys.path.insert(0, __file__.rsplit("\\", 1)[0])
from protocol import unpack, F_STOP, F_GAIT, F_HOME

TIMEOUT_MS = 500          # 和 ESP32 端保持一致


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=9999)
    ap.add_argument("--seconds", type=float, default=5.0)
    ap.add_argument("--ip", default="0.0.0.0")
    a = ap.parse_args()

    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind((a.ip, a.port))
    s.settimeout(0.05)

    print(f"假 ESP32 监听 0.0.0.0:{a.port}  超时阈值 {TIMEOUT_MS}ms  跑 {a.seconds:.0f}s\n")

    n_ok = n_bad = 0
    lost = 0
    last_seq = None
    last_rx = 0.0
    stopped_reported = False
    timeout_reported = False
    first_tx = None
    last_tx = None
    t_start = time.time()
    last_print = 0.0
    last_pkt = None

    while time.time() - t_start < a.seconds:
        try:
            data, addr = s.recvfrom(2048)
        except socket.timeout:
            # 检查超时保命
            if last_rx and not timeout_reported:
                if (time.time() - last_rx) * 1000 > TIMEOUT_MS:
                    print(f"\n  ⏱ 超时触发：{TIMEOUT_MS}ms 无新包 → ESP32 此时应回站姿")
                    timeout_reported = True
            continue

        now = time.time()
        if first_tx is None:
            first_tx = now
        last_tx = now
        last_rx = now
        timeout_reported = False

        p = unpack(data)
        if p is None:
            n_bad += 1
            print(f"  ✗ 坏包 {len(data)}B: {data.hex(' ')}")
            continue

        n_ok += 1
        if last_seq is not None:
            gap = (p["seq"] - last_seq) & 0xFF
            if gap != 1:
                lost += (gap - 1) if 1 < gap < 128 else 0
        last_seq = p["seq"]
        last_pkt = p

        if p["stop"] and not stopped_reported:
            print("\n  🛑 收到 STOP 急停包")
            stopped_reported = True
        if not p["stop"]:
            stopped_reported = False

        if now - last_print > 0.25:
            last_print = now
            print(f"\r  收 {n_ok:4d}包  坏{n_bad}  丢{lost}  "
                  f"vx{p['vx']:+6d} vy{p['vy']:+6d} ω{p['omega']:+6d} "
                  f"h{p['body']:+5d} spd{p['speed']:3d} "
                  f"{'急停' if p['stop'] else '运行'}", end="")

    # 包率要按「首个包 → 最后个包」算，不能算到本次运行结束
    # （发送方提前停了的话，用运行总时长会把包率算低）
    elapsed = (last_tx - first_tx) if (first_tx and last_tx and last_tx > first_tx) else 1
    print(f"\n\n{'='*58}")
    print(f"  收到正常包  {n_ok}")
    print(f"  坏包        {n_bad}")
    print(f"  丢包        {lost}")
    print(f"  实际包率    {n_ok/elapsed:.1f} Hz")
    print(f"  最后状态    {'急停' if last_pkt and last_pkt['stop'] else '运行'}")
    if last_pkt:
        print(f"  最后数值    vx={last_pkt['vx']} vy={last_pkt['vy']} "
              f"omega={last_pkt['omega']} body={last_pkt['body']} "
              f"speed={last_pkt['speed']} gait={last_pkt['gait']}")
    ok = n_ok > 0 and n_bad == 0
    print(f"\n  ★ 链路判定: {'通' if ok else '有问题'}")


if __name__ == "__main__":
    main()
