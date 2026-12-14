#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
PC 手柄 → UDP 桥  (六足遥控 v1)
================================
读飞智冰原狼 4（XInput 模式）→ 打包 16 字节 → UDP 发给 ESP32。

用法：
  python pc_pad_bridge.py --serial COM15                  # ★ 直连 STM32（CH340）
  python pc_pad_bridge.py --host 192.168.1.100            # 发给 ESP32
  python pc_pad_bridge.py --host 127.0.0.1 --port 9999    # 本机自测
  python pc_pad_bridge.py --mock --serial COM15           # 没手柄也能测（合成正弦波）

给了 --serial 就走串口，不给就走 UDP。两条路发的是同一份 16 字节包。

摇杆映射：
  左摇杆 Y  前后平移        右摇杆 X  原地转向
  左摇杆 X  左右横移        右摇杆 Y  身体升降
  十字键 ↑↓ 速度 ±          LT/RT     速度微调（模拟量）
  LB / RB   换步态           A         急停（松手恢复）
  Back      高度回中

退出（Ctrl+C）时会补发 STOP 包，避免机器人保持上一个速度继续走。
"""
import argparse
import ctypes
import math
import os
import queue
import socket
import sys
import threading
import time
from ctypes import wintypes

# ★ Windows 控制台默认 GBK，print 里出现 ✓ → ★ 这类字符会抛
#   UnicodeEncodeError 直接把进程打死（表现为 bridge 反复崩溃重启、网页没响应）。
#   这里把 stdout 的编码错误降级成可见的替代字符，绝不让打印杀掉主循环。
try:
    sys.stdout.reconfigure(errors="replace")
    sys.stderr.reconfigure(errors="replace")
except Exception:
    pass

sys.path.insert(0, __file__.rsplit("\\", 1)[0])
from protocol import (pack, F_STOP, F_GAIT, F_HOME, F_STAND,
                      GAIT_TRIPOD, GAIT_RIPPLE)
from ws_debug import WSServer          # ★ 网页调试台的 WebSocket 入口

# ───────────────────── 调试包（8 字节，version=0x02）─────────────────────
# 和手柄包共用一个串口，固件按 version 分流：
#   version 0x01 -> 16 字节手柄包（原样不动）
#   version 0x02 ->  8 字节调试包（新增）
# 布局：0 'H'  1 'X'  2 ver=0x02  3 cmd  4 servo  5 angle_lo  6 angle_hi  7 XOR
DBG_ALL_90  = 0x01          # 18 路全部到 90°（markwtech 机械基准）
DBG_SET_ONE = 0x02          # 单舵机：servo 0~17，angle 0~270
DBG_EXIT    = 0x03          # 退出调试，回 STAND
DBG_PING    = 0x04          # 心跳：只续超时，不碰舵机
DBG_HB      = 0x08          # 健康心跳：固件回一句 [HB]，不接管、不续超时
DBG_STOP    = 0x05          # 急停：所有舵机立刻停在当前位置
DBG_CAL     = 0x0D          # 逐舵机标定：servo=id, angle=子命令
DBG_STAND_SAVE = 0x0E       # 把当前 18 路位置记成站姿（写 Flash）


def dbg_pack(cmd: int, servo: int = 0, angle: int = 0) -> bytes:
    b = bytearray(8)
    b[0] = ord('H')
    b[1] = ord('X')
    b[2] = 0x02
    b[3] = cmd & 0xFF
    b[4] = servo & 0xFF
    b[5] = angle & 0xFF
    b[6] = (angle >> 8) & 0xFF   # ★ 角度高字节。原来是“保留”位，0~270° 需要 9 位。
    chk = 0
    for i in range(7):
        chk ^= b[i]
    b[7] = chk
    return bytes(b)


# ───────────────────────── XInput ─────────────────────────
class _PAD(ctypes.Structure):
    _fields_ = [("wButtons", wintypes.WORD),
                ("bLeftTrigger", ctypes.c_ubyte), ("bRightTrigger", ctypes.c_ubyte),
                ("sThumbLX", ctypes.c_short), ("sThumbLY", ctypes.c_short),
                ("sThumbRX", ctypes.c_short), ("sThumbRY", ctypes.c_short)]

class _STATE(ctypes.Structure):
    _fields_ = [("dwPacketNumber", wintypes.DWORD), ("Gamepad", _PAD)]

BTN_A, BTN_B, BTN_X, BTN_Y = 0x1000, 0x2000, 0x4000, 0x8000
BTN_LB, BTN_RB = 0x0100, 0x0200
BTN_BACK, BTN_START = 0x0020, 0x0010
BTN_UP, BTN_DOWN = 0x0001, 0x0002
BTN_LEFT, BTN_RIGHT = 0x0004, 0x0008


def raise_timer_resolution():
    """Windows 默认 sleep 精度 ~15.6ms，50Hz 会掉到 23Hz。
    调 timeBeginPeriod(1) 把精度提到 1ms。"""
    try:
        winmm = ctypes.windll.winmm
        winmm.timeBeginPeriod(1)
        return winmm
    except Exception:
        return None


def load_xinput():
    for name in ("xinput1_4", "xinput1_3", "xinput9_1_0"):
        try:
            return ctypes.windll.LoadLibrary(name), name
        except Exception:
            continue
    return None, None


DEAD = 0.12
CURVE_POW = 0.75


def curve(v: float) -> float:
    """死区 + 0.75 次方曲线。

    ★ 原来是平方（mag*mag），实测这个手柄摇杆最多只到 ±17000（约 52%），
      平方之后只剩 0.27，满推才 5cm 步幅，等于推不动。
      改成 0.75 次方：中心附近仍然细腻，大行程不再被平方砍掉一大半。
    """
    a = abs(v)
    if a < DEAD:
        return 0.0
    s = 1.0 if v > 0 else -1.0
    mag = (a - DEAD) / (1.0 - DEAD)           # 归一化到 0..1
    return s * (mag ** CURVE_POW)


def to_i16(v: float) -> int:
    return int(max(-1.0, min(1.0, v)) * 32767)


# ───────────────────────── 主循环 ─────────────────────────
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="auto",
                    help="ESP32 的 IP；填 auto 则广播自动发现（默认）")
    ap.add_argument("--port", type=int, default=8888)
    ap.add_argument("--hz", type=float, default=50.0)
    ap.add_argument("--mock", action="store_true", help="无手柄时用合成数据")
    ap.add_argument("--serial", default="", metavar="COMx",
                    help="串口模式：直接发给 STM32，例如 COM15")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--ws-port", dest="ws_port", type=int, default=8765,
                    help="网页调试台的 WebSocket 端口（0 = 不开）")
    ap.add_argument("--quiet", action="store_true")
    a = ap.parse_args()

    # ★ M4：目标 IP 放可变盒子里。没找到机器人时先填 127.0.0.1 兜底
    #   （不能填 0.0.0.0，sendto 会抛 WinError 10049「地址无效」），
    #   后台 _rediscover 找到后改这里，主循环下一包就发对地方。
    _HOST_BOX = [a.host]
    # 是否真的找到了机器人 —— 只有它为 True 才停止重找
    _FOUND = [True]

    # ── 自动发现 ──
    # DHCP 每次上电给的 IP 都不一样（实测 .153 → .72 → .152），写死必然失效。
    # --host auto（默认）就广播问一句，让车自己报位置。
    if (a.host or "").strip().lower() == "auto":
        _here = os.path.dirname(os.path.abspath(__file__))
        if _here not in sys.path:
            sys.path.insert(0, _here)
        try:
            from discover import discover as _discover
        except Exception as e:
            print(f"[bridge] 找不到 discover.py（{e}），回落到 127.0.0.1", flush=True)
            a.host = "127.0.0.1"
        else:
            print("[bridge] 正在广播查找六足机器人…", flush=True)
            found = _discover(timeout=3.0, verbose=True)
            if not found:
                # ★ M4：没找到不再直接退出。
                #   以前 sys.exit(1) 会让整个调试台一起死 —— 用户开着网页
                #   只看到六个红灯，分不清是「机器人没开」还是「bridge 没起」。
                #   现在照常起 WS + UDP 服务，后台每 10 秒再找，找到就自动接上。
                print("[bridge] 暂未找到机器人 —— 调试台照常启动，找到后自动接上。",
                      flush=True)
                print("  检查：①车通电了吗 ②连的是同一个 WiFi 吗 "
                      "③防火墙有没有拦 UDP 8899", flush=True)
            a.host = found or "127.0.0.1"
            _HOST_BOX[0] = a.host
            _FOUND[0] = bool(found)
            if found:
                print(f"[bridge] 找到机器人: {a.host}", flush=True)

            def _rediscover():
                while True:
                    time.sleep(10.0)
                    if _FOUND[0]:
                        return
                    f = _discover(timeout=2.0, verbose=False)
                    if f:
                        _HOST_BOX[0] = f
                        _FOUND[0] = True
                        print(f"[bridge] 找到机器人: {f}", flush=True)
                        return

            threading.Thread(target=_rediscover, daemon=True).start()

    winmm = raise_timer_resolution()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    # 目标 IP 可能中途被 _rediscover 换掉，所以每次都现读
    _HOST_BOX[0] = a.host

    def dest():
        return (_HOST_BOX[0] or a.host, a.port)
    period = 1.0 / a.hz

    # ── 串口模式：直接写 CH340，不经过 UDP ──
    #
    # ★ 自动重连：CH340 会因为 USB 供电波动、线松、舵机电流冲击而掉线。
    #   原来这边一抛异常就永久停发，表现是"机器人和手柄一起不动了"
    #   —— 其实手柄还好，是 bridge 死了没人转发。
    #   现在串口一断就每 0.5 秒重试打开，插回去自动接上，不用重启脚本。
    ser_box = [None]
    _ws_box = [None]          # 给串口接收线程用，ws 创建得比线程晚

    def find_ch340():
        """自动找 CH340（USB 转 TTL）的当前 COM 号。
        每次拔插 CH340，Windows 都会换一个号（COM17 -> COM18 -> COM19...），
        写死 COM 号就是每次都要改命令。这里每 0.5 秒重扫一遍，换了也能跟上。"""
        try:
            import serial.tools.list_ports as _lp
            for pt in _lp.comports():
                d = (pt.description or "").upper()
                if "CH340" in d or "CH341" in d or "USB-SERIAL" in d:
                    return pt.device
        except Exception:
            pass
        return None

    def resolve_port():
        """--serial auto（或留空）-> 现找 CH340；否则用你给的号，但找不到就退回自动找"""
        want = (a.serial or "").strip()
        if want.lower() in ("", "auto", "ch340"):
            return find_ch340()
        # 你写死的号可能已经不存在了（重插换号），退回自动找
        try:
            import serial.tools.list_ports as _lp
            if not any(pt.device.upper() == want.upper() for pt in _lp.comports()):
                got = find_ch340()
                if got:
                    print(f"   注意：{want} 已不存在（重插后换了号），自动改用 {got}")
                return got
        except Exception:
            pass
        return want

    def open_serial(quiet=False):
        if not a.serial:
            return None
        port = resolve_port()
        if not port:
            if not quiet:
                print("   没找到 CH340 串口（USB 转 TTL 没插上 / 驱动没装）")
            return None
        try:
            import serial as _serial
            s = _serial.Serial(port, a.baud, timeout=0, write_timeout=0.05,
                               dsrdtr=False, rtscts=False)
            try:
                s.dtr = False        # 别让 CH340 拉 DTR，有的板子会因此复位
                s.rts = False
            except Exception:
                pass
            time.sleep(0.05)
            s.reset_input_buffer()
            if not quiet:
                print(f"   串口 {port} 已打开")
            return s
        except Exception as e:
            if not quiet:
                print(f"   串口 {port} 打不开：{e}")
            return None

    if a.serial:
        ser_box[0] = open_serial()
        if ser_box[0] is None:
            print("   ★ 每 0.5 秒重试（自动找 CH340），插上自动接上，不用重启")

    ser_err_shown = [False]
    PAD_SEQ = [0]             # 网页转来的摇杆包序号
    PAD_WS_AT = [0.0]         # 上次收到网页摇杆包的时刻

    # ── 串口接收线程 ────────────────────────────────────────────────
    # 以前 bridge 只往串口写、从不回读，板上打印的 cyc=/dbg 全丢了。
    # 现在收到什么就：①原样落 serial.log ②整行广播给网页的串口窗口。
    LOG_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "serial.log")
    _linebuf = [b""]
    _last_rx = [0.0]          # board 最后一次吐字的时间
    _last_hb = [0.0]          # board 最后一次回 [HB] 的时刻 —— 判断死活的唯一可靠依据
    # ★ M4：手柄/浏览器摇杆最后一次给到有效输入的时刻。
    #   自检面板要一盏「手柄」灯 —— 没这盏灯，用户看到「能连上但按了不动」
    #   根本分不清是手柄没插、还是插了但被别的程序独占。
    _last_pad = [0.0]

    def _serial_reader():
        truncated = False
        while True:
            s = ser_box[0]
            if s is None:
                time.sleep(0.2)
                continue
            try:
                n = s.in_waiting
                if n:
                    data = s.read(n)
                    if data:
                        with open(LOG_PATH, "ab" if truncated else "wb") as f:
                            f.write(data)
                        truncated = True

                        _last_rx[0] = time.time()
                        _linebuf[0] += data
                        if b"[HB]" in data:
                            _last_hb[0] = time.time()
                        parts = _linebuf[0].split(b"\n")
                        _linebuf[0] = parts.pop()       # 最后一段可能没接收完，留到下次
                        w = _ws_box[0]
                        if w is not None and parts:
                            body = [p.decode("utf-8", "replace").rstrip("\r")
                                    for p in parts]
                            body = [b for b in body if b.strip()]
                            if body:
                                w.broadcast({"t": "serial", "text": "\n".join(body)})
            except Exception:
                pass
            time.sleep(0.02)

    threading.Thread(target=_serial_reader, daemon=True).start()

    # ── 链路健康：每秒往网页推一次「串口开没开 + 板子多久没说话」──
    # 页面原来只显示 WebSocket 状态：串口断了、板子死了，它照样显示
    # 「已连 bridge」，会把人骗去查硬件。板子主循环每圈都打 cyc=，
    # 所以 1.5 秒没收到任何字节就说明它卡住了（HardFault 死循环就是这个症状）。
    def _link_watch():
        # 为什么不能靠「有没有收到数据」判活：调试模式下固件主循环根本不打印
        # cyc=，串口静默是正常的，按静默判活会天天误报「板子无响应」。
        # 所以改成主动问：每秒发一包 0x08，固件回 "[HB] ok err=N"。
        # 一问一答，2.5 秒没有回音才是真的死了。
        while True:
            try:
                s = ser_box[0]
                ser_ok = bool(s is not None and getattr(s, "is_open", False))
                # ★ 这里绝对不要自己 s.write()：主线程的 emit() 也在写同一个
                #   句柄，pyserial 不是线程安全的，两路并发会把帧字节交错，
                #   校验一挂整条命令就被丢。心跳统一由主循环发（见下面 hb_next）。
                age = (time.time() - _last_hb[0]) if _last_hb[0] else 999.0
                board_ok = ser_ok and (age < 2.5)
                w = _ws_box[0]
                if w is not None:
                    w.broadcast({"t": "link",
                                 "serial": ser_ok,
                                 "port": (s.port if s is not None else ""),
                                 "board": board_ok,
                                 # M4：输入源活着没有（XInput 或浏览器摇杆，任一在给就算）
                                 "pad": (time.time() - _last_pad[0]) < 2.0,
                                 "age_ms": int(min(age, 999.0) * 1000)})
            except Exception:
                pass
            time.sleep(1.0)

    threading.Thread(target=_link_watch, daemon=True).start()
    reconn = {"count": 0, "next": 0.0, "tries": 0}

    # ───────────────── 网页调试台：WebSocket 入口 ─────────────────
    # 串口是独占的，两个进程会互相抢，所以 WS 只做本进程的第二个入口，
    # 和手柄共用同一根串口、同一套重连逻辑。
    dbg_q = queue.Queue(maxsize=64)
    dbg_state = {"dbg": 0, "srv": -1, "ang": 0, "at": 0.0}
    dbg_bc = [0.0]          # 上次广播 state 的时刻（限速用）
    WS_IDLE = 25.0          # 超过这么久没新调试命令，就把串口还给手柄

    ws = None
    if a.ws_port:
        # ── M3 端口自愈 ──
        # 8765 被别的程序占着（残留的旧 bridge、别的工具）时，
        # 原来直接 bind 失败 → 调试台不可用，人只会看到"网页连不上"，
        # 根本不会想到是端口冲突。这里自动往后顺延，并把实际端口写出去。
        try:
            from portutil import find_free_port, write_runtime, is_port_free
        except Exception as _e:
            print(f"   ! portutil 不可用（{_e}），端口不自愈", flush=True)
            find_free_port = write_runtime = None
            is_port_free = lambda p, proto="tcp": True

        want_ws = a.ws_port
        if find_free_port and not is_port_free(want_ws):
            try:
                a.ws_port = find_free_port(want_ws)
                print(f"   ! WS 端口 {want_ws} 被占用，改用 {a.ws_port}", flush=True)
            except RuntimeError as e:
                print(f"   !! {e}", flush=True)

        try:
            ws = WSServer("127.0.0.1", a.ws_port)
            _ws_box[0] = ws
            ws.set_hello(ser=(a.serial or "udp"), baud=a.baud)

            def _ws_recv(o, _q=dbg_q):
                try:
                    _q.put_nowait(o)
                except queue.Full:
                    pass

            ws.on_msg = _ws_recv
            ws.start()
            print(f"   ✓ 调试台 WebSocket  ws://127.0.0.1:{a.ws_port}")

            # 把实际用到的端点写进 runtime.json，其他脚本/自检面板读它
            if write_runtime:
                write_runtime(a.host, a.port, a.ws_port)
                print(f"   ✓ 端点已写入 runtime.json", flush=True)
        except Exception as e:
            print(f"   !! WS 端口 {a.ws_port} 起不来：{e}（调试台不可用，手柄照常）")
            ws = None


    def emit(pkt: bytes):
        """串口优先；没有串口就走 UDP。串口掉了自动重连。"""
        if a.serial:
            s = ser_box[0]
            if s is None:
                now = time.time()
                if now >= reconn["next"]:
                    reconn["next"] = now + 0.5
                    reconn["tries"] += 1
                    s2 = open_serial(quiet=True)
                    if s2 is not None:
                        ser_box[0] = s2
                        print(f"\n   ✓ 重连成功 → {s2.port}"
                              f"（第 {reconn['tries']} 次尝试，累计断开 {reconn['count']} 次）")
                        ser_err_shown[0] = False
                        reconn["tries"] = 0
                        s = s2
                if s is None:
                    return              # 串口不在就什么都不发，等它回来
            try:
                s.write(pkt)
            except Exception as e:
                if not ser_err_shown[0]:
                    print(f"\n\n!! 串口断了：{e}")
                    print("   → 自动重连中（每 0.5 秒试一次），插回去就接上")
                    print("   → 固件侧 500ms 收不到包会自动站住，不会乱走")
                    ser_err_shown[0] = True
                try:
                    s.close()
                except Exception:
                    pass
                ser_box[0] = None
                reconn["count"] += 1
                reconn["next"] = time.time() + 0.5
        else:
            sock.sendto(pkt, dest())

    xi, dll = (None, None) if a.mock else load_xinput()
    if not a.mock:
        if xi is None:
            print("找不到 xinput DLL，改用 --mock 模式")
            a.mock = True
        else:
            st = _STATE()
            if xi.XInputGetState(0, ctypes.byref(st)) != 0:
                print("槽位 0 没有手柄。插好线再试，或用 --mock 自测。")
                print("（手柄插上后可以热插拔，程序会一直等）")

    if a.serial:
        _live = ser_box[0].port if ser_box[0] is not None else "自动查找中"
        where = f"SERIAL {_live} @{a.baud}"
    else:
        where = f"UDP {_HOST_BOX[0]}:{a.port}"
    print(f"→ 发往 {where}  {a.hz:.0f}Hz  包长 16B   "
          f"{'[MOCK]' if a.mock else '[' + str(dll) + ']'}")
    print("Ctrl+C 退出（会补发急停包）")
    print("  ★ 按键：左摇杆Y 前后 / 右摇杆X 转向 / A 急停 / X 站立撑起 / 十字↑↓ 调速 / LT减速 RT加速")
    print("    以下发出去了但固件不认，按了没反应：左摇杆X 横移、右摇杆Y 升降、")
    print("    LB/RB 换步态、Back 回中\n")

    seq = 0
    gait = GAIT_TRIPOD
    speed = 160
    prev_lb = prev_rb = False
    t0 = time.time()
    last_print = 0.0
    pkt_count = 0
    next_t = time.perf_counter()
    hb_next = 0.0            # 下一次发健康心跳的时刻（只在主线程发，避免抢串口句柄）

    try:
        while True:

            # ────────── 健康心跳：每秒问一句板子还在不在 ──────────
            # 固件用 0x08 单独回一句 "[HB] ok err=N"，不接管、不续超时。
            # 有这一问一答，页面才敢说「板子在线」；否则调试模式静默会被误判成死机。
            if time.time() >= hb_next:
                hb_next = time.time() + 1.0
                emit(dbg_pack(DBG_HB))

            # ────────── 网页调试台命令（优先于手柄）──────────
            while True:
                try:
                    o = dbg_q.get_nowait()
                except queue.Empty:
                    break
                t = str(o.get("t") or "").lower()

                if t == "all90":
                    emit(dbg_pack(DBG_ALL_90))
                    dbg_state.update(dbg=1, srv=-1, ang=90, at=time.time())

                elif t == "stand_save":
                    # ★ 存站姿：先用滑块把 18 颗摆正，再发这条，固件把当前位置
                    #   记成站姿表写进 Flash，以后「站起来」就回这个姿态。
                    emit(dbg_pack(DBG_STAND_SAVE))
                    print("stand_save -> 存站姿表", flush=True)

                elif t == "servo":
                    try:
                        sid = int(o.get("id", -1))
                        deg = int(o.get("deg", 90))
                    except (TypeError, ValueError):
                        continue
                    if not (0 <= sid <= 17):
                        if ws:
                            ws.broadcast({"t": "err", "msg": f"id 越界 {sid}"})
                        continue
                    deg = max(0, min(270, deg))   # ★ 270° 舵机
                    emit(dbg_pack(DBG_SET_ONE, sid, deg))
                    dbg_state.update(dbg=1, srv=sid, ang=deg, at=time.time())

                elif t == "raw":
                    # ★ 透传任意固件调试命令（体检用，绕过上面这些固定动作）
                    #   例：{"t":"raw","cmd":11} = DBG_SCAN41
                    try:
                        rc = int(o.get("cmd", 0))
                        rs = int(o.get("srv", 0))
                        ra = int(o.get("ang", 0))
                    except (TypeError, ValueError):
                        continue
                    emit(dbg_pack(rc, rs, ra))
                    print(f"raw cmd=0x{rc:02X} srv={rs} ang={ra}", flush=True)

                elif t == "cal":
                    # ★ 逐舵机标定。sub 对应固件 DBG_CAL 的子命令号：
                    #   1/2/3/4 = 微调 +5/+1/-1/-5 tick
                    #   10/11/12 = 标记 t0 / t90 / t180
                    #   13 = 反向  |  22 = 存 Flash  |  23 = 打印全部
                    #   24 = 读回  |  25 = 恢复默认
                    try:
                        cid = int(o.get("id", -1))
                        sub = int(o.get("sub", 0))
                        # ★ 带 tick 字段就是"直接跳到这个 tick"：直接用 tick 值顶替 sub。
                        # 固件规则：dbg_angle >= 60 就是 jump，子命令只占 1~25，号段不重叠。
                        if o.get("tick") is not None:
                            sub = max(60, min(700, int(o["tick"])))
                    except (TypeError, ValueError):
                        continue
                    if not (0 <= cid <= 17) and not (22 <= sub <= 25):
                        if ws:
                            ws.broadcast({"t": "err", "msg": f"cal id 越界 {cid}"})
                        continue
                    emit(dbg_pack(DBG_CAL, cid, sub))
                    dbg_state.update(dbg=1, at=time.time())

                elif t == "ping":
                    # 只在已经接管时续命。没接管就别发 0x02 包 ——
                    # 固件收到任何 0x02 都会进调试模式并 Arm。
                    if dbg_state["dbg"]:
                        emit(dbg_pack(DBG_PING))
                        dbg_state.update(at=time.time())

                elif t == "stop":
                    # 急停：不看 dbg_state，任何时候都发。固件收到就锁住不动。
                    emit(dbg_pack(DBG_STOP))
                    dbg_state.update(dbg=1, at=time.time())

                elif t == "pad":
                    # 网页把浏览器 Gamepad API 读到的摇杆量转过来。
                    # Windows 的 XInput 认不出这只手柄（给的全 0），
                    # 浏览器的 Gamepad API 却读得到，所以走这条路。
                    try:
                        vx = int(o.get("vx", 0))
                        vy = int(o.get("vy", 0))
                        om = int(o.get("w", 0))
                        bh = int(o.get("h", 0))
                        gt = int(o.get("gait", 0))
                        sp = int(o.get("speed", 200))
                        fl = int(o.get("flags", 0))
                    except (TypeError, ValueError):
                        continue
                    PAD_WS_AT[0] = time.time()
                    PAD_SEQ[0] = (PAD_SEQ[0] + 1) & 0xFF
                    emit(pack(PAD_SEQ[0], vx, vy, om, bh, sp, gt, fl))

                elif t == "exit":
                    emit(dbg_pack(DBG_EXIT))
                    dbg_state.update(dbg=0, srv=-1, ang=0, at=time.time())

                elif t == "state":
                    if ws:
                        ws.broadcast({"t": "state", **dbg_state})

            # 调试台正接管串口：别再灌 50Hz 手柄包，把带宽让给调试命令
            if dbg_state["dbg"] and (time.time() - dbg_state["at"]) < WS_IDLE:
                now = time.time()
                if ws and ws.n_clients and (now - dbg_bc[0]) > 1.0:
                    dbg_bc[0] = now          # 1Hz 心跳，不再每条命令回 15 遍
                    ws.broadcast({"t": "state", "dbg": dbg_state["dbg"],
                                  "srv": dbg_state["srv"],
                                  "ang": dbg_state["ang"]})
                next_t = time.perf_counter() + period
                time.sleep(period)
                continue

            if a.mock:
                _last_pad[0] = time.time()
                ph = (time.time() - t0) * 1.2
                lx, ly = 0.55 * math.sin(ph), -0.55 * math.cos(ph)
                rx, ry = 0.35 * math.sin(ph * 0.7), 0.3 * math.sin(ph * 0.4)
                lt, rt = 0.0, 0.0
                btn = 0
                # 每 2 秒模拟一次按住 A（验证 STOP 包能发出去）
                if int(ph * 2.5) % 5 == 0 and (ph * 2.5) % 1 < 0.2:
                    btn |= BTN_A
            else:
                st = _STATE()
                r = xi.XInputGetState(0, ctypes.byref(st))
                if r != 0:
                    # 手柄掉了。
                    # ★ 但如果网页在送摇杆（PAD_WS_AT 新鲜），说明输入源是
                    #   浏览器 Gamepad API，不是 XInput —— 这台机器的 GeniTech
                    #   虚拟手柄在 XInput 里恒为 ERROR_DEVICE_NOT_CONNECTED。
                    #   此时再每 200ms 发一个 F_STOP，会把网页的摇杆整段压死，
                    #   表现就是「舵机调试能动、控制台点前进没反应」。
                    if (time.time() - PAD_WS_AT[0]) < 0.5:
                        _last_pad[0] = time.time()
                        next_t = time.perf_counter() + period
                        remain = next_t - time.perf_counter()
                        if remain > 0.004:
                            time.sleep(remain - 0.003)
                        continue
                    emit(pack(seq, flags=F_STOP, speed=0))
                    seq = (seq + 1) & 0xFF
                    if not a.quiet and time.time() - last_print > 1.0:
                        print("\r手柄断开，正在等重连…" + " " * 30, end="")
                        last_print = time.time()
                    time.sleep(0.2)
                    continue
                _last_pad[0] = time.time()
                g = st.Gamepad
                lx = g.sThumbLX / 32767.0
                ly = g.sThumbLY / 32767.0
                rx = g.sThumbRX / 32767.0
                ry = g.sThumbRY / 32767.0
                lt = g.bLeftTrigger / 255.0
                rt = g.bRightTrigger / 255.0
                btn = g.wButtons

            # ── 按键边沿检测 ──
            lb = bool(btn & BTN_LB); rb = bool(btn & BTN_RB); aBtn = bool(btn & BTN_A)
            flags = 0
            if (lb and not prev_lb) or (rb and not prev_rb):
                gait = GAIT_RIPPLE if gait == GAIT_TRIPOD else GAIT_TRIPOD
                flags |= F_GAIT
            if btn & BTN_BACK:
                flags |= F_HOME

            # 急停：按住 A 就一直急停，松开自动恢复
            if aBtn:
                flags |= F_STOP

            # ★ X 键：停止迈步，六腿归位撑起身体（站姿 STAND）
            #   和 A 的区别：A 是急停（保住当前姿势、丢控制权），
            #   X 是主动回站姿（腿归到 X0/Y0 支撑位，机身抬到 GAIT_Z_STAND）
            xBtn = bool(btn & BTN_X)
            if xBtn:
                flags |= F_STAND

            prev_lb, prev_rb = lb, rb

            # ── 速度：只算一个「速度字节」，不乘到摇杆上 ──
            #   ★ 以前这里把 speed_f 乘进 vx/vy/omega，固件又乘一次，
            #     等于乘了两遍，满推只有一半步幅。现在步幅缩放全部交给固件。
            if btn & BTN_UP:
                speed = min(255, speed + 3)
            if btn & BTN_DOWN:
                speed = max(0, speed - 3)

            speed_eff = speed * (1.0 - 0.5 * lt)        # LT 压一半 -> 速度减半（精细微调）
            speed_byte = min(255, int(speed_eff + 90 * rt))   # RT 临时加速

            # ── 映射到协议：摇杆只反映「推了多少」，-1..+1 ──
            #   ★ XInput 的 sThumbLY 推上为「正」，所以不取反 → 推上 = 前进
            vx    = to_i16(curve(ly))
            #   ★ 2026-12-06 实测：推左摇杆往左，车却往右 —— 固件 gait_lat
            #     的符号和这里相反。取负纠正；前端按键那边在 padNow 里同样取负。
            vy    = to_i16(-curve(lx))
            omega = to_i16(curve(rx))
            body  = to_i16(-curve(ry))

            if flags & (F_STOP | F_STAND):
                vx = vy = omega = 0

            pkt = pack(seq, vx, vy, omega, body,
                       speed_byte,
                       gait, flags)
            # ★ 网页在送摇杆时，别再发 XInput 的包。
            #   这只手柄在 XInput 里全是 0，50Hz 灌零会把网页的摇杆覆盖掉。
            if (time.time() - PAD_WS_AT[0]) > 0.5:
                emit(pkt)
            seq = (seq + 1) & 0xFF
            pkt_count += 1

            if not a.quiet and time.time() - last_print > 0.1:
                last_print = time.time()
                gname = "三角" if gait == GAIT_TRIPOD else "波纹"
                stop = ""
                if flags & F_STOP:   stop = "  【急停】"
                if flags & F_STAND:  stop = "  【站立撑起】"
                if flags & F_STAND and flags & F_STOP: stop = "  【急停】"
                print(f"\r  {pkt.hex(' ')}  vx{vx:+6d} vy{vy:+6d} ω{omega:+6d} "
                      f"h{body:+6d} spd{speed_byte:3d} {gname}{stop}   "
                      f"tx{pkt_count:6d}", end="")

            # 定周期：sleep 到接近目标，再 spin 补齐最后几毫秒
            # （Windows 的 sleep 精度不够，纯 sleep 只能跑到 ~29Hz）
            next_t += period
            remain = next_t - time.perf_counter()
            if remain > 0.004:
                time.sleep(remain - 0.003)
            while time.perf_counter() < next_t:
                pass
            if time.perf_counter() - next_t > 0.2:      # 落后太多就重基准
                next_t = time.perf_counter()

    except KeyboardInterrupt:
        print("\n\n退出中，补发急停包…")
        if ws:
            ws.broadcast({"t": "bye"})
            ws.stop()
        for _ in range(5):
            emit(pack(seq, flags=F_STOP, speed=0))
            seq = (seq + 1) & 0xFF
            time.sleep(0.02)
        print(f"共发送 {pkt_count} 包")
        if ser_box[0] is not None:
            try: ser_box[0].close()
            except Exception: pass
        if winmm:
            try: winmm.timeEndPeriod(1)
            except Exception: pass


if __name__ == "__main__":
    main()
