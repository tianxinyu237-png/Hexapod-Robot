"""
六足机器人 · 控制台 (M4 Launcher)

一个窗口把整条链路摊开：
    页面 → 桥 → 串口 → 板子   （主控链路）
    相机 / 手柄                （两条旁路）

六个灯全绿 = 可以下指令。哪个红，就照着那盏灯去查，不用再猜。

灯的来源刻意分开：
    · 网页 / 相机  → 直接 HTTP 探（不依赖桥）
    · 桥 / 串口 / 板子 / 手柄 → 连 bridge 的 WebSocket 读 link 消息
      这样「桥活着但串口没插」和「桥根本没起」能区分开。
"""
from __future__ import annotations

import ctypes
import datetime
import functools
import http.server
import json
import os
import socket
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path

from PySide6.QtCore import QTimer, QUrl, Qt, Signal
from PySide6.QtNetwork import QAbstractSocket
from PySide6.QtGui import QColor, QFont, QTextCursor
from PySide6.QtWebSockets import QWebSocket
from PySide6.QtWidgets import (
    QInputDialog,
    QApplication,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPlainTextEdit,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

# ───────────────────────── 路径与端口 ─────────────────────────
# ★ 打包前后「项目根」在哪，算法不一样：
#   源码跑：launcher.py 在 hexapod-web/launcher/ 下，根是它的上一级
#   打包后：onefile 会把资源解到临时目录 sys._MEIPASS，launcher.py 的 __file__
#           指向那里，路径全是假的 —— 必须用 _MEIPASS 当根
if getattr(sys, "frozen", False):
    BASE = Path(sys._MEIPASS)              # noqa: SLF001  PyInstaller 约定
else:
    BASE = Path(__file__).resolve().parent.parent
HERE = BASE / "launcher"
BRIDGE_DIR = BASE / "bridge"
TOOLS_DIR = BASE / "tools"
# ★ M5：前端已打成静态文件（next build && output:'export'）。
#   输出目录是 dist/ 不是 Next 默认的 out/ —— 见 next.config.mjs 里的说明：
#   那台机器上 out/ 被内核句柄钉住，build 会 EBUSY，所以换了名。
WEB_ROOT = BASE / "frontend" / "dist"
PYTHON = sys.executable
FROZEN = getattr(sys, "frozen", False)   # PyInstaller 打包后为 True

# ★ runtime.json 是 bridge 和界面之间的「事实来源」。
#   打包后 _MEIPASS 是临时目录，每次启动换一个 —— 写在那儿等于没写。
#   所以统一落到 exe 旁边；源码模式就是项目根。
APP_DIR = Path(sys.executable).parent if FROZEN else BASE
RUNTIME_JSON = APP_DIR / "runtime.json"

# ★ 机器人开热点配网时固定在这个地址（固件 netcfg_sta.c: s_ap_ip）。
#   /api/* 全部代理到这儿 —— 电脑没连机器人热点时它必然连不上，属正常。
ROBOT_AP = "http://192.168.4.1"

WEB_PORT_START = 3002          # 静态站端口，被占自动顺延
WEB_PORT_COUNT = 10
# ★ 相机网页端口：以前写死 8080 探活，但接收端自己会自愈到 8081/8082，
#   于是「相机明明活着、灯却是红的」。现在改成扫一遍范围，谁应就是谁。
CAM_PORT_START = 8080
CAM_PORT_COUNT = 30
WS_PORTS = list(range(8765, 8775))   # 端口自愈：8765 被占会顺延

OK, BAD, IDLE = "#2bd6a0", "#e5484d", "#6b7280"


# ───────────────────────── 探测小工具 ─────────────────────────
def http_up(url: str, timeout: float = 1.2) -> bool:
    try:
        with urllib.request.urlopen(url, timeout=timeout) as r:
            return r.status < 500
    except Exception:
        return False


def tcp_up(port: int, host: str = "127.0.0.1", timeout: float = 0.6) -> bool:
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except Exception:
        return False


def find_cam_port(start: int = CAM_PORT_START, count: int = CAM_PORT_COUNT) -> int | None:
    """扫 8080~8109，找到真正的相机接收端。

    ★ 不能只看「HTTP 200」—— 别的程序（另一个 MJPEG 服务、某个后台）
      占着 8080 时，对任意路径都可能回 200，于是认错人、打开别人的页面。
      必须认 /stats 返回的字段：相机接收端的 stats 里一定有 frames 和 packets。
    """
    for p in range(start, start + count):
        try:
            with urllib.request.urlopen(
                f"http://127.0.0.1:{p}/stats", timeout=0.35
            ) as r:
                d = json.loads(r.read().decode("utf-8", "replace"))
            if isinstance(d, dict) and "frames" in d and "packets" in d:
                return p
        except Exception:
            continue
    return None



def find_serial_port() -> str | None:
    """扫 CH340 / CP210x / FTDI，返回第一个串口名。

    ★ 主控板的串口号不固定：换 USB 口、重插、板子自己复位都会重新分配
      （实测 COM17 → COM18 就变过一次）。写死端口 = 每次插拔都要改代码。
    ★ 给了 --serial，bridge 就走串口直连 STM32，不再依赖 ESP32 的 WiFi；
      扫不到时返回 None，让 bridge 退回 UDP 自动发现，不会把人挡死。
    """
    try:
        from serial.tools import list_ports
    except Exception:
        return None
    for p in list_ports.comports():
        desc = f"{p.description or ''} {p.manufacturer or ''}".lower()
        if any(k in desc for k in ("ch340", "cp210", "ftdi", "usb-serial", "usb serial")):
            return p.device
    return None


def find_ws_port() -> int | None:
    """扫 8765~8774，哪个能 TCP 连上就是它。"""
    for p in WS_PORTS:
        if tcp_up(p, timeout=0.25):
            return p
    return None


_XINPUT_READY = None


def pad_present() -> bool:
    """直接问 XInput 槽位 0。找不到 xinput DLL 就当没有。"""
    global _XINPUT_READY
    if _XINPUT_READY is False:
        return False
    try:
        xi = ctypes.WinDLL("xinput1_4.dll")
    except Exception:
        try:
            xi = ctypes.WinDLL("XInput1_3.dll")
        except Exception:
            _XINPUT_READY = False
            return False
    _XINPUT_READY = True

    class _PAD(ctypes.Structure):
        _fields_ = [
            ("wButtons", ctypes.c_ushort),
            ("bLeftTrigger", ctypes.c_ubyte),
            ("bRightTrigger", ctypes.c_ubyte),
            ("sThumbLX", ctypes.c_short),
            ("sThumbLY", ctypes.c_short),
            ("sThumbRX", ctypes.c_short),
            ("sThumbRY", ctypes.c_short),
        ]

    class _STATE(ctypes.Structure):
        _fields_ = [
            ("dwPacketNumber", ctypes.c_ulong),
            ("Gamepad", _PAD),
        ]

    try:
        st = _STATE()
        return xi.XInputGetState(0, ctypes.byref(st)) == 0
    except Exception:
        return False


def child_cmd(kind: str, extra: list[str] | None = None) -> list[str]:
    """拼出「起某个后端」的命令行。

    ★ 打包后整个产品只有一个 exe，bridge / camera 都由它自己带起：
      六足调试台.exe --run bridge      →  跑桥接
      六足调试台.exe --run camera      →  跑摄像头接收
    源码模式则还是老老实实用 python 跑脚本，便于调试。
    extra 里的参数原样接在后面，由后端自己的 argparse 解析。
    """
    extra = extra or []
    if FROZEN:
        return [sys.executable, "--run", kind] + extra
    script = "pc_pad_bridge.py" if kind == "bridge" else "udp_camera_viewer.py"
    d = BRIDGE_DIR if kind == "bridge" else TOOLS_DIR
    return [sys.executable, "-u", str(d / script)] + extra


def run_child(kind: str) -> None:
    """打包后 exe 以子命令方式被自己调用时走这里。"""
    # ★ 打包成窗口程序（--noconsole）后 sys.stdout 可能是 None，
    #   而 bridge / camera 里全是 print，一句 print 就 AttributeError 崩掉。
    #   这里兜个底：没有 stdout 就丢到 devnull。
    if sys.stdout is None:
        sys.stdout = open(os.devnull, "w", encoding="utf-8", errors="replace")
    if sys.stderr is None:
        sys.stderr = open(os.devnull, "w", encoding="utf-8", errors="replace")

    d = BRIDGE_DIR if kind == "bridge" else TOOLS_DIR
    if str(d) not in sys.path:
        sys.path.insert(0, str(d))

    # ★ 把 "exe --run bridge --mock --port 8899" 里的 "--run bridge" 摘掉再把
    #   剩下的参数交给后端自己的 argparse —— 否则它会报 unrecognized arguments。
    i = sys.argv.index("--run")
    sys.argv = [f"{kind}.py"] + sys.argv[i + 2:]

    try:
        if kind == "bridge":
            import pc_pad_bridge
            pc_pad_bridge.main()
        else:
            import udp_camera_viewer
            udp_camera_viewer.main()
    except KeyboardInterrupt:
        pass
    except SystemExit:
        raise
    except Exception:
        # ★ 打包成窗口程序时，未捕获的异常会被 PyInstaller 弹成一个
        #   "Failed to execute script" 的窗口 —— 用户看不懂，也复制不出来。
        #   而真正该看到它的是我：所以落到 exe 旁边的日志里。
        #   典型触发：摄像头/桥的端口已被别的实例占着（WinError 10048），
        #   这在开发时天天发生，不该当成崩溃。
        import traceback
        root = Path(sys.executable).parent if FROZEN else BASE
        try:
            with open(root / f"{kind}-crash.log", "a", encoding="utf-8") as f:
                f.write(f"\n===== {datetime.datetime.now():%Y-%m-%d %H:%M:%S} =====\n")
                f.write(traceback.format_exc())
        except Exception:
            pass
        sys.exit(1)


# ───────────────────────── 静态站 ─────────────────────────
class _QuietHandler(http.server.SimpleHTTPRequestHandler):
    """默认的 SimpleHTTPRequestHandler 每来一个请求就往 stderr 吐一行，
    调试台里会刷屏。这里把日志吞掉，只留错误。"""

    def log_message(self, fmt, *args):  # noqa: A003
        pass

    def do_GET(self):  # noqa: N802
        """★ 两条转发规则：

        1. /runtime.json —— bridge 每次启动会把「实际用的端口 / 机器人 IP」写进
           runtime.json，但它不在静态站目录里，前端 fetch 会 404。这里转一份，
           前端就能拿到权威值，不用再从 8765 盲试。

        2. /wifi 与 /api/* —— 配网页。页面本身是固件里那份（launcher/wifi.html），
           它用相对路径 fetch('/api/scan')；这里把 /api/* 代理到机器人的
           192.168.4.1，浏览器看到的就是同源请求，绕掉 CORS。
        """
        pure = self.path.split("?")[0]

        if pure == "/runtime.json":
            p = RUNTIME_JSON
            try:
                body = p.read_bytes() if p.is_file() else b'{"ws_port":null}'
            except OSError:
                body = b'{"ws_port":null}'
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)
            return

        if pure in ("/wifi", "/wifi/"):
            p = HERE / "wifi.html"
            try:
                body = p.read_bytes()
            except OSError:
                body = "<h1>wifi.html 没打包进来</h1>".encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)
            return

        if pure.startswith("/api/"):
            self._proxy("GET")
            return

        super().do_GET()

    def do_POST(self):  # noqa: N802
        if self.path.split("?")[0].startswith("/api/"):
            self._proxy("POST")
            return
        self.send_error(405)

    def _proxy(self, method):  # noqa: N802
        """把 /api/* 转给机器人的配网页（192.168.4.1）。

        连不上是常态而不是故障 —— 十有八九是电脑没连机器人的热点。
        这时直接回 502 + 一个 JSON，让页面显示「没连上机器人」，
        别让浏览器干等到超时。
        """
        body = None
        if method == "POST":
            try:
                n = int(self.headers.get("Content-Length") or 0)
            except ValueError:
                n = 0
            body = self.rfile.read(n) if n > 0 else b""

        req = urllib.request.Request(ROBOT_AP + self.path, data=body, method=method)
        req.add_header(
            "Content-Type",
            self.headers.get("Content-Type") or "application/x-www-form-urlencoded",
        )
        try:
            with urllib.request.urlopen(req, timeout=3) as f:
                data, code = f.read(), f.status
        except urllib.error.HTTPError as e:
            data, code = e.read(), e.code
        except Exception as e:  # URLError / timeout / socket 各种
            data = json.dumps(
                {"ok": False, "err": "robot_offline", "detail": str(e)},
                ensure_ascii=False,
            ).encode("utf-8")
            code = 502

        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)


class _ExclusiveHTTPServer(http.server.ThreadingHTTPServer):
    """★ Windows 上 allow_reuse_address 是个陷阱。

    它对应 SO_REUSEADDR，在 Windows 下语义是「允许别的进程再绑同一个端口」，
    不是 Linux 那种只复用 TIME_WAIT。于是两个进程能同时 LISTENING 在同一端口，
    请求落到谁手里完全看运气 —— 表现为「页面时好时坏」「改了不生效」。

    这里置 False：端口真被占就直接 OSError，交给下面的循环顺延到下一个。
    """

    allow_reuse_address = False


class StaticServer:
    """把 frontend/out 里的静态文件挂到本机 HTTP 上。

    ★ 端口自愈：3002 被占就 3003、3004……和 bridge 那套一个思路 ——
      用户不该为了「端口被占用」去改任何东西。
    """

    def __init__(self, root: Path):
        self.root = root
        self.httpd: http.server.ThreadingHTTPServer | None = None
        self.port: int | None = None
        self._thread: threading.Thread | None = None

    def start(self) -> int | None:
        if self.httpd is not None:
            return self.port
        if not self.root.is_dir():
            return None
        handler = functools.partial(_QuietHandler, directory=str(self.root))
        for i in range(WEB_PORT_COUNT):
            p = WEB_PORT_START + i
            try:
                self.httpd = _ExclusiveHTTPServer(("127.0.0.1", p), handler)
            except OSError:
                continue
            self.port = p
            self._thread = threading.Thread(
                target=self.httpd.serve_forever, daemon=True
            )
            self._thread.start()
            return p
        return None

    def stop(self) -> None:
        if self.httpd is not None:
            try:
                self.httpd.shutdown()
                self.httpd.server_close()
            except Exception:
                pass
        self.httpd = None
        self.port = None

    @property
    def url(self) -> str:
        return f"http://127.0.0.1:{self.port}/" if self.port else ""


# ───────────────────────── 一个灯 ─────────────────────────
class Lamp(QFrame):
    clicked = Signal()          # 可点的灯用它传「用户点了这一格」

    def __init__(self, title: str, hint: str = "", clickable: bool = False):
        super().__init__()
        self.setObjectName("lamp")
        self.hint = hint
        self._clickable = clickable
        if clickable:
            self.setCursor(Qt.PointingHandCursor)
            self.setToolTip("点一下可以改这一项的设置")
        self._lay = QVBoxLayout(self)
        self._lay.setContentsMargins(8, 6, 8, 6)
        self._lay.setSpacing(2)

        self._dot = QLabel("●")
        self._dot.setAlignment(Qt.AlignCenter)
        f = QFont()
        f.setPointSize(15)
        self._dot.setFont(f)

        self._name = QLabel(title)
        self._name.setAlignment(Qt.AlignCenter)
        nf = QFont()
        nf.setPointSize(8)
        self._name.setFont(nf)

        self._sub = QLabel("")
        self._sub.setAlignment(Qt.AlignCenter)
        sf = QFont()
        sf.setPointSize(7)
        self._sub.setFont(sf)

        self._lay.addWidget(self._dot)
        self._lay.addWidget(self._name)
        self._lay.addWidget(self._sub)
        self.set_state(None, "")

    def set_state(self, on: bool | None, sub: str = "") -> None:
        if on is None:
            color, txt = IDLE, "未启动"
        elif on:
            color, txt = OK, "正常"
        else:
            color, txt = BAD, "不通"
        self._dot.setStyleSheet(f"color:{color};")
        self._name.setStyleSheet(f"color:{color};")
        self._sub.setText(sub or txt)
        self._sub.setStyleSheet(f"color:{color}AA;")

    def mousePressEvent(self, e) -> None:
        if self._clickable and e.button() == Qt.LeftButton:
            self.clicked.emit()
        super().mousePressEvent(e)


# ───────────────────────── 主窗口 ─────────────────────────
class Launcher(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("六足机器人 · 控制台")
        self.resize(560, 620)
        self._procs: dict[str, subprocess.Popen] = {}
        self._ws_port: int | None = None
        self._link: dict = {}
        self.cam_port: int = CAM_PORT_START      # 相机网页端口（可改）
        self._last_cam_port: int | None = None   # 上次探到的实际端口
        self.static = StaticServer(WEB_ROOT)

        self._ws = QWebSocket()
        self._ws.connected.connect(self._on_ws_open)
        self._ws.disconnected.connect(self._on_ws_close)
        self._ws.textMessageReceived.connect(self._on_ws_msg)

        self._build_ui()
        self._apply_style()

        self._timer = QTimer(self)
        self._timer.timeout.connect(self._tick)
        self._timer.start(1500)

        self._ws_timer = QTimer(self)
        self._ws_timer.timeout.connect(self._try_ws)
        self._ws_timer.start(2500)

        # ★ 静态页面启动即托管，不用等用户点「启动全部」。
        #   它是本进程内的一个线程，没有副作用；早点起来，用户双击完
        #   直接点「打开网页」就能用，不会先看到一盏红的最上面那盏灯。
        QTimer.singleShot(0, self._autostart_static)

    def _autostart_static(self) -> None:
        p = self.static.start()
        if p:
            self.say(f"页面已托管 :{p}")
        else:
            self.say(f"页面托管失败：{WEB_ROOT} 不可用")

    # ── UI ──
    def _build_ui(self) -> None:
        root = QWidget()
        self.setCentralWidget(root)
        v = QVBoxLayout(root)
        v.setContentsMargins(16, 14, 16, 14)
        v.setSpacing(12)

        title = QLabel("六足机器人 · 控制台")
        tf = QFont()
        tf.setPointSize(14)
        tf.setBold(True)
        title.setFont(tf)
        v.addWidget(title)

        tip = QLabel("六灯全绿才能下指令；哪盏红就照着查哪一环")
        tip.setStyleSheet(f"color:{IDLE};")
        v.addWidget(tip)

        # 六灯
        grid = QGridLayout()
        grid.setSpacing(6)
        self.lamps = {
            "web": Lamp("页面", "3000"),
            "bridge": Lamp("桥", "WS"),
            "serial": Lamp("串口", "COM"),
            "board": Lamp("板子", "UDP"),
            "cam": Lamp("相机", str(self.cam_port), clickable=True),
            "pad": Lamp("手柄", "XInput"),
        }
        # ★ 点「相机」那盏灯 = 改端口。放灯上而不是加按钮，
        #   是因为按钮行已经 5 个了，再多挤成一排看不清。
        self.lamps["cam"].clicked.connect(self.set_cam_port)
        for i, key in enumerate(
            ["web", "bridge", "serial", "board", "cam", "pad"]
        ):
            grid.addWidget(self.lamps[key], 0, i)
        gw = QWidget()
        gw.setLayout(grid)
        v.addWidget(gw)

        # 按钮
        row = QHBoxLayout()
        self.btn_start = QPushButton("启动全部")
        self.btn_start.clicked.connect(self.start_all)
        self.btn_stop = QPushButton("停止全部")
        self.btn_stop.clicked.connect(self.stop_all)
        self.btn_web = QPushButton("打开网页")
        self.btn_web.clicked.connect(self.open_web)
        self.btn_cam = QPushButton("看画面")
        self.btn_cam.clicked.connect(self.open_camera)
        self.btn_wifi = QPushButton("WiFi 设置")
        self.btn_wifi.clicked.connect(self.open_wifi)
        for b in (
            self.btn_start, self.btn_stop, self.btn_web,
            self.btn_cam, self.btn_wifi,
        ):
            b.setMinimumHeight(34)
            row.addWidget(b)
        v.addLayout(row)

        # 日志
        lab = QLabel("日志")
        lab.setStyleSheet(f"color:{IDLE};")
        v.addWidget(lab)
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMinimumHeight(200)
        v.addWidget(self.log, 1)

    def _apply_style(self) -> None:
        self.setStyleSheet(
            f"""
            QMainWindow, QWidget {{ background:#12141a; color:#e6e8ee; }}
            QLabel {{ color:#e6e8ee; }}
            QFrame#lamp {{
                background:#1a1d25; border:1px solid #262a35; border-radius:8px;
            }}
            QPushButton {{
                background:#1f2430; color:#e6e8ee; border:1px solid #2f3646;
                border-radius:7px; padding:6px 14px; font-size:12px;
            }}
            QPushButton:hover {{ background:#28303e; border-color:{OK}; }}
            QPushButton:pressed {{ background:#161a22; }}
            QPlainTextEdit {{
                background:#0e1015; border:1px solid #262a35; border-radius:8px;
                color:#9aa4b8; font-family:Consolas,monospace; font-size:11px;
            }}
            """
        )

    # ── 日志 ──
    def say(self, msg: str) -> None:
        self.log.appendPlainText(f"{time.strftime('%H:%M:%S')}  {msg}")
        self.log.moveCursor(QTextCursor.End)

    # ── WebSocket ──
    def _try_ws(self) -> None:
        if self._ws.state() == QAbstractSocket.SocketState.ConnectedState:
            return
        p = find_ws_port()
        if p is None:
            if self._ws_port is not None:
                self._ws_port = None
            self.lamps["bridge"].set_state(False, "")
            self.lamps["serial"].set_state(False, "")
            self.lamps["board"].set_state(False, "")
            self.lamps["pad"].set_state(False, "")
            return
        if p != self._ws_port:
            self._ws_port = p
            self._ws.open(QUrl(f"ws://127.0.0.1:{p}"))
        else:
            self._ws.open(QUrl(f"ws://127.0.0.1:{p}"))

    def _on_ws_open(self) -> None:
        self.lamps["bridge"].set_state(True, f":{self._ws_port}")
        self.say(f"已连上 bridge :{self._ws_port}")

    def _on_ws_close(self) -> None:
        self.lamps["bridge"].set_state(False, "")

    def _on_ws_msg(self, text: str) -> None:
        try:
            d = json.loads(text)
        except Exception:
            return
        if d.get("t") != "link":
            return
        self._link = d
        self.lamps["serial"].set_state(bool(d.get("serial")), d.get("port") or "")
        self.lamps["board"].set_state(bool(d.get("board")), "")
        self.lamps["pad"].set_state(bool(d.get("pad")), "")

    # ── 定时探活 ──
    def _tick(self) -> None:
        self.lamps["web"].set_state(
            http_up(self.static.url) if self.static.port else False,
            str(self.static.port) if self.static.port else "",
        )
        # ★ 相机灯：只探「已知端口」，不做全范围扫描。
        #   扫 30 个端口 × 0.35s 超时 = 全不通时卡 UI 十秒。
        #   全范围扫描只在用户点「看画面」时做。
        #   而且必须走 find_cam_port（认 /stats 字段），
        #   否则别的程序占着 8080 时会被当成相机。
        cands = []
        for c in (self._last_cam_port, self.cam_port):
            if c and c not in cands:
                cands.append(c)
        hit = None
        for c in cands:
            if find_cam_port(c, 1) is not None:
                hit = c
                break
        if hit is not None:
            self._last_cam_port = hit
            self.lamps["cam"].set_state(True, f":{hit}")
        else:
            self._last_cam_port = None
            self.lamps["cam"].set_state(False, str(self.cam_port))
        if self._ws.state() != QAbstractSocket.SocketState.ConnectedState:
            self.lamps["pad"].set_state(pad_present(), "")
        for name, proc in list(self._procs.items()):
            if proc.poll() is not None:
                self._procs.pop(name, None)
                self.say(f"{name} 已退出（code={proc.returncode}）")

    # ── 进程控制 ──
    def _spawn(self, name: str, args: list[str], cwd: Path) -> None:
        if name in self._procs:
            self.say(f"{name} 已在运行")
            return
        # ★ 兜底：cwd 必须是个真实存在的目录，否则 Popen 直接 WinError 267
        #   （目录名不存在）。打包后 base 是 _MEIPASS，万一 spec 漏打
        #   bridge/ 或 tools/，这里退回 exe 旁边，子进程照样能 import ——
        #   代码在 exe 归档里，cwd 只是「工作目录」，不参与找模块。
        if not Path(cwd).is_dir():
            cwd = APP_DIR
            self.say(f"{name}：工作目录不存在，改用 {APP_DIR}")
        try:
            p = subprocess.Popen(
                args, cwd=str(cwd), creationflags=subprocess.CREATE_NO_WINDOW
            )
            self._procs[name] = p
            self.say(f"{name} 已启动 (pid={p.pid})")
        except Exception as e:
            self.say(f"{name} 启动失败：{e}")

    def start_all(self) -> None:
        # 前端是静态文件，本进程自己就托管了，不用起任何子进程
        if self.static.port is None:
            p = self.static.start()
            if p:
                self.say(f"页面已托管 :{p}（{WEB_ROOT}）")
            else:
                self.say(f"页面托管失败：{WEB_ROOT} 不存在或端口全占 —— 先跑一次 next build")

        # ★ 已经在跑的就复用，别硬起第二个。
        #   以前直接 _spawn，遇上端口已被占用的会起个立刻退出的进程，
        #   日志里刷「camera 已退出 (code=1)」，看着像出了故障，其实服务好好的。
        wp = find_ws_port()
        if wp is not None:
            self.say(f"bridge 已在跑 :{wp}，复用")
        else:
            # ★ 一定要带 --serial：不带的话 bridge 默认 --host auto，
            #   广播发现不到板子就回落到 127.0.0.1 —— 包全发给自己，
            #   「桥亮绿灯、机器人一动不动」。日志里看不出来，因为不报错。
            args = child_cmd("bridge")
            ser = find_serial_port()
            if ser:
                args += ["--serial", ser]
                self.say(f"串口直连主控：{ser}")
            else:
                self.say("没扫到 CH340 串口 —— bridge 走 UDP 自动发现（板子要在线）")
            self._spawn("bridge", args, BRIDGE_DIR)

        if find_cam_port() is not None:
            self.say("摄像头服务已在跑，复用")
        else:
            self._start_camera()

    def stop_all(self) -> None:
        for name, p in list(self._procs.items()):
            try:
                p.terminate()
                self.say(f"{name} 已停止")
            except Exception:
                pass
        self._procs.clear()

    # ── 相机 ──
    def _start_camera(self) -> None:
        """起相机接收端，参数里带上当前端口。"""
        self._spawn(
            "camera",
            child_cmd("camera", ["--http-port", str(self.cam_port)]),
            TOOLS_DIR,
        )

    def open_camera(self) -> None:
        """「看画面」：没跑就起，然后开浏览器。

        相机端口可能不是 8080 —— 接收端自己会顺延，所以先扫一遍
        找实际在跑的那个，找不到才按设置值起。
        """
        import webbrowser

        port = find_cam_port()
        if port is None:
            self.say(f"相机没在跑，按端口 {self.cam_port} 启动…")
            self._start_camera()
            # 给它 1.5 秒起来（UDP 绑定 + HTTP 监听都很快）
            for _ in range(15):
                time.sleep(0.1)
                port = find_cam_port()
                if port:
                    break
        if port is None:
            self.say("相机启动失败 —— 看日志里 camera 那行报什么错")
            return

        url = f"http://127.0.0.1:{port}"
        webbrowser.open(url)
        self.say(f"已打开画面：{url}")
        if not http_up(f"http://127.0.0.1:{port}/stats"):
            self.say("（页面开了但收不到帧 —— 机器人那边摄像头推流开了吗？）")

    def set_cam_port(self) -> None:
        """点「相机」那盏灯 → 改端口。"""
        port, ok = QInputDialog.getInt(
            self,
            "相机端口",
            "手机/浏览器看画面用这个端口。\n被占用会自动往后顺延，日志里会写实际用了哪个。",
            self.cam_port,
            1024,
            65535,
            1,
        )
        if not ok:
            return
        old = find_cam_port()
        self.cam_port = port
        self.lamps["cam"].hint = str(port)
        self.lamps["cam"].set_state(None, f"{port}")
        self.say(f"相机端口已设为 {port}")
        if old is not None:
            self.say("注意：相机正在跑，新端口要重启相机才生效（停止全部 → 看画面）")

    def open_wifi(self) -> None:
        """打开配网页。

        ★ 页面不是新写的：就是固件里那份（拷成了 launcher/wifi.html），
          它 fetch('/api/scan') 这类相对路径，由静态服务代理到 192.168.4.1。
          这样浏览器全程同源，不用给 ESP32 加 CORS 头。
        """
        import webbrowser

        if self.static.port is None:
            p = self.static.start()
            if p:
                self.say(f"页面已托管 :{p}")
        if not self.static.port:
            self.say("页面还没起来 —— 先点「启动全部」")
            return
        url = f"http://127.0.0.1:{self.static.port}/wifi"
        webbrowser.open(url)
        self.say(f"已打开 WiFi 设置：{url}")
        self.say("提示：要先连机器人开的热点（HEXAPOD-xxxx），不然扫不到 WiFi")

    def open_web(self) -> None:
        import webbrowser

        if self.static.port is None:
            p = self.static.start()
            if p:
                self.say(f"页面已托管 :{p}")
        if not self.static.port:
            self.say("页面还没起来 —— 先点「启动全部」")
            return
        webbrowser.open(self.static.url)
        self.say(f"已打开 {self.static.url}")

    def closeEvent(self, e) -> None:
        self.stop_all()
        self.static.stop()
        super().closeEvent(e)


def main() -> None:
    app = QApplication(sys.argv)
    w = Launcher()
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    # ★ 打包后整个产品只有一个 exe，bridge / camera 由它自己带起：
    #     六足调试台.exe --run bridge
    #     六足调试台.exe --run camera
    #   所以入口要先看有没有 --run，再决定是开界面还是跑后端。
    if "--run" in sys.argv:
        i = sys.argv.index("--run")
        if i + 1 < len(sys.argv):
            run_child(sys.argv[i + 1])
            sys.exit(0)
    main()
