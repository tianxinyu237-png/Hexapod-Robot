# -*- mode: python ; coding: utf-8 -*-
"""六足机器人调试台 —— 单文件打包配置

    pyinstaller hexapod.spec --noconfirm

产物：dist/六足调试台.exe

要点：
1. frontend/dist 是 next build 的静态产物，必须整个塞进来，
   运行时按 sys._MEIPASS/frontend/dist 拼回路径（见 launcher.py 的 WEB_ROOT）。
2. bridge/ 和 tools/ 下的模块是动态 import 的（run_child 里），
   静态分析可能漏，所以 hiddenimports 全部显式列出。
3. pathex 指向这两个目录，让 PyInstaller 能顺着
   pc_pad_bridge.py 里的 `from protocol import ...` 找到同目录模块。
"""
from pathlib import Path

ROOT = Path(SPECPATH).parent             # .../hexapod-web（spec 放在 launcher/ 下）
BRIDGE = ROOT / "bridge"
TOOLS = ROOT / "tools"
FRONT = ROOT / "frontend" / "dist"

if not FRONT.is_dir():
    raise SystemExit(f"缺少前端产物：{FRONT}\n先在该目录跑 next build")


def _py_only(d, sub):
    """只收目录下第一层的 .py，跳过 .bak-*/__pycache__/日志。

    ★ 为什么非打不可：launcher 的 _spawn() 把子进程的 cwd 设成
      _MEIPASS/bridge 或 _MEIPASS/tools。hiddenimports 只把代码塞进
      exe 的归档里，磁盘上并没有这两个目录 —— Popen(cwd=不存在) 会
      直接抛 WinError 267「目录名不存在」，bridge 和 camera 同时起不来。
    """
    return [(str(p), sub) for p in sorted(d.glob("*.py"))]


a = Analysis(
    ["launcher.py"],
    pathex=[str(BRIDGE), str(TOOLS)],
    binaries=[],
    datas=[
        (str(FRONT), "frontend/dist"),
        # ★ 配网页：就是固件里那份 HTML，由静态服务代理 /api/* 到机器人
        (str(ROOT / "launcher" / "wifi.html"), "launcher"),
        # ★ bridge / tools 必须落盘（见上面 _py_only 的说明）：子进程 cwd 指着它们
        *_py_only(BRIDGE, "bridge"),
        *_py_only(TOOLS, "tools"),
    ],
    hiddenimports=[
        "pc_pad_bridge", "protocol", "portutil", "ws_debug", "discover",
        "udp_camera_viewer",
        # ★ 启动器自己要用它扫 CH340 口（串口号会变，写死必挂）
        "serial.tools.list_ports",
    ],
    hookspath=[],
    runtime_hooks=[],
    excludes=["tkinter", "matplotlib", "numpy", "PIL", "pytest"],
    noarchive=False,
)
pyz = PYZ(a.pure)

exe = EXE(
    pyz,
    a.scripts,
    a.binaries,
    a.datas,
    [],
    name="六足调试台",
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=False,
    console=False,          # 窗口程序，不弹黑框
    # 窗口模式下未捕获异常不弹窗（run_child 里已经自己写日志了）
    disable_windowed_traceback=True,
    icon=None,
)
