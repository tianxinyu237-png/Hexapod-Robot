# Hexapod Robot · 18 自由度六足机器人全栈工程

从舵机时序到浏览器 3D 界面的一整套实现：**STM32F407 实时步态控制 + ESP32-S3 摄像头推流 + Web 网页调试台**（3D 姿态可视化 / 手柄遥控 / 在线调参 / 一键打包成桌面应用）。

![调试台预览](docs/img/preview.png)

---

## 这是什么

一只 18 自由度（六足 × 每足 3 关节）的六足机器人。仓库里是完整的三部分，代码总量约 **1.5 万行**：

| 部分 | 目录 | 规模 | 说明 |
|---|---|---:|---|
| STM32 固件 | `Core/` `MDK-ARM/` | 6,797 行 | 步态引擎、舵机驱动、IMU 平衡、调试协议 |
| ESP32-S3 | `espproject/` | 1,922 行 | 摄像头 MJPEG 推流、WiFi 配网、串口桥 |
| 网页调试台 | `web/` | 5,600+ 行 | Next.js + three.js 前端、Python 桥接、PySide6 启动器 |

> 固件那 6,797 行里有 2,346 行是 STM32CubeMX 生成的初始化代码，手写约 4,451 行。

---

## 系统架构

```
┌─────────────────── PC（Windows）───────────────────┐
│                                                     │
│   浏览器 ──HTTP──> Next.js 前端（three.js 3D 姿态）  │
│      │                     │                        │
│      │            WebSocket 8765                    │
│      │                     ▼                        │
│      └────────────> bridge（Python）                │
│                            │                        │
└────────────────────────────┼────────────────────────┘
                             │
                ┌────────────┴────────────┐
            串口 COMx                UDP 8888
        （CH340，直连）          （经 ESP32 转发）
                │                         │
                ▼                         ▼
        ┌───────────────┐        ┌────────────────┐
        │  STM32F407    │◄─UART─►│   ESP32-S3     │
        │  步态 / PID   │        │  WiFi + 摄像头 │
        └───────┬───────┘        └────────┬───────┘
                │ I2C ×2                   │ UDP 7777（MJPEG）
      ┌─────────┴─────────┐               │
      ▼                   ▼               ▼
  PCA9685 0x40       PCA9685 0x41   PC 接收端 :8080
 （左三条腿）        （右三条腿）
      │                   │
      └──── 18 × MG996R ──┘
```

**两条独立链路**：控制走串口（最稳、延迟最低）或 WiFi；视频走 UDP 单独一路，互不影响。

---

## 硬件清单

| 件 | 型号 | 数量 |
|---|---|---:|
| 主控 | STM32F407VET6 核心板 | 1 |
| 舵机 | MG996R（20kg·cm 金属齿） | 18 |
| 舵机驱动 | PCA9685 16 路 PWM（I2C 0x40 / 0x41） | 2 |
| 姿态传感器 | JY61P（串口 IMU） | 1 |
| 摄像头 | ESP32-S3 + OV5640 | 1 |
| 手柄 | 冰原狼 4（XInput） | 1 |
| 供电 | 12V 电池 + 5V/2A 降压 | 1 套 |

整机 BOM 约 **¥587**。

![BOM](docs/img/bom.png)

零件图鉴见 [`docs/img/parts/`](docs/img/parts/)（14 个 STL 零件逐一渲染）。

---

## 目录结构

```
Core/Src/          业务代码：leg_pca.c 舵机 / leg_gait.c 步态 / balance.c 平衡 …
Core/Inc/          对应头文件
MDK-ARM/           Keil 工程 hexapod_robot.uvprojx + 链接脚本
hexapod_robot.ioc  CubeMX 工程（重新生成 HAL 用这个）

espproject/        ESP32-S3 工程（ESP-IDF v5.3.1）
  main/            uart_bridge.c 串口桥 / main.c
  components/      CAMERA 推流 / NETCFG WiFi 配网

web/               网页调试台
  frontend/        Next.js 14 + three.js + tailwind
  bridge/          Python：串口/UDP 桥 + WebSocket 服务
  launcher/        PySide6 启动器（可 PyInstaller 打包成单个 exe）
  skeleton/        3D 拆解台（纯静态页，双击即可看零件爆炸图）
  tools/           ESP32 视频流接收端

docs/              说明书、BOM、图片
```

---

## 快速开始

### ① 网页调试台（不接硬件也能跑）

```bash
cd web/bridge
# 无板子自测：模拟 ESP32 接收端，验证 UDP 链路
双击 自测_不用板子.bat

# 接板子：
双击 启动遥控.bat
```

想看 3D 零件爆炸图（不用 Python、不用板子）：

```
双击 web/skeleton/启动拆解台.bat  → 浏览器打开 http://127.0.0.1:8123/index.html
```

### ② STM32 固件

本仓库**不含 ST 的 HAL 库**（`Drivers/`，1400+ 文件、53 MB）。恢复方式：

1. 用 STM32CubeMX 打开 `hexapod_robot.ioc`
2. 直接点 **GENERATE CODE**（配置已经存好，会重新生成 `Drivers/`）
3. 用 Keil MDK 打开 `MDK-ARM/hexapod_robot.uvprojx` 编译烧录

> 自己写的业务代码都在 `Core/Src` 和 `Core/Inc`，CubeMX 只覆盖 `main.c` 里 `USER CODE` 段之外的部分，改动不会丢。

### ③ ESP32-S3

```bash
cd espproject
idf.py set-target esp32s3
idf.py build
idf.py -p COMx flash monitor
```

首次需要配网：上电后连不上已存 WiFi 时，板子自己开热点 `HEXAPOD-xxxx`，手机连它 → 浏览器开 `192.168.4.1` → 选 WiFi 输密码。**凭据存在 ESP32 的 NVS 里，代码里没有任何明文密码。**

> `espproject/` 不含 `managed_components/`（ESP-IDF 组件管理器按 `dependencies.lock` 自动拉取）。

---

## 几个值得看的地方

**1. 两片 PCA9685 而不是一片**
一片只有 16 路，18 个舵机差两路。按「左三条腿 / 右三条腿」分成 `0x40` / `0x41`，左右各自连续寻址，步态代码里算通道号的逻辑才不会交叉错位。见 `Core/Src/leg_pca.c`。

**2. 三角步态 + 落地检测**
六足交替支撑，`leg_gait.c` 里按相位算摆动/支撑腿，配合 IMU 做坡度补偿。

**3. 调试台：一个 exe 带起所有后端**
`web/launcher/launcher.py` 用 PySide6 做控制台，「启动全部」时以 `--run bridge` / `--run camera` 的方式把自己重新拉起当子进程（`sys.executable` 复用，不用带第二个 Python）。踩过的坑：`hiddenimports` 只把代码塞进归档，磁盘上没有对应目录，`Popen(cwd=...)` 会直接抛 `WinError 267` —— 所以 `hexapod.spec` 必须把 `bridge/`、`tools/` 一起打进去。

**4. 串口号不写死**
CH340 换 USB 口就从 `COM17` 变成 `COM18`。启动器每次都重新扫，认 `CH340 / CP210x / FTDI` 的 description，顺便躲开 Windows 那一堆蓝牙 SPP 假串口。

**5. 探活认内容不认状态码**
找服务端口时不能只看「端口有人应答」，要读 `/stats` 返回体里有没有 `frames`+`packets` 字段，否则别的程序占了 8080 会被误认为相机服务已就绪。

---

## 项目状态

已完成：步态与舵机驱动、IMU 平衡、手柄遥控、网页 3D 可视化、在线调参、摄像头推流、WiFi 配网（多 WiFi 列表 + SoftAP 网页配网）、设备发现（DHCP 漂移根治）、端口自愈。

在推进：升降机构、整机重心标定、摄像头画面并进调试台主界面。

硬件调试记录见 [`docs/说明书.pdf`](docs/说明书.pdf)。

---

## 文档

- [`docs/说明书.pdf`](docs/说明书.pdf) —— 装机与调试说明
- [`docs/网站仿制规格书.md`](docs/网站仿制规格书.md) —— 调试台界面规格

---

## License

[MIT](LICENSE) © 2026 Tian Boyuan
