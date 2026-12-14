# ESP32-S3 · 摄像头推流 + WiFi 桥

ESP-IDF **v5.3.1**。两块职责：把 OV5640 的 MJPEG 帧通过 UDP 推给电脑；同时做 PC ↔ STM32 的串口 / WiFi 转发。

## 编译烧录

```bash
idf.py set-target esp32s3
idf.py build
idf.py -p COMx flash monitor
```

本仓库不含 `managed_components/`，首次 build 时 ESP-IDF 会按 `dependencies.lock` 自动拉取。

## 视频推流

固件把每帧 JPEG 切成 UDP 包发到 **PC 的 IP : 7777**。目标地址在：

```
components/CAMERA/include/CAMERA.h
```

```c
#define UDP_SERVER_IP   "192.168.137.1"   // <- 改成你电脑在该网段的地址
#define UDP_SERVER_PORT 7777
```

`192.168.137.1` 是 Windows 移动热点的固定网关地址。**换了网络环境就必须改这一行重新烧**，否则包原地打转。

接收端在 `web/tools/udp_camera_viewer.py`，监听 UDP 7777，网页开 `http://127.0.0.1:8080`。

> 板子上的 `127.0.0.1` 指的是它自己，填了必然收不到 —— 最容易踩的一个坑。

## WiFi 配网

凭据全部存在 **NVS**，代码里没有任何明文 SSID / 密码（`netcfg_cred.c` 最多存 5 组，最近用的排前面）。

首次使用或换了路由器：

1. 上电后连不上已存网络，板子自己开热点 `HEXAPOD-xxxx`
2. 手机连这个热点 → 浏览器打开 `192.168.4.1`
3. 页面里选目标 WiFi（列出扫描结果和信号强度）、输密码、保存
4. 板子自动重启并连上

相关实现：`components/NETCFG/`（`netcfg_sta.c` 连接与退避重连、`netcfg_prov.c` 配网热点、`netcfg_cred.c` NVS 凭据、`netdiscover.c` 局域网发现）。

## 串口桥

`main/uart_bridge.c` 把 WiFi / UDP 收到的 16 字节控制包转给 STM32 的串口，反向也转发 STM32 的调试输出。所以调试台既可以走「PC → WiFi → ESP32 → STM32」，也可以走「PC → USB 串口 → STM32」直连（后者更稳，推荐）。

## PSRAM 注意

OV5640 的帧缓冲要放 PSRAM，`sdkconfig` 里必须开：

```
CONFIG_SPIRAM=y
CONFIG_SPIRAM_MODE_OCT=y
CONFIG_SPIRAM_SPEED_80M=y
CONFIG_SPIRAM_USE_MALLOC=y
```

不开会看到 `cam_dma_config: frame buffer malloc failed` + `Camera config failed`，画面一直黑。
