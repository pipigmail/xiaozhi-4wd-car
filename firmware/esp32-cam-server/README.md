# ESP32-CAM Server

独立 ESP32-CAM（AI-Thinker）固件：抓图 + HTTP 服务器，提供浏览器监控和单帧抓拍接口，供小智板拉流显示 / MCP 拍照识别。

## 接口

| URL | 用途 |
|-----|------|
| `http://<cam-ip>/` | 主页（MJPEG 预览 + 链接） |
| `http://<cam-ip>/stream` | MJPEG 视频流（浏览器/小智实时预览） |
| `http://<cam-ip>/capture` | 单帧 JPEG（小智 MCP 拍照识别） |

## 配置

先复制示例配置，再改 `main/wifi_config.h`：

```bash
cp main/wifi_config.example.h main/wifi_config.h
```

```c
#define WIFI_SSID       "你的wifi名称"
#define WIFI_PASSWORD   "你的wifi密码"
#define HTTPD_PORT      80
```

## 编译烧录（ESP32-CAM，注意是 esp32 不是 s3）

```bash
source /home/roamlink/esp32_new/esp-idf/export.sh
idf.py set-target esp32
idf.py build
idf.py -p /dev/ttyUSBn flash monitor    # 看启动日志拿 IP
```

启动日志会打印：
```
ESP32-CAM server ready
  browser : http://192.168.x.x/
  stream  : http://192.168.x.x/stream
  capture : http://192.168.x.x/capture
```

板子到货后先单独验证：浏览器打开 `http://<cam-ip>/` 能看到画面即成功。

## 引脚（AI-Thinker ESP32-CAM，OV2640）

写死在 `main.c` 的 `s_camera_config`（PWDN=32, XCLK=0, SIOD=26, SIOC=27, D0-D7=5/18/19/21/36/39/34/35, VSYNC=25, HREF=23, PCLK=22）。若你的板子引脚不同，改这里。

带 PSRAM → VGA(640×480)，JPEG 质量 12，双缓冲；无 PSRAM → 自动降 QVGA。

## 烧录注意

- ESP32-CAM 烧录时 GPIO0 要接 GND（进下载模式），烧完断开再复位。
- 供电要稳（>=5V/500mA），USB 转串口模块供电不足会频繁重启。

## 后续融合（等板子到货、确认 IP 后做）

这块固件（CAM 端）已独立可用。小智板端的集成计划：

1. **实时预览到小智 LCD**：小智加一个 HTTP 客户端，定时（~10fps）请求 `http://<cam-ip>/capture` 取 JPEG → 解码成 RGB565 → `display->SetPreviewImage(LvglAllocatedImage)`。需要 CAM IP（做成可配置/NVS）。
2. **MCP 拍照识别**：新增 MCP 工具（如 `self.camera.see`），抓一帧 JPEG → 上传给云端多模态模型识别（或本地描述）→ 小智说出结果。
3. **独立监控**：本固件已支持，手机/电脑浏览器直接访问 CAM IP 即可。

CAM IP 建议在路由器里给 ESP32-CAM 做静态绑定（固定 IP），免得每次变。
