# Xiaozhi 4WD Car

基于 ESP32-S3 和小智语音固件的四驱智能小车项目。项目包含四电机底盘、双向测距、BNO055 姿态与碰撞检测、INA226 电池监测、GPS、双舵机云台、小智 MCP 语音控制，以及独立 ESP32-CAM 服务。

## 项目结构

| 路径 | 说明 |
| --- | --- |
| `firmware/car-controller` | 小车底盘 ESP32-S3 固件，负责电机、传感器、GPS、舵机和安全控制 |
| `firmware/xiaozhi-voice` | 小智语音板完整固件，包含 UART 车控和 `car.*` MCP 工具 |
| `firmware/esp32-cam-server` | 独立 AI-Thinker ESP32-CAM 抓拍及 MJPEG 服务 |
| `experiments/bno055-collision` | BNO055 碰撞检测原型工程 |
| `WIRING.md` | 电源、UART、电机驱动、舵机和传感器接线说明 |

`firmware/xiaozhi-voice` 基于上游 [78/xiaozhi-esp32](https://github.com/78/xiaozhi-esp32) 提交 `6be351b`，保留了原项目 MIT 许可证。

## 开发环境

- ESP-IDF v5.5.2
- 底盘控制器：ESP32-S3，8 MB Flash
- 小智语音板：ESP32-S3，16 MB Flash，Bread Compact WiFi LCD
- 摄像头：AI-Thinker ESP32-CAM（ESP32 + OV2640）

ESP-IDF 不包含在本仓库中。先安装 ESP-IDF，然后在当前终端加载环境：

```bash
source /path/to/esp-idf/export.sh
```

## Wi-Fi 配置

底盘远程调试和摄像头工程的凭据不会提交到 Git。首次编译前创建本地配置：

```bash
cp firmware/car-controller/main/wifi_config.example.h \
   firmware/car-controller/main/wifi_config.h
cp firmware/esp32-cam-server/main/wifi_config.example.h \
   firmware/esp32-cam-server/main/wifi_config.h
```

然后编辑两个 `wifi_config.h`。这些文件已被 `.gitignore` 排除。

## 编译

### 底盘控制器

```bash
cd firmware/car-controller
idf.py set-target esp32s3
idf.py build
```

### 小智语音板

```bash
cd firmware/xiaozhi-voice
idf.py set-target esp32s3
idf.py build
```

默认配置已选择 `bread-compact-wifi-lcd` 板型。车控 UART 使用 TX GPIO13、RX GPIO14、115200 波特率。

### ESP32-CAM

```bash
cd firmware/esp32-cam-server
idf.py set-target esp32
idf.py build
```

### BNO055 实验

```bash
cd experiments/bno055-collision
idf.py set-target esp32s3
idf.py build
```

## 控制链路

小智语音板通过 MCP 工具将前进、后退、转向、停车、测距、电池查询和云台控制命令发送到底盘 ESP32-S3。两块板通过 UART1 交叉连接，具体引脚见 `WIRING.md`。

底盘串口协议使用换行结尾的文本命令：`F`、`B`、`L`、`R`、`S`、`D`、`V`、`P`、`T` 和 `C`。底盘回复以 `>> ` 开头，小智端会去掉该前缀后返回 MCP 调用结果。

## 当前状态与安全提示

- `firmware/car-controller/main/main.c` 当前设置 `DIAG_MODE=1`，传感器安全任务和自动探索任务不会启动。关闭诊断模式前，应先架空车轮并验证所有传感器。
- 底盘远程调试服务监听 TCP 3333 端口，当前没有认证。只应在可信局域网使用，不要将该端口暴露到互联网。
- 构建目录、下载依赖、自动生成的 `sdkconfig` 和设备固件备份均不纳入版本控制。
