# ESP32-S3 智能小车接线说明

本文档记录当前小车控制板、小智语音板、电机驱动、云台、传感器及 GPS 的实际接线。

## 1. 设备识别

| 设备 | MAC 地址 | 当前 USB 设备 |
| --- | --- | --- |
| 小车 ESP32-S3 | `14:c1:9f:c5:e0:0c` | `/dev/ttyUSB1` |
| 小智 ESP32-S3 | `28:84:85:45:72:ac` | `/dev/ttyUSB0` |

USB 设备编号可能在重新插拔后变化，烧录前应以 MAC 地址确认设备。

## 2. 小车电机驱动

小车使用两块 TB6612FNG，每块驱动同一侧的前、后两个电机。

### 左侧 TB6612FNG

| TB6612 引脚 | 小车 ESP32-S3 | 连接对象 |
| --- | --- | --- |
| `AIN1` | GPIO5 | 左前电机方向控制 |
| `AIN2` | GPIO6 | 左前电机方向控制 |
| `PWMA` | GPIO7 | 左前电机速度控制 |
| `A01`、`A02` | - | 左前电机两端 |
| `BIN1` | GPIO15 | 左后电机方向控制 |
| `BIN2` | GPIO16 | 左后电机方向控制 |
| `PWMB` | GPIO17 | 左后电机速度控制 |
| `B01`、`B02` | - | 左后电机两端 |

### 右侧 TB6612FNG

| TB6612 引脚 | 小车 ESP32-S3 | 连接对象 |
| --- | --- | --- |
| `AIN1` | GPIO18 | 右前电机方向控制 |
| `AIN2` | GPIO8 | 右前电机方向控制 |
| `PWMA` | GPIO9 | 右前电机速度控制 |
| `A01`、`A02` | - | 右前电机两端 |
| `BIN1` | GPIO10 | 右后电机方向控制 |
| `BIN2` | GPIO11 | 右后电机方向控制 |
| `PWMB` | GPIO12 | 右后电机速度控制 |
| `B01`、`B02` | - | 右后电机两端 |

### 两块 TB6612FNG 的公共连接

| TB6612 引脚 | 连接位置 | 说明 |
| --- | --- | --- |
| `VCC` | 3.3V | 驱动逻辑电源 |
| `STBY` | 3.3V | 常态使能 |
| `VM` | 电机电源正极 | 当前可使用外部 5V；2S 电池方案可直供，但必须确认电机额定电压 |
| `GND` | 系统公共 GND | 必须与 ESP32、舵机电源及传感器共地 |

## 3. 云台舵机

| 舵机 | 信号线 | 电源线 | 地线 |
| --- | --- | --- | --- |
| 水平 Pan | GPIO13 | 外部 5V | 公共 GND |
| 垂直 Tilt | GPIO14 | 外部 5V | 公共 GND |

舵机应由独立、足够电流的 5V 电源供电，不要从 ESP32 的 3.3V 引脚取电。使用 2S 电池时，必须先降压到 5V 后再给舵机供电。

## 4. I2C 传感器总线

所有 I2C 设备并联在同一组总线上：

| 信号 | 小车 ESP32-S3 |
| --- | --- |
| `SDA` | GPIO1 |
| `SCL` | GPIO2 |
| `GND` | 公共 GND |

### BNO055

| BNO055 引脚 | 连接位置 |
| --- | --- |
| `SDA` | GPIO1 |
| `SCL` | GPIO2 |
| `VCC` | 3.3V |
| `GND` | 公共 GND |

当前 I2C 地址为 `0x28`。

### 前向 VL53L0X

| VL53L0X 引脚 | 连接位置 |
| --- | --- |
| `SDA` | GPIO1 |
| `SCL` | GPIO2 |
| `VCC` | 3.3V |
| `GND` | 公共 GND |
| `XSHUT` | 不接 |

前向传感器启动时由程序从默认地址 `0x29` 改为 `0x30`。

### 后向 VL53L0X

| VL53L0X 引脚 | 连接位置 |
| --- | --- |
| `SDA` | GPIO1 |
| `SCL` | GPIO2 |
| `VCC` | 3.3V |
| `GND` | 公共 GND |
| `XSHUT` | GPIO38 |

后向传感器地址保持为 `0x29`。GPIO38 用于在启动阶段关闭后向传感器，避免两个 VL53L0X 的默认地址冲突。

## 5. GPS 模块 ATGM336H

GPS 使用小车板 UART2，波特率为 9600。

| GPS 引脚 | 小车 ESP32-S3 |
| --- | --- |
| `VCC` | 3.3V |
| `GND` | 公共 GND |
| `TX` | GPIO21（ESP32 RX） |
| `RX` | GPIO42（ESP32 TX） |
| `PPS` | 不接 |

UART 必须交叉连接，即模块 TX 接 ESP32 RX，模块 RX 接 ESP32 TX。

## 6. 小智板与小车板通信

两块 ESP32-S3 通过 UART1 通信，波特率为 115200。

| 小智 ESP32-S3 | 方向 | 小车 ESP32-S3 |
| --- | --- | --- |
| GPIO13（TX） | → | GPIO3（RX） |
| GPIO14（RX） | ← | GPIO4（TX） |
| GND | ↔ | GND |

两块板即使分别使用 USB 供电，也必须连接 GND。

## 7. 供电连接

### 当前调试方案

| 设备 | 建议供电 |
| --- | --- |
| 小车 ESP32-S3 | USB |
| 小智 ESP32-S3 | USB |
| TB6612 `VCC`、`STBY` | 小车板 3.3V |
| TB6612 `VM` | 外部电机电源 |
| 两个舵机 | 外部稳压 5V |
| BNO055、VL53L0X、GPS | 小车板 3.3V |

### 2S 18650 方案

| 电源支路 | 连接方式 |
| --- | --- |
| 电机支路 | 电池接 TB6612 `VM`，使用前确认电机允许 2S 电池的最高电压 |
| 5V 支路 | 电池经 5V、至少 3A 的降压模块给舵机及需要 5V 的设备供电 |
| 3.3V 逻辑支路 | 由 ESP32 板载 3.3V 稳压输出供给逻辑和传感器 |
| 地线 | 电池负极、降压模块、两块 ESP32、两块 TB6612、舵机及传感器全部共地 |

不要将 2S 电池电压直接接入舵机、ESP32 的 5V 引脚或 3.3V 传感器。

## 8. 小车 ESP32-S3 引脚速查

| GPIO | 用途 |
| --- | --- |
| GPIO1 | I2C SDA |
| GPIO2 | I2C SCL |
| GPIO3 | 接收小智命令（UART1 RX） |
| GPIO4 | 向小智返回结果（UART1 TX） |
| GPIO5、GPIO6、GPIO7 | 左前电机 IN1、IN2、PWM |
| GPIO15、GPIO16、GPIO17 | 左后电机 IN1、IN2、PWM |
| GPIO18、GPIO8、GPIO9 | 右前电机 IN1、IN2、PWM |
| GPIO10、GPIO11、GPIO12 | 右后电机 IN1、IN2、PWM |
| GPIO13 | 水平舵机信号 |
| GPIO14 | 垂直舵机信号 |
| GPIO21 | GPS UART2 RX |
| GPIO38 | 后向 VL53L0X XSHUT |
| GPIO42 | GPS UART2 TX |

## 9. 接线检查顺序

1. 断电状态下检查所有电源电压和正负极。
2. 确认所有模块 GND 已共地。
3. 确认两组 UART 均为 TX 接 RX、RX 接 TX。
4. 先只接 ESP32 和传感器，确认 I2C 与 GPS 正常。
5. 再接舵机 5V 电源并测试云台。
6. 最后接 TB6612 的 `VM` 和电机，架空车轮后测试转向。

## 10. 代码定义位置

- 小车引脚定义：`tb6612_test/main/main.c`
- 小智车控串口定义：`xiaozhi-esp32/main/boards/bread-compact-wifi-lcd/car_controller.cc`
- 小智板载引脚定义：`xiaozhi-esp32/main/boards/bread-compact-wifi-lcd/config.h`
