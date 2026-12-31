# 资源与硬件分配基线

目标平台：ESP32-S3，双核 240 MHz，8 MB Flash，8 MB Octal PSRAM。

## 1. Flash 双 OTA 分区（真源：`partitions.csv`）

| 分区 | 类型/子类型 | 偏移/大小 | 说明 |
| --- | --- | --- | --- |
| `nvs` | data / nvs | `0x70000` (448 KB) | 全局 NVS 存储，由 `components/middleware/storage` 统一初始化 |
| `app0` | app / ota_0 | `0x3C0000` (3.75 MB) | 主固件槽位 |
| `app1` | app / ota_1 | `0x3C0000` (3.75 MB) | 备用 OTA 槽位 |

> 约束：本次重构保持 `partitions.csv` 与 `sdkconfig.defaults` 不变。

## 2. 硬件引脚与外设归属（真源：`components/bsp/src/board_cfg.c`、`components/hardware/actuator/brushed_motor.c`）

| 轴 / 外设 | 通道 / GPIO | 说明 |
| --- | --- | --- |
| M1（FOC Yaw） | U=16, V=15, W=7, EN=6；I2C0 SDA=5, SCL=4 | AS5600 + MCPWM 3PWM |
| M2（FOC Roll） | U=13, V=12, W=11, EN=10；I2C1 SDA=3, SCL=8 | AS5600 + MCPWM 3PWM |
| M3（YF-80 俯仰） | PWM1=42, PWM2=41, EN=40；CURR=9 (`ADC1_CH8`)；PCNT ENC_A=1, ENC_B=2 | LEDC H 桥 + 电流采样 + 正交编码器 |

## 3. 应用任务栈预算（合计 15,360 B 内部 RAM）

| 任务名 | 所有者源文件 | 优先级 | 节拍 | 栈大小 | 高水位注册槽位 |
| --- | --- | --- | --- | --- | --- |
| `foc_control` | `components/hardware/actuator/foc_motor.c` | 10 | 1 kHz 闭环 | 4,096 B | `APP_TASK_FOC_CONTROL` |
| `brushed_motor` | `components/hardware/actuator/brushed_motor.c` | 9 | 周期闭环与保护 | 4,096 B | `APP_TASK_BRUSHED_MOTOR` |
| `serial_console` | `components/application/access/usb_console/serial_console.c` | 5 | 10 ms 轮询 | 4,096 B | `APP_TASK_USB_CONSOLE` |
| `stand` | `components/services/ble_nus/stand_ble.c` | 3 | 5 ms 节拍 | 3,072 B | `APP_TASK_STAND_BLE` |

> 待上板采集：`foc_hwm`、`brushed_hwm`、`console_hwm`、`stand_hwm`、`heap`、`heap_min`（至少连续两个 60 s 周期）。

## 4. 静态内存基准

- `stand_motion` 核心静态状态 `stand_`：2,008 B（`tools/stand_motion_test.c` 主机侧验证通过）。
