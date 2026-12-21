# 当前状态

## 本次完成内容（2026-12-21）

在前一版单电机 Simple FOC 闭环例程基础上改造为**双电机独立实例**，并配套双电机 Web Serial 调试页面。

### 本次改动文件

- `main/foc_config.h`：移除单电机引脚枚举，新增 `foc_motor_hw_config_t` 与 `FOC_MOTOR_COUNT=2`，声明硬件配置表。
- `main/foc_config.c`（新增）：定义两台电机配置表 `g_foc_motor_hw_configs`：
  - 电机 1：in1=GPIO16、in2=GPIO15、in3=GPIO7、en=GPIO6、SDA=GPIO5、SCL=GPIO4、MCPWM group 0、I2C port 0。
  - 电机 2：in1=GPIO13、in2=GPIO12、in3=GPIO11、en=GPIO10、SDA=GPIO3、SCL=GPIO8、MCPWM group 1、I2C port 1。
- `main/CMakeLists.txt`：加入 `foc_config.c`。
- `main/drivers/foc_pwm_driver.h/.c`：改为调用方持有 `foc_pwm_driver_t` 实例，`foc_pwm_driver_init(config, driver)`、`set_duty(driver, duty)`、`set_enable(driver, enabled)`、`deinit(driver)`。
- `main/drivers/as5600.h/.c`：改为 `as5600_t` 实例，`as5600_init(config, encoder)`、`read_raw_angle(encoder, raw)`、`deinit(encoder)`。
- `main/foc/foc_motor.h/.c`：所有共享状态收拢为 `foc_motor_instance_t s_motors[2]`，单个 1 kHz 控制任务依次处理两台已初始化电机；所有公开 API 增加 `motor_id` 参数；各电机独立对齐、PID、限幅、故障与遥测。
- `main/debug/serial_console.c`：命令改为 `M1/M2` 前缀（如 `M1 MODE VELOCITY 5`、`M2 PID VEL 0.2 20 0`），`TELEM/STATS/HELP` 保持全局；遥测行新增 `id=1|2`；`GET` 应答含 `OK M<n> PARAMS ...`。
- `main/app_main.c`：依次初始化电机 1、电机 2。
- `tools/foc_debug.html`：新增“当前电机”选择器；命令自动加 `M<selected>` 前缀；遥测按 `id` 分发到各自滚动样本；选中电机切换时清空卡片并自动 `GET` 该电机参数。

## 当前状态

- 双电机实例化代码与调试页面已完成并做过静态检查（行宽/制表符/入参数/JS 语法）与页面渲染检查。
- 2026-12-21 新增上电自动运行：`foc_config.h` 增加 `FOC_AUTO_RUN_AFTER_ALIGN = 1` 与 `FOC_DEFAULT_AUTO_RUN_VELOCITY_RAD_S = 5.0f`，`foc_motor.c` 的 `prv_finish_alignment()` 在对齐完成（且无暂存命令）后自动以 5 rad/s 速度闭环运行；可通过 `M1 STOP` 停止或把开关置 0 恢复对齐后空闲。
- 已使用 ESP-IDF v6.0.3 完成编译（`idf.py build` 通过）并下载到 COM9（`idf.py -p COM9 flash` 通过，hash 校验成功）。
- 实机转动效果待观察确认。

## 建议验证命令

```text
idf.py set-target esp32s3
idf.py build
idf.py -p <COMx> flash monitor
```

预期：两台电机各自打印 `power alignment started/done`、`mode=...`，串口每周期输出两行 `TELE id=1 ...` / `TELE id=2 ...`；网页连接后选择电机 1 或 2 即可分别下发 `M1 MODE VELOCITY 5` 等命令并查看曲线。

## 遗留事项

- 实机确认两台电机的 PWM 相序/方向、对齐电压与时间、PID 参数。
- GPIO3 为 ESP32-S3 strapping 脚，作为电机 2 的 I2C SDA 启用内部上拉，需确认上电/烧录/运行正常。
- 设备上至少验证两个统计周期的任务栈高水位与堆统计（`STATS` 或 DEBUG 日志）。
- 两台电机共用同一 1 kHz 控制任务，若后续增加电机或通信耗时需复核任务周期与栈高水位。
