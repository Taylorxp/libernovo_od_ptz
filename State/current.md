# 当前状态

## 本次完成内容（2026-12-21 电机 1 速度/位置闭环实机验证）

### 本次改动文件与函数

- `main/foc_config.c`（`g_foc_motor_hw_configs`）：按 COM9 实测校正两台电机的编码器 I2C 配对，PWM/EN 引脚不变：
  - 电机 1（下标 0）：PWM GPIO16/15/7、EN GPIO6，编码器改为 `SDA=GPIO46、SCL=GPIO9、i2c_port=1`。
  - 电机 2（下标 1）：PWM GPIO3/8/18、EN GPIO17，编码器改为 `SDA=GPIO5、SCL=GPIO4、i2c_port=0`。
- `main/foc_config.h`：位置环默认参数由 `P=20/I=0/D=0.5` 调整为 `P=8/I=0/D=0.1`（`FOC_DEFAULT_ANGLE_LOOP_KP/KI/KD`），解决默认参数在位置模式下的抖振饱和。
- `tools/foc_debug.html`：位置环 PID 输入框默认值同步为 `8 / 0 / 0.1`。
- `doc/FOC_DEBUG_GUIDE.md`：更新位置环默认参数说明与故障排查建议。

### COM9 实机验证（直接证据，已重新编译烧录）

- 上电：`motor=0 alignment done direction=-1 sweep_delta≈-0.885`，自动进入 `run`，电机 1 不再报故障；`motor=1`（电机 2）仍 `alignment motion not detected` 进入 fault，按用户要求暂不处理。
- 速度闭环（默认 `P=0.1/I=5/D=0`、LPF 0.01 s）稳态统计：
  - 目标 5 rad/s：`vel_mean=5.17、vel_std=0.68、uq 饱和 0`；改目标 5 后 `vel_mean=5.08、vel_std=0.70`。
  - 目标 10 rad/s：`vel_mean=9.97、vel_std=0.80、uq 饱和 0`。
  - 目标 -5 rad/s：`vel_mean=-4.99、vel_std=0.74、uq 饱和 0`。
  - 目标 0 rad/s：`vel_mean=0.00、vel_std=0.00、uq 饱和 0`。
- 位置闭环（新默认 `P=8/I=0/D=0.1`）稳态统计：
  - 目标 48.3615 rad：`ang_mean=48.3613、ang_std=0.0004、uq 饱和 0`。
  - 目标 46.7907 rad（回原位）：`ang_mean=46.7906、ang_std=0.0000、uq 饱和 0`。
  - 目标 43.6491 rad：`ang_mean=43.6484、ang_std=0.0008、uq 饱和 0`。
- 结论：电机 1 速度闭环、位置闭环均稳定无饱和，上电不报故障；固件已烧录至 COM9。

## 历史记录（2026-12-21 早前）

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
- 2026-12-21 速度环调稳：默认速度环 PID 由参考例程的 P=0.2/I=20/D=0 调整为 **P=0.1/I=5/D=0**（`foc_config.h` 中 `FOC_DEFAULT_VEL_LOOP_KP/KI/KD`，`tools/foc_debug.html` 输入框默认值同步）；实机复位实测目标 5 rad/s 时两台电机速度均值约 5.0~5.3 rad/s、标准差约 0.68~0.69 rad/s，`uq` 饱和次数 0（调参前标准差约 8 rad/s 且频繁饱和）。已编译并烧录到 COM9 验证。
- 2026-12-21 对齐判定方案 A：`foc_align_runtime_t` 增加 `peak_delta`，`prv_align_tick()` 在 ROTATE 阶段记录相对 `start_angle` 的最大有符号位移；`prv_finish_alignment()` 改用 `peak_delta` 判断方向与阈值（阈值调整为 0.25×极距），零点仍取 SETTLE 结束角度。同时 `FOC_DEFAULT_ALIGN_VOLTAGE_V` 2→3 V、`FOC_ALIGN_ROTATE_MS` 800→1500 ms、`FOC_DEFAULT_VOLTAGE_LIMIT_V` 2→3 V。已编译烧录 COM9。
- 方案 A 烧录后实测：电机 1 对齐成功（`delta=0.5384`），自动进入 `run`，但 `ang` 恒为 0.3651、`vel=0`、`uq=3.0000` 饱和，电机不转；电机 2 对齐仍失败（`delta=0.0000`），其编码器 `ang` 恒为 0.0000。需排查硬件接线/负载与电机 2 编码器状态后再继续验证速度/位置闭环。
- 2026-12-21 按方式一移植官方 SimpleFOC `initFOC/alignSensor` 流程：`foc_motor.c` 的对齐阶段改为 HOLD 300 ms → 正向扫描 1000 ms → 反向扫描 1000 ms → ZERO_HOLD 700 ms，`prv_finish_alignment()` 用 `mid_angle - end_angle` 判定方向与 0.25×极距阈值；`as5600.c/.h` 新增 `as5600_read_status()` 并在初始化时打印磁铁状态 `as5600 status=0x33 md=1 ml=1 mh=0`；`foc_config.h` 默认对齐电压与电压限幅恢复为 3.0 V。已编译烧录 COM9。
- 官方流程烧录后复测（直接证据）：电机 1 已通过官方双向扫描对齐（`direction=-1 sweep_delta≈-0.885`，理论极距 2π/7≈0.898），自动速度环 5 rad/s 实测 `mean=4.98 std=0.69 uq 饱和=0`；位置闭环实测：`MODE POSITION 1.5708` 稳定后 20 帧均值 1.5705，`MODE POSITION 3.14159` 稳定后 20 帧均值 3.1414，`MODE POSITION 0` 稳定后 20 帧均值 0.0241（目标 10 rad/s 速度环暂有振荡 `std=6.01`，默认 5 rad/s 稳定）。电机 2 仍 `alignment failed: sweep delta=0.0000`，角度恒 0.0000；用户实测复位后 GPIO10 先拉高（对齐 3 秒窗口内使能）后拉低（对齐失败进入 fault 后 `prv_enter_fault()` 主动关闭驱动，属预期行为），三相输出正常，需继续排查电机 2 电机侧/驱动供电/编码器读数。
- 2026-12-21 方式一移植的官方 SimpleFOC 对齐流程实现：`foc_motor.c` 对齐阶段改为 HOLD 300 ms → 正向扫描 1000 ms → 反向扫描 1000 ms → ZERO_HOLD 700 ms，`prv_finish_alignment()` 用 `mid_angle - end_angle` 判定方向与 0.25×极距阈值；`as5600.c/.h` 新增 `as5600_read_status()` 并在初始化时打印磁铁状态 `as5600 status=0x33 md=1 ml=1 mh=0`；`foc_config.h` 默认对齐电压与电压限幅恢复为 3.0 V。已编译烧录 COM9。
- 已使用 ESP-IDF v6.0.3 完成编译（`idf.py build` 通过）并下载到 COM9（`idf.py -p COM9 flash` 通过，hash 校验成功）。
- 2026-12-21 COM9 复核电机 2 不转：临时回读诊断（已移除）实测对齐 3 秒窗口内电机 2 的 GPIO13/12/11 三相输出占空比按旋转电场变化（3 V 时约 `0.682/0.302/0.302 → 0.682/0.305/0.306 → 0.304/0.679/0.678`，频率与电机 1 一致），GPIO10 使能回读为 1；6 V 对齐时占空比同样随电角度旋转。I2C1 上 AS5600 状态 `0x33`、AGC=128、MAG=5，raw 角度在 3 V/6 V 对齐 3 秒全程恒为 3072（仅 ±1 LSB 抖动），而电机 1 的 raw 随对齐平滑变化。
- 2026-12-21 COM9 单通道对齐实验（交叉接线状态）：只发 `M1 ALIGN`（通道 0 PWM：GPIO16/15/7、EN=GPIO6）时，`TELE id=2`（I2C1/GPIO3/8 编码器）角度平滑转过约 0.83 rad 后返回，`TELE id=1`（I2C0/GPIO5/4 编码器）不变；只发 `M2 ALIGN`（通道 1 PWM：GPIO13/12/11、EN=GPIO10）时两个编码器都不变。说明该状态下通道 0 PWM 驱动的是挂在 I2C1 编码器上的电机，通道 1 PWM 未驱动到任一编码器对应电机。
- 2026-12-21 恢复接线后 COM9 复测：电机 1 配对恢复（`M1 ALIGN` 单独对齐时 `TELE id=1` 平滑转过 ±0.88 rad，`TELE id=2` 不动），上电自动对齐成功（delta=-0.8897）并以 5 rad/s 稳定运行（vel≈4.6~6.0、uq≈0.1~0.3 V）。电机 2 单独 `M2 ALIGN` 时 `TELE id=2` 仍只在 0.0000/0.0015 rad（±1 LSB）间抖动，3 秒后 `alignment failed: sweep delta=0.0015`，进入 fault；期间通道 1 的 GPIO13/12/11 已用回读验证有正确旋转占空比、GPIO10 为高。当前已缩小到通道 1 的功率驱动路径（驱动板供电/EN 实际电平/驱动板好坏/相线连接）问题，固件侧无进一步可修正项；临时诊断代码已还原并保持干净固件运行在 COM9。
- 2026-12-21 按用户最新硬件拓扑更新电机 2 引脚：`main/foc_config.c` 中电机 2 改为 `phase_u(in1)=GPIO3`、`phase_v(in2)=GPIO8`、`phase_w(in3)=GPIO18`、`enable=GPIO17`、`SDA=GPIO46`、`SCL=GPIO9`（GPIO3/GPIO46 为 strapping 脚，已实机确认可正常启动）。已编译烧录 COM9：启动正常，`as5600 initialized port=1 sda=46 scl=9` 且 `status=0x33`、raw 在 731/732 间变化（编码器在线）；临时回读验证 GPIO3/8/18 输出正确旋转占空比（约 20 kHz）、GPIO17 使能输出高；也临时验证过 GPIO17 反相（低电平使能）仍不动；临时把电机 2 对齐电压抬高到 6 V 仍无任何编码器角度变化（raw 恒定），说明不是 3 V 力矩不足。新引脚配对检查：单独 `M1 ALIGN` 时仅 `TELE id=1` 转动 ±0.88 rad，`TELE id=2` 不动，说明通道配对正确。电机 2 仍无法对齐（`sweep delta=0.0000`，raw 不变化）。临时诊断/反相/6 V 测试已全部还原，干净固件已烧录到 COM9。

## 建议验证命令

```text
idf.py set-target esp32s3
idf.py build
idf.py -p <COMx> flash monitor
```

预期：两台电机各自打印 `power alignment started/done`、`auto run after alignment`，串口每周期输出两行 `TELE id=1 ...` / `TELE id=2 ...`；网页连接后选择电机 1 或 2 即可分别下发 `M1 MODE VELOCITY 5` 等命令并查看曲线。

## 调试方法（速度环与双电机）

### 一、上电流程与串口日志

1. 上电后先自动对齐（约 1.2 s）：`state=align`，`ud=2.0 V`，电机缓慢转过一圈电角度。
2. 对齐完成打印 `motor=n alignment done, direction=±1 zero_angle=... delta=...`，随后打印 `auto run after alignment, target=5.000rad/s` 进入 `state=run`。
3. 遥测行为 50 Hz，每周期两台各一行：`TELE id=1 t=... mode=v state=run ang=... vel=... tgt=... uq=... ud=... en=1`。`ang` 为控制坐标系多圈角度（rad），`vel` 为滤波后速度（rad/s），`uq` 为速度环输出（V）。

### 二、网页调试（`tools/foc_debug.html`）

1. Chrome/Edge 打开页面 → 连接串口选 COM9 → 自动发送 `TELEM 50` 与 `STATS`。
2. 顶部「当前电机」选择 1 或 2；切换后会清空曲线并自动 `GET` 该电机参数。
3. 「运动控制」：选速度闭环/位置闭环、填目标（速度 rad/s，位置 rad），点「设置模式与目标」发送 `M<id> MODE ...`；运行中改目标发 `M<id> TARGET`；`STOP` 停转、`ALL STOP` 同时停两台、`ALIGN` 重新对齐。目标支持滑块（松开自动下发）、`目标 +/-` 步进与快捷预设（速度 5/10/-5/0，位置 1.57/3.14/0）；位置模式会显示「rad = 度数」换算。
4. 「速度环 PID」「位置环 PID」「限幅与滤波」「电机与遥测配置」各按钮直接下发对应命令并看 `OK/ERR` 应答；曲线为实测实线 + 目标虚线，悬停可读数，下方有数据表；图表下方显示最近样本统计（均值、标准差、均值偏差、`uq` 饱和次数）。
5. 页面顶部「最近应答」直接显示最后一条 `OK`/`ERR`，不用翻日志；日志区支持「导出日志」下载 `foc_debug_log.txt`。
6. 面向新手的完整逐步验证步骤见 `doc/FOC_DEBUG_GUIDE.md`。

### 三、串口终端调试命令（115200-8-N-1，每条命令回车结尾）

- 速度模式：`M1 MODE VELOCITY 5`（第二台用 `M2`，负数反向）
- 位置模式：`M1 MODE POSITION 3.14`
- 运行中改目标：`M1 TARGET 2`
- 停止/重新对齐：`M1 STOP` / `M1 ALIGN`
- 速度环参数：`M1 PID VEL 0.1 5 0`
- 位置环参数：`M1 PID ANG 20 0 0.5`
- 限幅：`M1 LIMIT 2 40`（电压限幅 V，速度限幅 rad/s；电压上限为供电一半）
- 速度 LPF：`M1 LPF 0.01`
- 电机参数：`M1 MOTOR 7 12`（极对数、供电 V；改极对数会自动重新对齐）
- 遥测频率：`TELEM 50`（1~100）
- 读参数/资源统计/帮助：`M1 GET`、`STATS`、`HELP`

### 四、速度环调参步骤与判据

1. 先看稳态数据：连续抓取 `TELE` 中 `state=run` 的 `vel` 与 `uq`，统计均值是否跟目标、标准差、`uq` 是否长期贴 ±电压限幅。
2. 判据：均值≈目标、标准差小于目标值的 15%（5 rad/s 时 <0.75 rad/s）、`uq` 不长时间饱和为稳定。
3. 调参顺序：先减小 I（积分是振荡主因），再小步调 P（P 增大会放大噪声/振荡），必要时增大 `LPF`（如 0.02~0.05 s）平滑速度反馈。
4. 实机已验证参数：`P=0.1, I=5, D=0, LPF=0.01`，目标 5 rad/s 实测 std≈0.68 rad/s、无饱和；`P=0.3` 或 `I=20` 会明显振荡。
5. 改完满意后把最终值写回 `foc_config.h` 的默认宏，重新编译烧录即可固化。

### 五、常见异常排查

- `state=fault` 且日志 `alignment failed: delta=...`：对齐时电机没动（供电/使能/线序），排除后发 `M1 ALIGN` 重新对齐。
- `state=fault` 且日志 `i2c read failed too many times` / `as5600 init failed`：检查 AS5600 接线（电机 2 的 SDA 为 GPIO3 strap 脚）与供电。
- `ERR mode rejected`：当前处于 fault，需先 `ALIGN`。
- `ERR motor prefix M1/M2 required`：命令缺少 `M1`/`M2` 前缀。
- `STATS` 看 `foc_hwm`、`console_hwm` 栈高水位与 `heap`/`heap_min`；建议连续观察两个统计周期。

## 遗留事项

- 实机确认两台电机的 PWM 相序/方向、对齐电压与时间。
- GPIO3 为 ESP32-S3 strapping 脚，作为电机 2 的 I2C SDA 启用内部上拉，需确认上电/烧录/运行正常。
- 位置环（P=20/I=0/D=0.5）尚未实机标定，切换位置模式后需按同样方法观察并调参。
- 设备上至少验证两个统计周期的任务栈高水位与堆统计（`STATS` 或 DEBUG 日志）。
- 两台电机共用同一 1 kHz 控制任务，若后续增加电机或通信耗时需复核任务周期与栈高水位。
