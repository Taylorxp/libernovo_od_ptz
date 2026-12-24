# 两轴支架 BLE 功能测试指南（iPhone 13 Pro + nRF Connect）

本文档给出现场使用 **iPhone 13 Pro + App Store 的 nRF Connect for Mobile** 连接 `OD-PTZ`，逐项测试两轴支架 BLE 线协议与运控功能（对应 `docs/PTZ_STAND_BLE_2AXIS.md` 与 Comet change `two-axis-stand-firmware` 验收项 A1–A8）的操作步骤、测试帧与预期结果。

> 说明：文档内所有十六进制帧均已包含 CRC-8/MAXIM 校验字节，直接按原样写入即可；nRF Connect 写入时选择 **HEX** 格式，空格可省略（例如 `A5 86 00 46` 输入为 `A5860046`）。

---

## 1. 固件与设备信息

| 项 | 值 |
| --- | --- |
| 固件 | `od_ptz-dual-foc-1.0.0`（ESP-IDF v6.0.3，ESP32-S3） |
| 串口调试 | COM11，115200-8-N-1（USB Serial/JTAG，Windows 端用串口助手或 `idf.py monitor`） |
| BLE 设备名 | `OD-PTZ`（广播携带 flags + 16-bit UUID `0xFEF5` + 设备名；扫描响应携带 NUS 128-bit Service UUID） |
| NUS Service | `6E400001-B5A3-F393-E0A9-E50E24DCCA9E` |
| Write（RX）特征 | `6E400002-B5A3-F393-E0A9-E50E24DCCA9E`（Write / Write Without Response） |
| Notify（TX）特征 | `6E400003-B5A3-F393-E0A9-E50E24DCCA9E`（Notify） |
| 轴映射 | axis0/yaw → M1（pan），符号取反；axis1/pitch → M2（tilt），直接映射；axis2/roll 无电机，忽略并在反馈中上报 0 |
| 线协议帧 | `[0xA5][cmd:u8][len:u8][payload:len][crc8:u8]`，CRC-8/MAXIM（多项式 0x8C、初值 0、无最终异或） |

单位：位置 `cdeg`（100 cdeg = 1°），角速度 `cdps`（cdeg/s），所有多字节字段小端。

---

## 2. 测试前准备

### 2.1 串口确认设备与电机状态

1. 用串口工具打开 COM11：115200-8-N-1，勾选中文/UTF-8 或直接看 ASCII 行。
2. 依次发送（每条以回车结尾）：
   - `VER` → 返回 `OK VER fw=od_ptz-dual-foc-1.0.0 prot=... build=... commit=...`
   - `STATS` → 返回 `OK STATS foc_hwm=... console_hwm=... heap=... heap_min=...`
   - `TELEM 50` → 串口开始每 20 ms 输出 `TELE id=1 ...`/`TELE id=2 ...`（上电默认关闭，`TELEM 0` 可再次关闭）
   - `M1 GET`、`M2 GET` → 查看参数与状态
3. 观察 `TELE` 中的 `state=` 与 `stop=`：
   - 正常就绪：`state=idle`（或 `run`），非 `fault`；
   - 若为 `state=fault`（例如 `stop=encoder_measurement_gap`，编码器采样间隔超时保护），需先排查编码器接线/供电或发送 `M1 ALIGN`、`M2 ALIGN` 重新对齐（对齐期间电机会转动，注意机械安全）。两路都对齐完成后，`0x86` 才会返回 `ready=1`；
   - 仅当 `0x86` 返回 ready=1 时，`0xA6`/`0xA0` 才会执行，否则固件按协议忽略且不回确认。
4. 若刚通过串口执行过 `ALIGN`，建议按复位/重新上电后再进行 BLE 测试，使 stand 运控层重新捕获零点。

> 本次烧录后 COM11 读到的状态为 `idle/fault` 取决于现场电机接线；当前记录的实测值为两路 `state=fault stop=encoder_measurement_gap`，因此运动类用例（T5–T10）需在电机恢复就绪后执行。

### 2.2 iPhone 13 Pro 安装 nRF Connect

1. App Store 搜索并安装 **nRF Connect for Mobile**（Nordic Semiconductor）。
2. 打开 iPhone「设置 → 蓝牙」确认蓝牙已开启；测试期间保持 nRF Connect 在前台（iOS 切后台会挂起 BLE）。
3. 若之前连接过旧固件，建议先在 nRF Connect 的设备列表里忽略/断开旧设备，或重启 App。

---

## 3. nRF Connect 连接与操作步骤

### 3.1 扫描并连接

1. 打开 nRF Connect → 切到 **Scanner**（扫描）页 → 点击右上角 **SCAN**。
2. 在设备列表中找到 **OD-PTZ**（信号最强；若列表混乱可在筛选/过滤条件中按名称 `OD-PTZ` 或 Service UUID `FEF5` 过滤）。
3. 点击 `OD-PTZ` 右侧的 **CONNECT**（或左滑/点开设备后选 Connect）。
4. 连接成功后设备显示为已连接状态，展开其 GATT 服务列表。

### 3.2 确认 NUS 服务与特征

展开服务（nRF Connect 可能自动识别为 **Nordic UART Service**；若未识别则显示为 UUID `6E400001-B5A3-F393-E0A9-E50E24DCCA9E`），应能看到两个特征：
- `6E400002-B5A3-F393-E0A9-E50E24DCCA9E`：属性含 **Write**、**Write Without Response**（RX，主机 → 固件）；
- `6E400003-B5A3-F393-E0A9-E50E24DCCA9E`：属性 **Notify**（TX，固件 → 主机）。

### 3.3 打开 Notify 通知

1. 点击 `6E400003-…` 特性右侧的 **⋮（三个点）** 菜单 → 选择 **Enable notifications**（部分版本显示为铃铛/订阅图标，点击即可订阅）。
2. 订阅成功后特性图标变为已通知状态，之后固件发出的所有 Notify 都会出现在该特性下方/日志中。

### 3.4 写入 HEX 帧

1. 点击 `6E400002-…` 特性右侧的 **⋮** 菜单 → 选择 **Write**（若写失败可改用 **Write without response**，该特性两种都支持）。
2. 在弹出对话框的 **Data format / Format** 下拉框中选择 **HEX**。
3. 输入帧的连续十六进制（不带空格），例如心跳帧输入 `A5860046`，点击 **Write / OK** 发送。
4. 需要重复发送同一帧时，重复打开 Write 对话框粘贴即可；nRF Connect 不会自动定时重发。

### 3.5 查看与导出测试输出

- 每次收到的 Notify 会显示在该特性下的日志条目里，点击条目可查看完整 HEX（如 `A5-86-02-01-00-BA`）。
- App 的 **Logger** 页记录了所有写入/通知/时间戳，便于回看；右上角分享/导出可将日志保存到「文件」再传给电脑留档。
- 建议按本文档第 6 节《测试记录表》记录每条实际 Hex 输出。

---

## 4. 常用帧速查表

| 用途 | 发送帧（HEX，省略空格可直接粘贴） |
| --- | --- |
| 0x86 心跳查询 | `A5860046` |
| 0x86 应答：ready=1 | `A586020100BA`（固件发出） |
| 0x86 应答：ready=0 | `A5860200007E`（固件发出） |
| 0x9A 使能 | `A59A0101F0` |
| 0x81 会话开 | `A581040100010038` |
| 0x81 会话关 | `A5810401000000FC` |
| 0x81 AC 回显请求 | `A5810A010000004143FECB06D0D3` |
| 0x9B AC 回显应答 | `A59B0B414300000000FECB06D0004E`（固件发出） |
| 0xA6 yaw +800（会话开后可发） | `A5A60702002003000000FE` |
| 0xA6 yaw −800 | `A5A6070200E0FC00000037` |
| 0xA6 yaw +500（死区测试） | `A5A6070200F401000000B8` |
| 0xA6 pitch +1000（抬头） | `A5A60708000000E80300B2` |
| 0xA6 pitch −1000（低头） | `A5A6070800000018FC00BE` |
| 0xA6 lease=0（租约未置位） | `A5A6070000200300000084` |
| 0xA0 axis0 轨迹 seq=0x30（0→+1000 cdeg，1000 ms） | `A5A0160130010000020000000000000000E803E8030000000050` |
| 0xA1 确认（seq=0x30, durMs=1900） | `A5A1073000006C0700004F`（固件发出） |
| 0xA7 完成（seq=0x30, axis0） | `A5A70530000001000C`（固件发出） |
| 0xA0 axis1 轨迹 seq=0x31（0→−400 cdeg，1000 ms） | `A5A0160131020001020000000000000000E80370FE00000000C6` |
| 0xA1 确认（seq=0x31） | `A5A1073100006C07000072` |
| 0xA7 完成（seq=0x31, axis1） | `A5A705310000020094` |
| 0xA0 axis1 轨迹 seq=0x34（0→+400 cdeg，1000 ms） | `A5A0160134020001020000000000000000E8039001000000004F` |
| 0xA1 确认（seq=0x34） | `A5A1073400006C070000BB` |
| 0xA7 完成（seq=0x34, axis1） | `A5A705340000020046` |
| 0xA0 axis0 往返 seq=0x33（0→+500→0，2000 ms） | `A5A01E0133010000030000000000000000E803F40100000000D00700000000000055` |
| 0xA1 确认（seq=0x33, durMs=2900） | `A5A107330000540B0000E7` |
| 0xA7 完成（seq=0x33） | `A5A705330000010042` |
| 0xA0 续传 seq=0x35（continuation=1，axis0） | `A5A0160135010100020000E80300000000E803D00700000000FB` |
| 0xA0 停止/清空 seq=0x32 | `A5A0040032000063` |
| 0xA0 仅 axis2（应忽略） | `A5A016011C040002020000062200000000B80B062200000000E9` |

> 表中较长帧可复制到记事本/微信文件再粘贴到 nRF Connect 的 HEX 输入框。

---

## 5. 测试用例

### T1 扫描、连接与 GATT（A2）

1. 按第 3 节扫描 `OD-PTZ` 并连接。
2. 展开服务，确认 `6E400001…` 服务及 `…0002`（Write）和 `…0003`（Notify）特征存在。
3. 订阅 `…0003` 通知。
4. **通过标准**：设备可发现、可连接，两个特征属性正确，Notify 订阅成功。若找不到设备：确认设备已上电、串口日志出现 `NimBLE: GAP procedure initiated: extended advertise; instance=0`，靠近设备重扫。

### T2 心跳 0x86（A3）

1. 写入 `A5860046`。
2. 60 ms 内观察 Notify：
   - 电机就绪：收到 `A5 86 02 01 00 BA`；
   - 未就绪：收到 `A5 86 02 00 00 7E`（回到第 2.1 节检查电机）。
3. 建议重复 5 次，确认每次都快速应答。

**通过标准**：每次都有应答且延迟 <60 ms（nRF Connect 日志时间戳可大致判断）。

### T3 0x9A 使能 + 0x85 反馈流（A3/A7）

1. 先确认 T2 收到 ready=1。
2. 写入 `A59A0101F0`（无应答）。
3. 观察 `…0003` 持续收到 25 字节通知（开头 `A5 85 15`），约每 15 ms 一帧（66 Hz）。
4. 任取一帧按 `docs/PTZ_STAND_BLE_2AXIS.md` 4.6 节解析：
   - 字节 0..2：`A5 85 15`；
   - 3..8：三轴实测（axis2 恒 0）；9..14：三轴目标（axis2 恒 0）；
   - 15..16：`queueRemainingMs`（静止为 0）；
   - 17：状态字节，静止就绪应为 `0x11`（17），运动时为 `0x01`；
   - 18：恒 0；19..22：`mcuClock` 持续递增；23..24：保留 0。
5. **通过标准**：66 Hz 左右连续推送，axis2 字段恒 0，p[14]（payload 偏移 14，即帧内字节 17）静止时为 `0x11`，`mcuClock` 单调递增。

> 若收不到 0x85：确认已发 `0x9A`、Notify 已订阅、连接未断开；25 B 帧需要协商后 ATT MTU ≥ 29（iPhone 通常自动协商到更大 MTU，可在 Logger 中查看 MTU 更新日志）。

### T4 0x81 会话开关与 AC 回显（A3）

1. 写入 `A581040100010038`（会话开，无应答）。
2. 写入 AC 请求 `A5810A010000004143FECB06D0D3`。
3. 预期收到 `A5 9B 0B 41 43 00 00 00 00 FE CB 06 D0 00 4E`。
4. 写入 `A5810401000000FC`（会话关，无应答）。
5. **通过标准**：AC 回显逐字节匹配；串口日志可见 `tracking session started` / `tracking session stopped`。

### T5 0xA6 跟踪偏移：yaw 方向、死区、租约、超时（A4）

0xA6 是外环伺服偏移流：固件 100 Hz 把“增益 × 偏移”积分成位置目标；单帧手工发送时，偏移会继续作用直到下一条 A6 到达或会话 1 s keepalive 超时。因此手工测试只发 1 帧即可观察约 1 s 内的运动，超时后会自动停止并保持姿态。

1. 确认 ready=1，发送 `A59A0101F0` 和会话开 `A581040100010038`。
2. **yaw 正向偏移**：写入 `A5A60702002003000000FE`（lease bit1=yaw，offX=+800 cdeg）。
   - 预期：0x85 中 `measuredAxis0`（轴 0 实测）逐渐**减小**（向负方向走，速度约 20 °/s）；约 1 s 无新帧后串口打印 `tracking session timeout, hold position`，电机保持当前姿态、不再运动。
   - 想立即停止：写入会话关 `A5810401000000FC`。
3. **yaw 反向偏移**：重开会话后写入 `A5A6070200E0FC00000037`（offX=−800），预期 `measuredAxis0` 逐渐**增大**。
4. **死区**：重开会话后写入 `A5A6070200F401000000B8`（offX=+500 < 700 cdeg），预期 `measuredAxis0` 基本不动。
5. **租约未置位**：写入 `A5A6070000200300000084`（lease=0，offX=+800），预期不驱动电机。
6. **通过标准**：方向/死区/租约行为符合上述预期；超时后保持当前姿态。

> 注意：轴 0 安全包络为 ±9,000 cdeg（±90°），手工测试请从小偏移（±800）开始，防止长时间积分撞到包络。

### T6 0xA6 跟踪偏移：pitch 方向与包络（A4）

1. 确认 ready=1、已发 `0x9A`，发会话开 `A581040100010038`。
2. 写入 `A5A60708000000E80300B2`（lease bit3=pitch，offY=+1000 cdeg）。
   - 预期：0x85 中 `measuredAxis1` **增大**（抬头方向），目标随之变化；轴 1 安全包络上限为 `+600 cdeg`（+6°），到达后会限幅停在 +600 cdeg 附近；1 s 超时后保持姿态。
3. 重开会话后写入 `A5A6070800000018FC00BE`（offY=−1000 cdeg）。
   - 预期：`measuredAxis1` **减小**（低头方向），包络下限 `−1,200 cdeg`（−12°）。
4. **通过标准**：offY>0 → measuredAxis1 增大，offY<0 → 减小，与参考实测（抬头/低头）一致；在安全包络内限幅。

### T7 0xA6 与 0xA0 互斥（A4/A5）

1. 确认 ready=1、已发 `0x9A`、会话开。
2. 先写入 `A5A60702002003000000FE` 让 yaw 开始运动。
3. 立即写入 T8 的 axis0 轨迹帧 `A5A0160130010000020000000000000000E803E8030000000050`。
4. **预期**：轨迹执行期间电机按轨迹曲线运动，A6 偏移不再叠加；轨迹结束后（收到 0xA7）若会话仍有效且偏移仍存在，A6 伺服会继续作用到超时/新帧。
5. 想尽快结束可发停止帧 `A5A0040032000063` 或会话关。

### T8 0xA0 关键帧轨迹：axis0（A5）

前提：ready=1、已发 `0x9A`（0xA0 不要求先开 0x81 会话），当前无在途轨迹。

1. 写入 `A5A0160130010000020000000000000000E803E8030000000050`
   （seq=0x30，axis0，2 个关键帧：0 ms@0 → 1000 ms@+1000 cdeg，切线 0）。
2. 预期立刻收到 0xA1：`A5 A1 07 30 00 00 6C 07 00 00 4F`（durMs=0x076C=1900）。
3. 观察 0x85：`measuredAxis0` 在约 1 s 内平滑 0 → +1000 cdeg（10°），`targetAxis0` 跟随轨迹；`queueRemainingMs` 从约 1000 递减到 0；运动期间 p[14]=`0x01`。
4. 约 1 s 后收到 0xA7：`A5 A7 05 30 00 00 01 00 0C`；电机停在 +1000 cdeg 附近保持，p[14] 回到 `0x11`。
5. 串口日志 `trajectory accepted, seq=48 axis=0 kf=2 queued=0`、`trajectory done, seq=48 axis=0`。
6. **通过标准**：0xA1/0xA7 字节一致，轨迹平滑无回弹，结束后保持。

### T9 0xA0 关键帧轨迹：axis1（A5）

1. 负方向：写入 `A5A0160131020001020000000000000000E80370FE00000000C6`（seq=0x31，0→−400 cdeg，1000 ms）。
   - 预期 0xA1：`A5 A1 07 31 00 00 6C 07 00 00 72`；完成 0xA7：`A5 A7 05 31 00 00 02 00 94`；`measuredAxis1` 0→−400。
2. 正方向：写入 `A5A0160134020001020000000000000000E8039001000000004F`（seq=0x34，0→+400 cdeg，1000 ms）。
   - 预期 0xA1：`A5 A1 07 34 00 00 6C 07 00 00 BB`；完成 0xA7：`A5 A7 05 34 00 00 02 00 46`；`measuredAxis1` 0→+400（抬头）。
3. **通过标准**：两个方向均正确（轴 1 正方向为抬头），0xA1/0xA7 的 `seq` 与 `axisOrMask`（axis0=0x01，axis1=0x02）正确。

### T10 0xA0 往返、停止帧、axis2 忽略、续传（A5/A6）

1. **往返三关键帧**：写入 `A5A01E0133010000030000000000000000E803F40100000000D00700000000000055`
   （seq=0x33，0→+500 cdeg@1000 ms→0@2000 ms）。
   - 预期 0xA1：`A5 A1 07 33 00 00 54 0B 00 00 E7`（durMs=0x0B54=2900）；约 2 s 后 0xA7：`A5 A7 05 33 00 00 01 00 42`；实测 0→+500→0。
2. **停止帧**：重新发送 T8 轨迹帧后，运行中途（约 300 ms 内）写入 `A5A0040032000063`（seq=0x32）。
   - 预期：电机立即停在当前位置并保持；不再收到该轨迹的 0xA7；串口日志 `trajectory cleared by stop frame, seq=50`。
3. **axis2 忽略**：写入 `A5A016011C040002020000062200000000B80B062200000000E9`（只含 axis2 块）。
   - 预期：不动作、不回 0xA1/0xA7（缺 roll 电机按非目标忽略）。
4. **续传**：先发送 T8 的 seq=0x30 轨迹，在其运行中（1 s 内）发送续传帧 `A5A0160135010100020000E80300000000E803D00700000000FB`（seq=0x35，continuation=1，axis0，dtMs 相对续传起点：0 ms@+1000→1000 ms@+2000）。
   - 预期：立即收到续传确认 0xA1：`A5 A1 07 35 00 00 6C 07 00 00 86`；seq=0x30 完成后推 `A5 A7 05 30 00 00 01 00 0C`，随后自动接续 seq=0x35 执行（+1000→+2000 cdeg），完成后推 `A5 A7 05 35 00 00 01 00 DE`。
5. **通过标准**：以上四项行为符合预期。

### T11 异常与安全：断连、keepalive 超时、非法帧（A6）

1. **断连保持**：执行 T10 第 1 步的 2 s 往返轨迹，运动中途在 nRF Connect 断开连接（或关闭 iPhone 蓝牙）。
   - 预期：电机立即停止并保持当前姿态（不自动回中/归零），串口日志 `link down, motion stopped and position held`；设备重新开始广播，可在 Scanner 中再次看到 `OD-PTZ`。
   - 重连后直接发 `0x86`，应收到应答；直接发 `0xA0` 应被忽略（需重新发 `0x9A` 使能）。
2. **keepalive 超时**：重连后发 `0x9A`、`0x81` 会话开、`0xA6` yaw `A5A60702002003000000FE`，之后停止发送任何帧。
   - 预期：约 1 s 后串口日志 `tracking session timeout, hold position`，电机立即停止并保持姿态；此后 0x85 中 p[14] 回到 `0x11`，`servo_active` 清除。
3. **会话陈旧目标**：超时后重新发 `0x81` 会话开，不发送新 A6，电机不应自动运动（旧偏移已清除）。
4. **非法帧**：向 `…0002` 写入 `A5A6070200D00700000000`（故意改错 CRC）或任意乱码，再写入 `A5860046`，心跳仍应正常应答。
5. **通过标准**：断连/超时均停止并保持，无自动回中；陈旧偏移不驱动；坏帧不影响后续帧。

### T12 回归与资源（A8）

1. 串口发送 `HELP`、`VER`、`TELEM 50`、`TELE`、`M1 GET`、`M2 GET`、`STATS`，确认原有文本协议命令输出格式不变。
2. 间隔 10 s 以上发送两次 `STATS`，确认 `foc_hwm`、`console_hwm`、`heap`/`heap_min` 无异常下降；串口每 60 s 打印一行 `[stand_ble] ... stand task stack hwm=... bytes`。
3. 打开 `tools/foc_debug.html` 连接 COM11，确认网页工具遥测/命令行为不变。
4. **通过标准**：文本协议与网页工具行为与改动前一致；两次 STATS 与栈高水位稳定。

---

## 6. 测试记录表（现场填写）

| 用例 | 发送帧（HEX） | 实际收到的 Notify / 串口日志 | 结果（通过/失败） | 备注 |
| --- | --- | --- | --- | --- |
| T1 扫描连接 | — | 设备名/服务/特征： | | |
| T2 心跳 0x86 | A5860046 | | | 延迟约 __ ms |
| T3 使能+0x85 | A59A0101F0 | 帧头：A5 85 15；频率约 __ Hz | | |
| T4 会话+AC | A581040100010038 / A5810A01… | | | |
| T5 yaw A6 | A5A60702002003000000FE 等 | measuredAxis0 变化： | | |
| T6 pitch A6 | A5A60708000000E80300B2 等 | measuredAxis1 变化： | | |
| T7 A6/A0 互斥 | A5A60702002003000000FE + A5A0160130… | | | |
| T8 axis0 轨迹 | A5A016013001000002…0050 | | | |
| T9 axis1 轨迹 | A5A016013102… / A5A016013402… | | | |
| T10 往返/停止/axis2/续传 | 见 5.10 | | | |
| T11 异常与安全 | 见 5.11 | | | |
| T12 回归与 STATS | STATS 等 | | | |

> 可将 nRF Connect Logger 导出的日志另存为 `*.txt` 附件，与上表记录一并归档。

---

## 7. 本次固件构建与烧录记录（2026-12-24）

| 项 | 记录 |
| --- | --- |
| 构建环境 | ESP-IDF v6.0.3（`C:\esp\v6.0.3\esp-idf`），项目根目录 `idf.py build` |
| 构建结果 | `Project build complete`，`build/od_ptz.bin` 大小 `0x86060` 字节（应用分区剩余 86%，`0x339fa0` 字节空闲） |
| 烧录 | `idf.py -p COM11 flash` 退出码 0，写入约 548 KB（`@0x80000`），`Hash of data verified` |
| 复位启动日志 | `fw=od_ptz-dual-foc-1.0.0 build=2026-12-24T19:08:24 commit=2fcacf7`；`[stand_ble] stand ble started, device name OD-PTZ`；`[stand_ble] ble synced, notify handle=18`；`NimBLE: GAP procedure initiated: extended advertise; instance=0`；无 NVS/广播报错 |
| STATS（第 1 次） | `OK STATS foc_hwm=2592 console_hwm=2124 heap=8610571 heap_min=8574204` |
| STATS（第 2 次，间隔 30 s+） | `OK STATS foc_hwm=2592 console_hwm=2124 heap=8610571 heap_min=8574204` |
| stand 任务栈高水位 | `[stand_ble] [prv_stand_task:421] stand task stack hwm=1428 bytes`（栈 3072 B，余量约 54%） |
| 主机侧编解码对拍 | `tools/stand_frame_test.c` 全部通过（CRC/全命令抓包向量/分片损坏噪声解码） |
| 累计修复 | 1) `main/CMakeLists.txt` 组件依赖 `nimble`→`bt`，新增 `nvs_flash`；2) `stand_ble.c` 使用扩展广播实例 0（legacy PDU）+ `nvs_flash_init()`；3) `stand_motion.c` A6 俯仰方向修正：`v = axis_sign × 2.5 × off`（offY>0 增大 measuredAxis1/抬头）；4) `stand_ble.c` GATT 服务注册移到 `nimble_port_freertos_init()` 之前并补 `ble_svc_gatt_init()`（`ble synced, notify handle=18` 确认 NUS 服务已进入 ATT 数据库） |
| 已知设备状态 | COM11 两路电机当前 `state=fault stop=encoder_measurement_gap`（既有设备状态），`0x86` 返回 ready=0，A6/A0 运动用例需电机恢复就绪后执行 |

---

## 8. 常见问题排查

| 现象 | 可能原因与处理 |
| --- | --- |
| nRF Connect 扫描不到 `OD-PTZ` | 设备未上电/未复位；串口日志确认出现 `NimBLE: GAP procedure initiated: extended advertise; instance=0`；远离已连接的其他主机；关闭再开蓝牙重扫 |
| 连上后只有 Generic Access / Generic Attribute，看不到 NUS 服务与 Notify | 此问题已修复（GATT 服务注册需在 Host 启动前完成）；若手机仍显示旧服务列表，是 iOS 的 GATT 缓存：在 iPhone 设置→蓝牙中忽略 `OD-PTZ`、关闭再打开蓝牙、彻底杀掉并重启 nRF Connect 后重新连接；确认串口日志有 `ble synced, notify handle=18`（句柄非 0 表示 NUS 服务已注册） |
| 写 HEX 帧无反应 | 确认写到了 `…0002` 特征、格式选 HEX、选择 Write 或 Write without response；检查帧头 `0xA5` 与 CRC（示例帧已含 CRC，不要改动） |
| `0x86` 回 `A5 86 02 00 00 7E` | 电机未就绪（`fault`/未对齐/反馈无效）：串口查看 `TELE` 的 `state` 与 `stop`，处理电机后重试 |
| 收不到 0x85 反馈 | 未发 `0x9A` 使能、未订阅 TX Notify、连接已断开；25 B 反馈需协商后 MTU ≥ 29（iPhone 一般自动满足，可在 Logger 查看 MTU） |
| 0xA6/0xA0 被忽略 | `0x86` 未 ready=1，或未发 `0x9A`；A6 还需先发 `0x81` 会话开；axis2 块按设计忽略 |
| 轴运动方向与预期相反 | 检查轴映射：`offX>0` 应使 `measuredAxis0` 减小；`offY>0` 应使 `measuredAxis1` 增大（抬头）；若不符请记录日志并反馈 |
| 轴撞到限位后不动 | 轴 0 包络 ±9,000 cdeg（±90°），轴 1 包络 −1,200…+600 cdeg；发送反向 A6 或 A0 轨迹回到包络内 |
| 切后台后连接断开 | iOS 后台会挂起 BLE，测试期间保持 nRF Connect 前台；重新连接后需重新订阅 Notify 并重新发 `0x9A` |
