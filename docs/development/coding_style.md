> **说明**
>
> 本文档是嵌入式 C/C++ 编码风格规范，适用于资源受限、实时性要求高的嵌入式平台。
> 重点关注代码的可读性、可审计性以及在受限资源下的静态分析友好性。
> 文档中的代码示例均带有中文注释，用于解释关键风格点，阅读时可结合注释理解规则背后的意图。

# C/C++ 编码风格

## 1. 文档职责

本文件规定嵌入式项目中 C、C++ 和头文件的代码表达形式，包括命名、声明、排版、注释和 include 顺序。

**本文档是项目无关的通用编码规范。**条文、示例与注释均不得引用具体项目名、组件路径或仓库特定机制（如特定组件的封装原语、目录约定、构建开关）；项目特定的规约应在项目自身的架构或开发文档中定义，本文档只给出跨项目成立的通用准则。

以下内容不在本文件定义，应在项目的架构或开发文档中规定：

- 系统分层、安全状态和并发所有权。
- 内存限制、错误处理、构建选项、测试和交付流程。
- 自动排版的具体结果以项目根目录 `.clang-format` 为准。

### 1.1 使用场景

本编码风格面向嵌入式平台，运行在资源受限的硬件环境中：

- **内存受限**：RAM 与 Flash 容量有限，命名、结构体布局和常量表达应支持静态分析、栈用量评估和代码体积控制。
- **实时性要求**：代码可能运行在中断、任务或回调上下文，函数签名与 Doxygen 注释应清晰标明上下文约束。
- **无完整 MMU 保护**：状态访问应通过明确接口，避免隐式全局依赖；指针和缓冲区参数必须显式传递长度。
- **长周期维护**：设备上线后升级成本高，代码表达应优先可读、可审计、可静态检查，而非追求语法简洁。

因此，本文件对命名、声明、参数排列、字符串处理和注释方式的规定，均以“在受限资源下仍可被安全审查和工具分析”为目标。

### 1.2 嵌入式编码应覆盖的主题

本文件规定代码的**表达形式**（风格）。以下嵌入式运行时规则应在项目的架构或开发文档中明确定义：

| 主题                         | 应定义的内容                                       |
| ---------------------------- | -------------------------------------------------- |
| **分层架构与依赖**     | 模块分层、组件依赖方向、跨层调用规则               |
| **并发所有权**         | 每个状态的唯一写入者、共享数据的同步机制           |
| **ISR 上下文约束**     | 中断服务程序禁止事项（阻塞、动态内存、浮点等）     |
| **task/callback 约束** | 任务优先级、栈预算、阻塞策略、callback 非阻塞要求  |
| **动态内存策略**       | 允许/禁止动态内存的场景、池化策略、碎片控制        |
| **硬件安全态**         | 复位/初始化失败时的输出安全状态、急停路径设计      |
| **错误处理与恢复**     | 错误传播路径、恢复策略、故障上报机制               |
| **日志与诊断**         | 日志输出位置、日志级别、敏感信息保护、在线诊断接口 |
| **栈预算与看门狗**     | 任务栈大小测算方法、看门狗喂狗策略、高水位监控     |

编码实践中，函数 Doxygen 注释应使用 `@note` 标注运行时约束（见第 8 节）。

## 2. 文件与排版

- C 源文件使用 `.c`，C++ 源文件使用 `.cpp`，头文件使用 `.h`。
- 头文件统一使用 `#pragma once`。
- 头文件必须能够独立包含，不依赖调用者预先 include 其他头文件。
- C API 被 C++ 使用时通过 `extern "C"` 提供语言链接保护。
- 标识符只使用 ASCII；代码注释和日志文本可以使用中文。
- 不手工调整与 `.clang-format` 冲突的空格、缩进或换行。
- 行宽不超过 120 列（`.clang-format` 的 `ColumnLimit: 120`），超长内容由 clang-format 自动折行；字符串字面量等不可折行内容可用 `/* clang-format off */` / `/* clang-format on */`（独立成行的标记注释）固定排版。
- 大括号风格：
  - 函数定义、`namespace`、`class` 的左大括号单独占一行（继承 Linux 内核风格），便于在函数体较长时快速识别边界。
  - `struct`、`enum`、`union` 以及控制语句的左大括号与声明在同一行；`else`、`catch` 与前面的右大括号同行。
  - 枚举定义的每个枚举值独占一行；空函数体的大括号拆分为多行；单行函数不合并到一行。

### 2.1 头文件保护

- 头文件统一使用 `#pragma once`，不写 `#ifndef` / `#define` / `#endif`。
- **所有主流嵌入式编译器均支持 `#pragma once`**（包括 GCC、Clang、ARMCC、IAR、Keil、TI CCS 等）；它更简洁，也避免了宏名冲突和拼写错误。
- 若因特殊移植需求必须使用 `#ifndef` 守卫，宏名格式为 `<组件>_<文件名>_H`，全大写、下划线连接，例如 `APP_MODEL_APP_STATE_H`。
- 同一头文件只使用一种保护方式，禁止同时写 `#pragma once` 和 `#ifndef`。

推荐写法：

```cpp
#pragma once

#include "app_error.h"

namespace app_model
{
struct AppState {
    uint32_t revision;
};
}  // namespace app_model
```

兼容写法（仅在必要时使用）：

```cpp
#ifndef APP_MODEL_APP_STATE_H
#define APP_MODEL_APP_STATE_H

#include "app_error.h"

namespace app_model
{
struct AppState {
    uint32_t revision;
};
}  // namespace app_model

#endif // APP_MODEL_APP_STATE_H
```

### 2.2 文件命名

- 文件名全部使用 `snake_case`（小写字母和下划线），禁止驼峰、空格、中横线、拼音和特殊字符。
- C 源文件使用 `.c`，C++ 源文件使用 `.cpp`；对应的接口头文件使用 `.h`。
- 实现文件与其对应的接口头文件保持相同的主体文件名，例如 `sensor_drv.c` 与 `sensor_drv.h`。
- header-only、聚合头文件和仅供同一模块内部使用的头文件可以没有对应的源文件，但仍须使用有明确语义的模块前缀或后缀。
- 文件名优先采用“模块_功能[_角色]”结构。文件名中的缩写遵循第 3.1.1 节；外部协议、芯片手册和 SDK 固定名称按其既有拼写保留。
- 语义后缀按下表使用。后缀用于说明文件职责，不取代项目为层级规定的统一前缀；项目专属前缀由项目开发规约定义。

| 后缀      | 含义                  | 适用场景                   |
| --------- | --------------------- | -------------------------- |
| `_drv`  | driver                | 芯片或外设驱动             |
| `_bsp`  | board support package | 板级引脚、电源和硬件初始化 |
| `_intf` | interface             | 对外接口层                 |
| `_algo` | algorithm             | 算法实现                   |
| `_util` | utility               | 通用工具函数和数学工具     |
| `_cfg`  | configuration         | 配置和参数                 |
| `_sm`   | state machine         | 状态机                     |
| `_srv`  | service               | 服务                       |
| `_test` | test                  | 单元测试和例程测试         |

- 通用顶层文件名约定：应用入口使用 `app_main.c`；只有确实存在公开入口契约时才增加 `app_main.h`；单板基础初始化使用 `board.c`/`board.h`；错误码使用 `error_code.h`；全局类型使用 `types.h`；全局宏和静态断言使用 `macro.h`。
- 禁止使用无模块语义的文件名，例如 `temp.c`、`test.c`、`foo.c`。临时测试实现使用带模块名的 `_test` 文件名。

### 2.3 预编译条件块

- `#endif` 必须带尾随注释标明与之配对的条件，使条件块的管理范围不回看开头即可辨认；嵌套与长距离条件块尤其依赖该注释定位边界。
- 注释内容与配对的 `#if`/`#ifdef`/`#ifndef` 条件保持一致，仅允许两项规范化：去掉 `defined()` 包裹（`#if defined(A) && defined(B)` 写作 `/* A && B */`）；`#ifndef X` 写作 `/* !X */`。
- `defined(X) && X` 这类“已定义且为真”惯用形可等价化简为 `X`，避免注释无谓撑长行宽。
- 嵌套条件块中 `#endif` 与最近的未配对 `#if` 配对，注释按该最近条件书写。
- `#else`/`#elif` 不强制注释（`#elif` 自带条件）；深嵌套或长距离块可选写 `#else /* !A */` 增加分隔。
- 豁免：`extern "C"` 语言链接保护的标准三行式不加尾注——`#ifdef __cplusplus`、`extern "C" {`、`#endif` 及其配对的收尾三行式（`#ifdef __cplusplus`、`}`、`#endif`）。两半均为紧邻三行、语义自明，配对无歧义；非该惯用形的 `__cplusplus` 条件块仍按通用规则书写。
- 注释只写条件本身，不写语义复述（禁止 `/* 功能结束 */`、`/* end of xxx */` 之类）；条件即配对键，必须可直接检索、可与开头逐字配对。
- 该注释不由排版工具生成或校验，编写时人工保证、评审把关；行宽同受第 2 节 120 列约束。

反例（裸 `#endif` 与语义复述都无法配对检索）：

```c
#ifdef ENABLE_UART_DMA
void uart_dma_start(void);
#endif

#if defined(USE_LOG_VERBOSE) && !defined(RELEASE_BUILD)
#define LOG_TRACE(...) printf(__VA_ARGS__)
#endif /* 日志功能结束 */
```

正例（注释即条件，可检索、可配对）：

```c
#ifdef ENABLE_UART_DMA
void uart_dma_start(void);
#endif /* ENABLE_UART_DMA */

#if defined(USE_LOG_VERBOSE) && !defined(RELEASE_BUILD)
#define LOG_TRACE(...) printf(__VA_ARGS__)
#endif /* USE_LOG_VERBOSE && !RELEASE_BUILD */
```

嵌套示例（`#endif` 按最近的 `#if` 配对书写）：

```c
#ifdef ENABLE_UART_DMA
#if defined(USE_LOG_VERBOSE) && !defined(RELEASE_BUILD)
#define UART_DMA_TRACE(...) printf(__VA_ARGS__)
#endif /* USE_LOG_VERBOSE && !RELEASE_BUILD */
void uart_dma_start(void);
#endif /* ENABLE_UART_DMA */
```

## 3. 命名

### 3.1 通用规则

- 函数和方法使用 `snake_case`，动作在前，例如 `network_start()`、`state_encode()`。
- C++ 类型使用 `PascalCase`，例如 `PowerService`、`AppCommand`。
- C 类型使用 `snake_case_t`，例如 `app_command_t`。
- C++ 枚举值使用 `PascalCase`，例如 `AppError::QueueFull`。
- C 枚举值和宏使用 `UPPER_SNAKE_CASE`，并带模块前缀。
- C++ 编译期常量使用带 `k` 前缀的 `PascalCase`，例如 `kMaxPayloadBytes`。
- 函数参数和局部变量使用 `snake_case`。
- C++ 成员变量使用 `snake_case_`，例如 `mqtt_connected_`。
- 布尔名称表达真假含义，例如 `is_connected`、`has_fault_`。
- 数值名称带单位，例如 `_ms`、`_mm`、`_rpm`、`_hz`、`_bytes`。
- 禁止 C++ 函数或变量使用 `camelCase`，例如 `setOutput()`、`mqttConnected`。
- 除协议、硬件手册和外部 API 已固定的名称外，只使用第 3.1.1 节缩写表中的公认缩写。未列出的单词默认使用完整拼写；新增缩写必须先补充到本表。

### 3.1.1 缩写规则与对照表

- 仅使用行业公认缩写，禁止自创；同一单词在本工程内默认只对应一个缩写，避免歧义。
- 缩写统一使用小写；宏定义使用全大写。缩写只用于标识符，注释中写完整单词。
- `temperature` 使用 `temp`，`temporary` 使用 `tmp`，两者不得混用。
- `rev` 可表示 `reverse`（反转）或 `revision`（版本修订号），必须由上下文明确区分；同一标识符中不得同时承载两种含义。
- `interrupt` 的缩写 `int` 不得单独作为标识符；它只能作为组合词的一部分，例如 `int_sts`。中断服务函数使用 `isr`。
- `number` 默认使用 `num`；`n` 只用于局部循环或数学表达中含义明确的数量。
- `width` 的 `w` 只用于明确的尺寸组合；普通业务变量优先使用 `width`，避免单字母名称失去语义。
- `complete` 的状态名称使用 `done`，避免 `cmp` 与 `compare` 混淆。
- 较短且本身清晰的单词不缩写，例如 `new`、`old`、`fault`。

| 原单词                    | 缩写         | 说明（适用场景）     |
| ------------------------- | ------------ | -------------------- |
| control                   | `ctrl`     | 控制                 |
| controller                | `ctl`      | 控制器               |
| command                   | `cmd`      | 命令                 |
| current                   | `curr/cur` | 电流/当前            |
| reference                 | `ref`      | 参考值、给定         |
| feedback                  | `fb`       | 反馈                 |
| forward                   | `fwd`      | 正向                 |
| reverse                   | `rev`      | 反转                 |
| velocity                  | `vel`      | 速度                 |
| speed                     | `spd`      | 转速、速率           |
| position                  | `pos`      | 位置                 |
| angle                     | `ang`      | 角度                 |
| torque                    | `trq`      | 扭矩                 |
| flux                      | `flx`      | 磁链                 |
| phase                     | `ph`       | 相                   |
| enable                    | `en`       | 使能                 |
| disable                   | `dis`      | 关闭                 |
| ready                     | `rdy`      | 就绪                 |
| reset                     | `rst`      | 复位                 |
| error                     | `err`      | 错误                 |
| status                    | `sts`      | 状态                 |
| trigger                   | `trig`     | 触发                 |
| sample                    | `samp`     | 采样                 |
| signal                    | `sig`      | 信号                 |
| offset                    | `offs`     | 偏移                 |
| filter                    | `filt`     | 滤波器               |
| average                   | `avg`      | 平均值               |
| maximum                   | `max`      | 最大值               |
| minimum                   | `min`      | 最小值               |
| threshold                 | `thresh`   | 阈值                 |
| detect                    | `det`      | 检测                 |
| interrupt                 | `int`      | 仅作为组合词的一部分 |
| interrupt service routine | `isr`      | 中断服务函数         |
| acknowledge               | `ack`      | 应答                 |
| request                   | `req`      | 请求                 |
| response                  | `rsp`      | 响应                 |
| clock                     | `clk`      | 时钟                 |
| synchronize               | `sync`     | 同步                 |
| asynchronous              | `async`    | 异步                 |
| period                    | `per`      | 周期                 |
| width                     | `w`        | 明确的尺寸组合       |
| timeout                   | `tout`     | 超时                 |
| busy                      | `bsy`      | 忙                   |
| register                  | `reg`      | 寄存器               |
| address                   | `addr`     | 地址                 |
| data                      | `dat`      | 数据                 |
| buffer                    | `buf`      | 缓冲区               |
| pointer                   | `ptr`      | 指针                 |
| index                     | `idx`      | 索引                 |
| number                    | `num`      | 数量                 |
| channel                   | `ch`       | 通道                 |
| transmit                  | `tx`       | 发送                 |
| receive                   | `rx`       | 接收                 |
| master                    | `mst`      | 主机                 |
| slave                     | `slv`      | 从机                 |
| device                    | `dev`      | 设备                 |
| module                    | `mod`      | 模块                 |
| hardware                  | `hw`       | 硬件                 |
| software                  | `sw`       | 软件                 |
| version                   | `ver`      | 版本                 |
| revision                  | `rev`      | 版本修订号           |
| board                     | `brd`      | 板子                 |
| length                    | `len`      | 长度                 |
| count                     | `cnt`      | 计数                 |
| size                      | `sz`       | 大小                 |
| block                     | `blk`      | 块                   |
| frame                     | `frm`      | 帧                   |
| packet                    | `pkt`      | 数据包               |
| message                   | `msg`      | 消息                 |
| checksum                  | `chksum`   | 校验和               |
| cyclic redundancy check   | `crc`      | CRC 校验             |
| temperature               | `temp`     | 温度                 |
| temporary                 | `tmp`      | 临时变量             |
| next                      | `nxt`      | 下一个               |
| previous                  | `prev`     | 上一个               |
| flag                      | `flg`      | 标志位               |
| select                    | `sel`      | 选择                 |
| high                      | `hi`       | 高电平               |
| low                       | `lo`       | 低电平               |
| overflow                  | `ovf`      | 溢出                 |
| underflow                 | `unf`      | 下溢                 |
| complete                  | `done`     | 完成状态             |
| calculate                 | `calc`     | 计算                 |
| coefficient               | `coeff`    | 系数                 |
| parameter                 | `param`    | 参数                 |
| variable                  | `var`      | 变量                 |
| input                     | `in`       | 输入                 |
| output                    | `out`      | 输出                 |
| input/output              | `io`       | IO                   |
| matrix                    | `mat`      | 矩阵                 |
| transform                 | `tr`       | 变换                 |
| configuration             | `cfg`      | 配置                 |
| calibration               | `cal`      | 校准                 |
| identification            | `id`       | 标识或 ID            |
| information               | `info`     | 信息                 |
| communication             | `comm`     | 通信                 |
| diagnostic                | `diag`     | 诊断                 |
| direction                 | `dir`      | 方向                 |
| result                    | `res`      | 结果                 |
| snapshot                  | `snap`     | 简介                 |
| source                    | `src`      | 源                   |
| callback                  | `cb`       | 回调                 |
| acceleration              | `accel`    | 加速度               |
| deceleration              | `decel`    | 减速度               |
| argument                  | `arg`      | 实参、透传指针       |
| specification             | `spec`     | 规格描述             |
| percent                   | `pct`      | 百分比               |
| application               | `app`      | 应用层实例           |
| effective                 | `eff`      |                      |
| implementation            | `impl`     |                      |
| value                     | `val`      |                      |
| quadrature                | `quad`     |                      |
| encoder                   | `enc`      |                      |
| decoder                   | `dec`      |                      |
| config                    | `cfg`      |                      |
| service                   | `svc`      |                      |
| context                   | `ctx`      |                      |
| distance                  | `dist`     | 距离                 |
| address                   | `addr`     |                      |
| protocol                  | `proto`    |                      |
| packet                    | `pkt`     |                      |
| frame                     | `frm`      |                      |
| message                   | `msg`     |                      |
| version                   | `ver`      |                      |
| response                  | `resp`    |                      |

组合示例：

```c
ctrl_loop        // control loop
curr_ref         // current reference
spd_fb           // speed feedback
ang_samp_buf     // angle sample buffer
adc_thresh       // ADC threshold
dev_rst          // device reset
tx_buf           // transmit buffer
fault_sts        // fault status
filt_gain        // filter gain
```

### 3.2 C/C++ 对照

| 对象          | C                         | C++                            |
| ------------- | ------------------------- | ------------------------------ |
| 结构体/类     | `app_state_t`           | `AppState`、`PowerService` |
| 函数/方法     | `app_state_init()`      | `update_state()`             |
| 枚举类型      | `app_error_t`           | `AppError`                   |
| 枚举值        | `APP_ERROR_NONE`        | `AppError::None`             |
| 参数/局部变量 | `mqtt_connected`        | `mqtt_connected`             |
| 成员变量      | 不适用                    | `mqtt_connected_`            |
| 编译期常量    | `APP_MAX_PAYLOAD_BYTES` | `kMaxPayloadBytes`           |

### 3.3 C 全局名称

- 文件内 `static` 变量以 `_` 结尾，例如 `static uint32_t retry_count_;`。
- 经架构批准的跨文件 C 全局变量以 `g_` 开头，例如 `g_system_tick`。
- 禁止无 `static` 且无 `g_` 前缀的 C 全局变量。

### 3.4 extern 与全局变量

- 实际开发中不希望看到任何 `extern` 字样的全局变量。
- 跨文件共享状态应通过函数接口（getter / setter、初始化或查询函数）访问，而不是直接暴露全局变量。
- 如确需跨文件全局变量，必须经架构批准，使用 `g_` 前缀并在头文件中声明；禁止在源文件中通过 `extern` 直接引用其他 `.c` 文件定义的变量。
- 代码评审中看到 `extern` 全局变量时，应当要求消除或说明其架构必要性。

### 3.5 C++ 文件作用域名称

- C++ 不声明裸全局变量。
- 文件内部常量放入匿名命名空间，并使用 `constexpr`。
- C++ 自由函数放入具名命名空间；命名空间最多两层。

## 4. 声明风格

### 4.1 C 结构体与枚举

- 统一使用带 tag 的 typedef，不使用匿名 `typedef struct`。
- 结构体 tag 与 typedef 名保持对应。
- C 结构体成员使用 `snake_case`，不添加 `_` 后缀。
- C 枚举使用带 tag 的 typedef，枚举值带模块前缀。

```c
// tag 与 typedef 名对应，避免匿名类型混淆
typedef enum app_error {
    APP_ERROR_NONE = 0, // 带模块前缀，防止命名冲突
    APP_ERROR_QUEUE_FULL,
} app_error_t;

// 成员使用 snake_case，不加 _ 后缀
typedef struct app_state {
    uint32_t revision;
    bool mqtt_connected;
} app_state_t;

// snake_case，动作在前
app_error_t app_state_init(app_state_t *state);
```

### 4.2 C++ 结构体、类与枚举

- 纯数据聚合使用 `struct`，具有不变量或行为的类型使用 `class`。
- 不使用 `typedef struct`。
- 枚举使用 `enum class`，并显式指定底层类型。
- 类的访问区顺序为 `public`、`protected`、`private`；本项目通常不使用 `protected`。
- 构造函数、析构函数及复制/移动操作需要特殊语义时显式声明。

```cpp
// 显式底层类型，控制存储大小
enum class AppError : uint8_t {
    None = 0,
    QueueFull,
};

// 纯数据聚合使用 struct
struct AppState {
    uint32_t revision_;
    bool mqtt_connected_;
};

// 含行为或不变量的类型使用 class
class PowerService
{
  public:
    // 只读输入用 const &
    AppError update_state(const AppState &state);

  private:
    AppState state_{}; // 默认初始化，避免未定义值
};
```

### 4.3 volatile 与原子操作

- `volatile` 只用于 MMIO 外设寄存器和 DMA 描述符等"硬件可见、编译器不可见"的存储，防止读写被优化掉；不得用它做跨核/中断共享数据的同步。
- 多字节寄存器、DMA 缓冲区和跨核数据注意对齐、缓存一致性和内存顺序。
- 位掩码和移位操作使用无符号类型及具名常量，避免魔法数字。
- 中断与主循环间共享的标志使用原子量或 RTOS 提供的临界区保护 API，禁止用 `volatile` 代替原子量或临界区。支持 C11 的工具链使用 `_Atomic`；不支持 C11 原子量的平台使用封装的等价原子原语或 RTOS 临界区。
- 临界区只保护最短的读写操作，不在临界区内调用外部 API、日志或可能阻塞的函数。
- 不假设编译器的原子性，明确使用原子类型或同步原语。

示例：

```cpp
// 寄存器访问必须 volatile
volatile uint32_t *const GPIO_REG = (volatile uint32_t *)0x60003000;

// 中断与主循环间共享标志用 C11 原子量；不支持 C11 的工具链改用封装原子原语或 RTOS 临界区
static _Atomic bool data_ready_ = false; /**< ISR 中写入，主循环读取。 */

void isr_handler()
{
    data_ready_ = true; // 原子量写入，读写两侧均有明确的内存顺序语义
}
```

### 4.4 static 文件作用域状态的组织

- 文件作用域变量必须使用 `static` 限制链接范围，命名遵循 3.3 节的 `_` 后缀规则。
- 单个源文件内零散的 `static` 变量建议不超过 5 个；超过时应收敛为一个 `static` 结构体实例，由单一符号承载模块状态。
- 状态结构体只收纳同一职责的数据，禁止把互不相关的变量塞进同一结构体凑数。
- 结构体类型定义放在源文件内部（C）或匿名命名空间（C++），不进入头文件。
- 结构体实例整体零初始化，或提供统一的 `xxx_init()` / `xxx_reset()`，便于整体复位与审计。
- 收敛为结构体不改变并发语义：ISR/task 共享成员仍按 4.3 节使用原子量或临界区保护。

反例（零散 static，归属与复位范围难以审查）：

```c
static uint32_t retry_count_;
static bool     mqtt_connected_;
static int32_t  target_pos_mm_;
static int32_t  current_pos_mm_;
static uint32_t last_move_ms_;
static bool     is_moving_;
```

正例（单一结构体承载模块状态）：

```c
// 收敛同一职责的模块状态，单一符号便于复位与并发审查
typedef struct tray_state {
    int32_t  target_pos_mm;  /**< 目标位置。 */
    int32_t  current_pos_mm; /**< 当前位置。 */
    uint32_t last_move_ms;   /**< 上次运动时间戳。 */
    bool     is_moving;      /**< 是否运动中。 */
} tray_state_t;

static tray_state_t tray_state_; /**< 小桌板模块状态，仅本文件访问。 */
```

### 4.5 结构体成员的拆分与嵌套

- 结构体直接成员建议不超过 10 个；超过 15 个必须审查，并在代码评审中说明无法按职责拆分的原因。
- 成员持续增加时，按职责拆分为嵌套的子结构体，子结构体命名应能独立表达职责，例如 `motion`、`fault`、`comm`，不使用 `misc`、`other`、`data` 等无意义分组名。
- 拆分依据按优先级排列：职责边界 > 并发域（是否 ISR/task 共享）> 生命周期（是否需要整体复位）> 类型对齐。"并发域"优先的动机是 RAM/缓存：ISR 热路径频繁访问的成员应与冷配置分离布局，减少缓存行污染，避免为凑对齐把热状态与冷配置混排。
- 嵌套层级不超过 2 层，避免访问路径过长；子结构体同样遵循 4.1 节（C）或 4.2 节（C++）的命名与声明规则。
- 访问路径（`a.b.c.d` 形式）超过 2 层点号必须审查；多层取值优先经具名中间变量解构，禁止在同一表达式里连续穿透成员。
- 拆分后复位、清零、持久化可按子结构体粒度进行，例如 `tray_state_.fault = (tray_fault_t){0};`。
- 嵌套拆分不改变并发语义：ISR/task 共享成员仍按 4.3 节使用原子量或临界区保护。
- 禁止为凑结构拆出只有单个成员、无法独立说明职责的子结构体。
- 协议 DTO 豁免：与外部协议字段一一镜像的命令/快照结构（`has_`/值对形态）豁免成员数阈值，不按职责拆分；须在类型 Doxygen 注释中声明"协议 DTO：镜像 <协议/JSON 契约>，不按职责拆分"，作为评审落档依据。
- 布局规则：同一子结构体内成员按对齐需求降序排列（指针/64 位在前，`bool`/`uint8_t` 在后），控制 padding；需要 wire 格式精确匹配内存布局的场景除外（见第 6 节 packed 禁令，wire 格式一律走字节组装/拆解函数，不依赖内存布局）。

反例（成员无限增加，职责混杂，复位范围与并发域难以审查）：

```c
typedef struct tray_state {
    int32_t  target_pos_mm;   /**< 目标位置。 */
    int32_t  current_pos_mm;  /**< 当前位置。 */
    uint32_t last_move_ms;    /**< 上次运动时间戳。 */
    bool     is_moving;       /**< 是否运动中。 */
    uint16_t fault_code;      /**< 当前故障码。 */
    uint32_t fault_count;     /**< 故障累计次数。 */
    uint8_t  gear;            /**< 当前档位。 */
    uint32_t gear_stamp_ms;   /**< 档位更新时间戳。 */
    /* 后续成员仍在继续增加…… */
} tray_state_t;
```

正例（按职责嵌套拆分，子结构体可独立复位与审计）：

```c
// 子结构体各自表达一个职责，命名可独立理解
typedef struct tray_motion {
    int32_t  target_pos_mm;  /**< 目标位置。 */
    int32_t  current_pos_mm; /**< 当前位置。 */
    uint32_t last_move_ms;   /**< 上次运动时间戳。 */
    bool     is_moving;      /**< 是否运动中。 */
} tray_motion_t;

typedef struct tray_fault {
    uint16_t code;           /**< 当前故障码。 */
    uint32_t count;          /**< 故障累计次数。 */
} tray_fault_t;

typedef struct tray_state {
    tray_motion_t motion;    /**< 运动控制状态。 */
    tray_fault_t  fault;     /**< 故障记录状态。 */
} tray_state_t;

static tray_state_t tray_state_; /**< 小桌板模块状态，仅本文件访问。 */
```

## 5. 函数与参数

- C++ 成员函数和自由函数均使用 `snake_case`。
- 输入对象使用 `const` 指针或 `const` 引用，除非函数需要修改对象。
- 缓冲区参数按“指针、长度”相邻排列，例如 `const uint8_t *data, size_t size`。
- 输出缓冲区按“指针、容量、实际长度”排列。
- 指针星号、引用符号靠近变量名（与 `.clang-format` 的 `PointerAlignment: Right` 一致），例如 `const uint8_t *data`、`const AppState &state`。
- getter 使用 `snake_case` 名词或 `is_`/`has_` 前缀，不添加 `get_`，除非需要与平台 SDK 或第三方库既有接口保持一致。
- setter 使用 `set_` 前缀，例如 `set_output()`。

### 5.1 函数组织

- 一个函数只完成一个清晰动作，函数名应能准确概括其全部行为。
- 按独立职责、状态迁移、协议阶段或错误处理阶段拆分函数，不按行数机械切段。
- 函数正文建议不超过 40 行；超过 60 行必须审查，并在代码评审中说明无法继续拆分的原因。
- 条件和循环嵌套建议不超过 3 层；优先使用参数校验和提前返回降低嵌套。
- 复杂流程由短小的具名步骤组成，顶层函数只表达执行顺序和关键失败路径。
- 拆出的私有函数必须具有明确语义，禁止使用 `part1()`、`helper1()`、`process_misc()` 等无法表达职责的名称。
- 不为满足行数要求创建只有一次简单转发、不能独立说明职责的函数。
- 重复的错误清理可以集中，但不得用单个通用函数隐藏不同硬件安全语义。

示例：

```cpp
// 表达执行顺序与关键失败路径，子函数承担单一职责
AppError PowerService::apply_command(const AppCommand &command)
{
    // 先校验，失败立即返回，降低嵌套
    const AppError validation_error = validate_command(command);
    if (validation_error != AppError::None) {
        return validation_error;
    }

    // 硬件写入失败进入故障状态
    const AppError write_error = write_output(command);
    if (write_error != AppError::None) {
        enter_hardware_fault(write_error);
        return write_error;
    }

    // 前置步骤成功后更新状态
    update_applied_state(command);
    return AppError::None;
}
```

### 5.2 上下文约束（ISR、task 与 callback）

- 标为 ISR 的函数、callback 或 tick 必须满足：
  - 不阻塞、不睡眠、不调用非 ISR-safe API。
  - 不分配动态内存、不格式化字符串、不输出日志。
  - 只执行有界、确定性的最短工作；耗时业务通过 queue 交给 task。
- task 循环必须有阻塞点或明确周期，禁止无延时忙等。
- 异步 callback 只做解析和非阻塞入队，不直接修改业务状态或硬件寄存器。
- 接口存在调用上下文要求时使用 `@note` 标明（见第 8 节）。

项目应在架构文档中明确每个 task 的优先级、栈预算、看门狗策略和通信对象。

### 5.3 启动流程与初始化

嵌入式系统应定义清晰的启动流程，每个阶段职责单一、顺序明确、失败路径可控。

#### 启动阶段划分

| 阶段                          | 职责                                       | 失败处理                               |
| ----------------------------- | ------------------------------------------ | -------------------------------------- |
| **1. 硬件 early init**  | CPU 时钟、最小 RAM 配置、看门狗初始化      | 硬件复位或进入 bootloader              |
| **2. 内核/RTOS 初始化** | 调度器启动、内存池创建、中断向量表         | 系统停机，记录复位原因                 |
| **3. 驱动层初始化**     | 外设驱动初始化（UART、SPI、I2C、定时器等） | 禁用该外设，记录错误，继续启动其他模块 |
| **4. 存储初始化**       | NVS、Flash 分区、参数加载                  | 使用默认配置，标记需恢复出厂设置       |
| **5. 中间件初始化**     | 网络栈、协议栈、通信服务                   | 延迟初始化或进入离线模式               |
| **6. 业务服务启动**     | 应用任务创建、状态机初始化                 | 标记服务不可用，允许降级运行           |
| **7. 就绪通知**         | 上报设备上线、允许外部命令                 | 看门狗启用，进入主循环                 |

#### 初始化顺序原则

- **自底向上**：先底层硬件，再上层服务。
- **依赖优先**：被依赖的模块先初始化。
- **最小集启动**：核心功能先启动，可选功能后初始化。
- **失败隔离**：单个模块初始化失败不应导致系统完全停机（关键安全模块除外）。

#### 任务创建规范

- 主任务或核心服务任务在 `app_main()` 或等效入口点创建。
- 可选或低优先级任务延迟创建，或按需动态创建。
- 每个任务必须明确：优先级、栈大小、入口函数、通信对象（queue/semaphore/mutex）。
- 任务创建失败必须记录日志并进入安全态，禁止静默失败。

示例：

```c
// 清晰的启动流程：分层、有序、可审计
esp_err_t app_main(void)
{
    // Stage 1: 硬件 early init
    ESP_ERROR_CHECK(init_clock_and_wdt());

    // Stage 2: 驱动层初始化
    const esp_err_t uart_err = init_uart_driver();
    if (uart_err != ESP_OK) {
        APP_LOGE(TAG, "UART driver init failed: %s, fallback to logging only",
                 esp_err_to_name(uart_err));
    }

    // Stage 3: 存储初始化（允许使用默认配置）
    const esp_err_t nvs_err = init_nvs_and_load_config();
    if (nvs_err != ESP_OK) {
        APP_LOGW(TAG, "NVS init failed, using factory defaults");
        apply_factory_config();
    }

    // Stage 4: 创建核心任务
    BaseType_t task_result =
        xTaskCreate(desk_control_task, "desk_ctrl", TASK_STACK_SIZE, NULL, TASK_PRIORITY, NULL);
    if (task_result != pdPASS) {
        APP_LOGE(TAG, "Failed to create desk control task");
        enter_safe_state();
        return ESP_FAIL;
    }

    // Stage 5: 启动看门狗
    ESP_ERROR_CHECK(init_task_watchdog());

    APP_LOGI(TAG, "System ready");
    return ESP_OK;
}
```

#### 初始化失败处理

- **关键模块失败**：硬件复位、进入 bootloader、停机并记录复位原因。
- **非关键模块失败**：记录日志、禁用该模块、系统继续运行（降级模式）。
- **配置加载失败**：使用出厂默认配置，标记需恢复出厂设置。
- **任务创建失败**：进入安全态，输出硬件失败或错误指示。

### 5.4 条件表达式

- 单个 `if`/`while` 的条件项，以及 `return` 返回的布尔表达式，建议不超过 3 个条件项；超过时必须拆分，禁止出现
  `if (a > b && a > c && a < d || a != e || a == f)` 这类多个判断串联的长条件。
- 拆分方式：提取具名布尔变量、谓词函数或使用提前返回，名称表达可独立审查的条件语义，顶层条件或返回值只组合语义化的条件名。
- 拆分时必须保持原有短路求值顺序、指针有效性保护和有副作用的函数调用次数；不能提前计算原本可能被短路跳过的表达式。
- 混合 `&&` 与 `||` 时优先拆分；确需同层组合时必须显式加括号，不依赖运算符优先级（`&&` 高于 `||`）。
- 条件过长需要折行的，同样按本条规定拆分，不用 `&&`/`||` 续行硬撑行宽。

反例（条件项串联、语义不可读、优先级依赖隐式规则）：

```c
if (a > b && a > c && a < d || a != e || a == f) {
    /* …… */
}
```

正例（每个条件有名字，顶层只组合语义）：

```c
const bool a_in_deadband = (a > b) && (a > c) && (a < d);
const bool a_match = (a != e) || (a == f);
if (a_in_deadband || a_match) {
    /* …… */
}
```

`return` 条件拆分示例（先验证指针，再检查状态和范围）：

```c
bool sample_is_usable(const sample_t *sample)
{
    if (sample == NULL || !sample->valid) {
        return false;
    }
    return sample->ready && sample->value >= MIN_VALUE && sample->value <= MAX_VALUE;
}
```

## 6. 常量、数组与转换写法

- C++ 常量写为 `constexpr`；C 常量使用命名 enum、`static const` 或必要宏。
- 代码中使用具名常量，不直接书写难以理解的协议、容量、时间或硬件数值。
- 固定集合使用内置定长数组；跨函数传递数组时使用指针加长度。
- 本地数组元素数量写为 `sizeof(array) / sizeof(array[0])` 或项目统一辅助函数。
- C++ 不使用 C 风格强制转换，使用 `static_cast` 等明确转换。
- 窄化转换单独成句，避免隐藏在复杂表达式中。
- 位掩码和移位操作使用无符号类型及具名常量。
- 赋值或返回时，使用位运算组合多个运行时条件的表达式不超过 3 个组合项；超过时必须按职责拆分，不用续行串接多个三元表达式或位运算来撑行宽。
- 标志位构造优先使用具名掩码和逐项置位；拆分时保持原表达式的结果和各条件的求值次数，不引入对求值顺序的依赖。
- 禁止用 packed struct 直接成员访问做协议映射：部分架构对非对齐访问直接触发异常（如 Xtensa 的 load 对齐检查），wire 格式不得通过强制类型转换叠加在结构体上。协议帧统一使用字节组装/拆解函数访问，wire 格式与内存表示显式分离。
- 位域不用于寄存器/协议映射：位序、跨存储单元分配等均为实现定义行为，不同编译器/目标间不保证一致。

标志位组合示例：

```c
enum {
    SAMPLE_PRESENT = 1U << 0,
    SENSOR_READY   = 1U << 1,
    NEW_FRAME      = 1U << 2,
    DISTANCE_VALID = 1U << 3,
};

uint32_t flags = 0U;
if (sample_present) {
    flags |= SAMPLE_PRESENT;
}
if (ready) {
    flags |= SENSOR_READY;
}
if (new_frame) {
    flags |= NEW_FRAME;
}
if (distance_valid) {
    flags |= DISTANCE_VALID;
}
record.flags = flags;
```

## 7. 字符串写法

- 文本使用固定字符数组和带长度的字符串接口。
- 格式化使用 `snprintf`，不使用 `sprintf`。
- 不使用 `strcpy`、`strcat`、`gets` 等无边界字符串 API。
- 字符数组容量必须包含结尾的 `\0`。
- 字符串字面量不拆分为难以检索的零散片段。

### 7.1 日志规范

- 日志内容使用**英文**，便于国际化协作和工具检索。
- 日志按严重级别分类：`Error`、`Warning`、`Info`、`Debug`、`Verbose`。
- 日志文本不包含敏感信息（密码、密钥、私人数据、生产环境地址）。
- 日志使用项目统一的 TAG 或模块前缀，便于过滤和定位。
- 格式化日志统一使用 `app_log.h` 提供的 `APP_LOGE/W/I/D/V` 接口，而非通用 `printf`；只有 `app_log` 后端适配层直接依赖 ESP-IDF 日志头。
- 日志消息首字母大写，结尾不加标点，使用简洁的祈使句。
- 错误日志包含足够的上下文信息（函数名、错误码、关键变量值）。
- 高频日志（循环、中断、高频任务）使用 `Debug` 或 `Verbose` 级别，或通过编译选项控制。
- 禁止在 ISR、时间敏感的回调或临界区内输出日志。

Examples:

```c
// Good: Clear, concise, informative
APP_LOGE(TAG, "Motor emergency stop failed: %s", esp_err_to_name(err));
APP_LOGW(TAG, "Fan speed below threshold: %d rpm", current_speed);
APP_LOGI(TAG, "WiFi connected, IP: " IPSTR, IP2STR(&ip_info));

// Bad: No context, Chinese text, hardcoded number
APP_LOGE(TAG, "Error occurred");
APP_LOGE(TAG, "电机停止失败");
APP_LOGI(TAG, "Connected");

// ISR-safe: Use flags, defer logging to task context
void isr_handler()
{
    flag_ = true; // Set flag
}
void task_loop()
{
    if (flag_) {
        APP_LOGI(TAG, "ISR event occurred"); // Log in task context
        flag_ = false;
    }
}
```

## 8. 注释与 Doxygen

- 每个 `.c`、`.cpp`、`.h` 文件顶部使用 `/** ... */` Doxygen 文件头。
- 文件头使用 `@file` 声明文件名，`@brief` 说明文件职责；不放置空泛的版权或作者信息。
- 内部类型和内部函数使用 `/** ... */` Doxygen 注释。
- 公开类型和公开函数使用 `/** ... */` Doxygen 注释。
- 参数使用 `@param`，返回值使用 `@return`，错误条件使用 `@retval`。
- 硬件量、时间和容量在注释中注明单位。
- 接口存在调用上下文要求时使用 `@note` 标明 task、callback 或 ISR 上下文。
- 行内注释解释“为什么”，不复述语句本身；能用命名表达的含义不再用注释重复。
- 不保留已失效的注释、被注释掉的代码或无负责人/条件的 TODO。
- 成员变量统一使用 `/**< 说明 */` 尾随注释，覆盖 struct、class、union 成员和 enum 枚举值；保持简短，不使用 `///<`、`/*!<` 等其他写法，例如 `uint8_t applied_bits_{}; /**< 当前已锁存的输出位。 */`。

示例：

```cpp
/**
 * @file power_service.h
 * @brief 电源输出管理与状态更新接口。
 */
```

```cpp
/**
 * @brief 设置指定电源输出。
 *
 * @param output_id 输出编号。
 * @param enabled `true` 表示使能，`false` 表示关闭。
 * @return 操作结果。
 * @note 只能由 power service task 调用。
 */
AppError set_output(OutputId output_id, bool enabled);
```

## 9. Include 顺序

Include 按以下顺序分组，组间空一行：

1. 当前源文件对应的头文件。
2. C/C++ 标准头文件。
3. 平台 SDK 和 RTOS 头文件。
4. 其他组件的公开头文件。
5. 当前组件的私有头文件。

其他要求：

- 同组 include 按字母顺序排列。
- 使用组件公开 include 路径，不使用跨组件 `../` 相对路径。
- 头文件只 include 完成其公开声明所必需的依赖。
- 不依赖传递 include 获取类型或函数声明。
