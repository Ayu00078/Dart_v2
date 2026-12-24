# 项目映射

本文件用于把修改目标对应到配置源、构建目标和运行对象。功能现状与用户用法以[README](../../README.md)及[USART2 协议](../usart2-protocol.md)为准。

## 目录职责

| 路径 | 职责 |
| --- | --- |
| `Core/Inc/`、`Core/Src/` | STM32 HAL/CubeMX 头文件、外设初始化、中断入口和 `main.c` |
| `App/` | 应用分派、飞行状态机、命令解析和默认配置 |
| `Service/` | USART2 控制台、日志记录/格式化/导出、遥测、电源按键与非飞行阶段低电压巡检/PB0 锁存服务 |
| `Module/` | BMI088 驱动、IMU 任务、舵机、蜂鸣器（含低电压单声/四声提示）、电池和 OpenMV 设备实现 |
| `Algorithm/` | 姿态估计数学与开源控制器适配 |
| `Algorithm/bit_open/` | 北理工移植源文件；QEKF（`alg_qekf.c`、`alg_kf.c`、`lib_filter.c`、`lib_math.c`、`lib_matrix.c`）是当前主工程姿态解算的活动依赖；弹道方向估计/反解仍列入编译但不作为当前控制路径反馈 |
| `tests/flight/` | 主机核心、运行时故障注入、舵机停止和移植控制测试 |
| `tools/` | DLG2 导出及上位机日志查看器 |
| `docs/context/` | 动态状态、操作、决策、风险与历史索引 |

## 修改对象与配置关系

| 对象 | 权威入口 | 修改时核对 |
| --- | --- | --- |
| 时钟、引脚、ADC、SPI、TIM、UART | `Dart_v2.ioc` | 对应 `Core/Src` 初始化代码及 Keil 文件清单 |
| Keil 编译配置和源文件 | `MDK-ARM/Dart_v2.uvprojx` | 所有分层源码、include path、目标名和输出名 |
| 应用流程 | `App/dart_app.c`、`App/flight_runtime.c`、`Core/Src/main.c` | 状态门控、回调和任务顺序 |
| 串口命令 | `App/flight_command.c`、`Service/console.c` | [USART2 协议](../usart2-protocol.md)与运行时联测 |
| 舵机逻辑与位置槽位 | `Algorithm/flight_types.h`、`Module/servo_control.c`、`App/flight_config.c` | `Dart_v2.ioc`、`Core/Src/tim.c`、日志顺序和台架命令 |
| RAM 日志和 CSV/DLG2 | `Service/flight_log*`、`Service/log_export.c` | `tools/flight_viewer/flight_data.py`、CLI 导出器和协议格式 |
| IMU 与姿态 | `Module/imu_task.c`、`Module/bmi088.c`、`Algorithm/attitude.c`、`Algorithm/bit_open/alg_qekf.c`、`Algorithm/bit_open/lib_time.h` | SPI/EXTI 配置、样本标志、QEKF 默认参数/种子与 IIR 时间接口、`flight_mode` 发射阶段门控和控制器输入 |
| 低电压巡检、蜂鸣提示与 PB0 锁存 | `Service/power.c/.h`、`Module/buzzer.c/.h`、`Module/battery.c/.h`、`App/dart_app.c` | [D-011](DECISIONS.md#d-011)、[R-003](RISKS.md)、[R-015](RISKS.md)、ADC 4 样本均值/3.3V/1:4 分压、`HAL_GPIO_WritePin(PB0)` 外部电源板、`tests/flight/test_runtime_low_voltage.py` |

## 舵机物理映射

从镖头朝镖尾看，位置枚举/日志槽位固定为 RU=0、LU=1、LD=2、RD=3。引脚见[舵机位置](../../README.md#舵机位置)。`Algorithm/bit_open/wing.c` 按位置混控，飞行输出和 BENCH 命令共用 `Module/servo_control.c` 的 `WriteFrame` 写入定时器通道。

源文件可在命名数组中按枚举索引访问；不得为了视觉排序修改枚举值或 DLG2/CSV 既有槽位。新命令和 CSV 列使用位置名，旧 CSV 输入由主机映射为上述既有槽位。

## 运行调用关系

```text
main.c
└─ DartApp_Init / DartApp_RunOnce
   ├─ App: flight runtime + command dispatch
   ├─ Service: console, telemetry, logging/export, power
   ├─ Module: IMU, servo, buzzer, battery
   └─ Algorithm: bit_open_control adapter -> Algorithm/bit_open dependencies
```

`OPENMV_ENABLE=0U`，因此不运行 OpenMV 握手/接收任务；USART6 外设初始化和驱动实现保留。默认 `FlightConfig_LoadExample` 的 `calibrated=1`，通过配置校验后启动 PWM 并允许布防；该软件标记按用户确认设置，不等同于整机硬件验收。

## 工具与运行对象

| 对象 | 当前证据 |
| --- | --- |
| MCU | STM32F411RET6，见 `Dart_v2.ioc` 和 Keil 目标配置 |
| CubeMX 工程 | `Dart_v2.ioc` |
| Keil 工程/目标 | `MDK-ARM/Dart_v2.uvprojx` / `Dart_v2` |
| 编译器 | 工程采用 Arm Compiler 5；当前构建实际版本见最新[软件验证说明](../flight-control-test.md) |
| 开源参考目录 | 同级 `opensource/北理工开源`；活动构建使用仓库内 `Algorithm/bit_open/`；主工程姿态 QEKF 自 2026-12-24 晚启用，参数/种子与 `dart_v2_test_HandleFlight_v3` 同源，发射阶段按 `flight_mode` 门控 |
| 设备 | STM32F411RET6 配套飞镖控制硬件；具体装配版本、探针与烧录流程待核实 |

## 验证边界

Keil 编译验证源文件清单与目标兼容性；GCC 主机用例验证纯 C 和桩化运行时逻辑。两者均不证明 PA 引脚实际波形、物理方向、机械行程、气动舵效或姿态控制可用。当前状态以 [NOW.md](NOW.md) 和[风险清单](RISKS.md)为准。
