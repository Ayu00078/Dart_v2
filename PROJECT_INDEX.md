# 项目索引

仓库包含 STM32F411RET6 飞镖控制器固件，能力边界和使用入口见 [README.md](README.md)。本文件只负责按任务选择资料。

## 按任务路由

| 任务 | 优先入口 | 需要时再看 |
| --- | --- | --- |
| 协作、写入和验证规则 | [AGENTS.md](AGENTS.md) | 无 |
| 项目能力、引脚和用户操作 | [README.md](README.md) | [USART2 协议](docs/usart2-protocol.md) |
| 接续当前工作 | [docs/context/NOW.md](docs/context/NOW.md) | 对应证据入口 |
| 目录、CubeMX 与 Keil 映射 | [docs/context/MAP.md](docs/context/MAP.md) | `.ioc`、工程清单或命中源码 |
| 构建、串口回收和验证 | [docs/context/RUNBOOK.md](docs/context/RUNBOOK.md) | [软件验证说明](docs/flight-control-test.md) |
| USART2 命令、文本/二进制日志 | [docs/usart2-protocol.md](docs/usart2-protocol.md) | `Service/console.c`、`Service/log_export.c`、主机工具 |
| 舵机引脚、位置命名和台架命令 | [README.md](README.md#舵机位置) | `Algorithm/flight_types.h`、`Module/servo_control.c`、`App/flight_command.c` |
| 状态机、飞行门控和控制器调用 | `App/flight_runtime.c` | `Algorithm/bit_open_control.c`、`Service/telemetry.c` |
| 姿态解算/QEKF、IMU 融合与 `flight_mode` 门控 | `Algorithm/attitude.c`、`Algorithm/bit_open/alg_qekf.c`、`Module/imu_task.c` | [D-010](docs/context/DECISIONS.md#d-010)、[R-014](docs/context/RISKS.md#r-014-主工程-qekf-姿态仅主机与编译验证)、[软件验证说明](docs/flight-control-test.md#当前主机检查)；同源测试工程 `dart_v2_test_HandleFlight_v3` |
| 欠压巡检、蜂鸣提示与 PB0 断电路由 | `Service/power.c`、`Module/buzzer.c`、`Module/battery.c`、`App/dart_app.c` | [D-011](docs/context/DECISIONS.md#d-011)、[R-003](docs/context/RISKS.md)、[R-015](docs/context/RISKS.md#r-015-低电压保护仅主机与编译验证)、[软件验证说明](docs/flight-control-test.md#当前主机检查)、`tests/flight/test_runtime_low_voltage.py` |
| 设备驱动或 PWM 实现 | `Module/` | 对应 CubeMX 外设初始化与 Keil 工程 |
| 评估已确认选择 | [docs/context/DECISIONS.md](docs/context/DECISIONS.md) | 相关实现 |
| 风险和验证缺口 | [docs/context/RISKS.md](docs/context/RISKS.md) | 相关源码和测试 |
| 追溯旧过程 | 先搜索 [docs/context/history/README.md](docs/context/history/README.md) | 只读命中的记录 |

## 当前代码入口

| 功能层 | 目录 | 主要职责 |
| --- | --- | --- |
| 入口 | `Core/Src/main.c` | HAL、时钟、CubeMX 外设初始化和主循环入口 |
| 应用 | `App/` | 应用启动/调度、状态机、命令和默认配置 |
| 服务 | `Service/` | 控制台、遥测、日志导出、RAM 日志和电源流程 |
| 设备模块 | `Module/` | BMI088/IMU、舵机、蜂鸣器、电池及 OpenMV 驱动 |
| 算法 | `Algorithm/` | 姿态数学、北理工移植适配及适配实际引用的开源数值模块 |

CubeMX 配置为 `Dart_v2.ioc`，Keil 构建目标为 `MDK-ARM/Dart_v2.uvprojx`。北理工参考源码位于同级目录 `opensource/北理工开源`；当前移植源码已放入 `Algorithm/bit_open/`，无需在构建时读取同级参考目录。

## 文档事实来源

- 项目用途和用户入口：`README.md`。
- 动态状态和当前验证：`docs/context/NOW.md`、`docs/flight-control-test.md`。
- 目录与配置映射：`docs/context/MAP.md`。
- 操作方法：`docs/context/RUNBOOK.md`。
- 已确认选择：`docs/context/DECISIONS.md`。
- 风险和未核实项：`docs/context/RISKS.md`。
