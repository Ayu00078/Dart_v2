# 项目索引

## 项目定位

本仓库是基于 STM32F411RET6 的机器人飞镖控制器固件。项目用途、现有能力和用户交互入口见 [README.md](README.md)。本文件只负责条件路由，不复制专题正文，也不是接手任务时必须逐项读取的清单。

## 按任务选择资料

| 当前任务 | 优先读取 | 需要时再读取 |
| --- | --- | --- |
| 确认协作、读取、写入或验证规则 | [AGENTS.md](AGENTS.md) | 无 |
| 了解项目用途、硬件能力或用户操作 | [README.md](README.md) 对应章节 | 相关源码符号或配置片段 |
| 接续当前开发工作 | [docs/context/NOW.md](docs/context/NOW.md) | 其中列出的证据入口 |
| 定位目录、工程配置或修改对象 | [docs/context/MAP.md](docs/context/MAP.md) | `Dart_v1.ioc`、Keil 工程或命中的源码片段 |
| 构建、烧录、串口验证或 Git 同步 | [docs/context/RUNBOOK.md](docs/context/RUNBOOK.md) 对应操作 | [README.md](README.md) 中相关协议说明 |
| 为自动化软件实现 USART2 命令、调试行和日志解析 | [docs/usart2-protocol.md](docs/usart2-protocol.md) | 对应 `Core/Src/main.c`、`tools/flight_log.py` |
| 飞镖调试 v1 的串口命令、状态机或硬件试验 | [docs/flight-control-test.md](docs/flight-control-test.md) | [docs/context/NOW.md](docs/context/NOW.md) 当前阶段 |
| 追溯 v2 完整姿态闭环设计 | [docs/flight-control-v2-implementation-plan.md](docs/flight-control-v2-implementation-plan.md) | 该文件是历史设计方案，不代表当前算法可用；当前状态以 [NOW.md](docs/context/NOW.md) 为准 |
| 创建 GitHub 可下载版本 | [docs/context/RUNBOOK.md](docs/context/RUNBOOK.md) 的版本标签章节 | GitHub 标签及源码 ZIP |
| 评估或改变既有选择 | [docs/context/DECISIONS.md](docs/context/DECISIONS.md) | 决策来源及相关实现 |
| 涉及舵机、电源、电池、通信或验证缺口 | [docs/context/RISKS.md](docs/context/RISKS.md) 对应条目 | 对应源码、配置或硬件证据 |
| 追溯已归档过程 | 先搜索 [docs/context/history/README.md](docs/context/history/README.md) | 仅打开命中的历史记录 |

## 代码入口

| 主题 | 首要入口 |
| --- | --- |
| 主循环和用户交互 | `Core/Src/main.c` 中相关函数或命令分支 |
| ADC 电池采样 | `Core/Src/adc.c` 与 `Core/Src/main.c` 中 `ReadBatteryVoltage` |
| 舵机和蜂鸣器 PWM | `Core/Src/tim.c` 与 `Core/Src/main.c` 中 PWM 控制函数 |
| USART2/USART6 | `Core/Src/usart.c` 与 UART 回调 |
| OpenMV | `Core/Src/openmv_task.c`、`Core/Inc/openmv_task.h` |
| BMI088 与姿态 | `Core/Src/bmi088.c`、`imu_task.c`、`attitude.c` |
| 引脚、时钟和 CubeMX 配置 | `Dart_v1.ioc`，再核对对应生成源码 |
| Keil 构建目标 | `MDK-ARM/Dart_v1.uvprojx` |

## 当前未设立的文档

- `PROJECT_NOTES.md`：当前无独立用途，不创建。
- 专题历史正文：当前没有需要归档的独立记录；仅保留历史索引入口。
