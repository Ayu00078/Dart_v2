# Dart 飞镖控制器

本仓库包含基于 STM32F411RET6、STM32 HAL/CMSIS 和 Keil MDK 的飞镖控制固件。固件当前由应用状态机、设备服务、硬件模块和北理工开源控制移植组成。默认配置仍标记为未标定，因此不会启动舵机 PWM，也不会允许布防；控制算法和机构尚未通过本次重构后的硬件验收。

当前工程入口是 `MDK-ARM/Dart_v2.uvprojx`，CubeMX 配置是 `Dart_v2.ioc`。目录职责和资料路由见 [项目索引](PROJECT_INDEX.md) 与[项目映射](docs/context/MAP.md)。

## 舵机位置

观察方向为从镖头朝镖尾看：

| 位置名 | 引脚 | 定时器通道 |
| --- | --- | --- |
| 左上 LU | PA1 | TIM2_CH2 |
| 右上 RU | PA0 | TIM2_CH1 |
| 左下 LD | PA6 | TIM3_CH1 |
| 右下 RD | PA7 | TIM3_CH2 |

源码统一用 `SERVO_LEFT_UP`、`SERVO_RIGHT_UP`、`SERVO_LEFT_DOWN` 和 `SERVO_RIGHT_DOWN`。日志与开源混控的既有槽位顺序仍固定为 RU、LU、LD、RD，以保持 DLG2/CSV 兼容；这个内部顺序不代表从左上开始编号。旧 CSV 的 `1/2/3/4` 列分别归一为 RU/LU/LD/RD。

BENCH 台架命令使用 `LU <微秒>`、`RU <微秒>`、`LD <微秒>` 和 `RD <微秒>`。旧数字通道命令会被拒绝。当前装配的四路机械中位为 **1620 μs**，脉宽增加时尾翼均逆时针转动。1420–1820 μs 是暂用软件范围，机械安全行程待核实。见[实测约定](docs/context/DECISIONS.md#d-007)。

## 软件结构

```text
Core/Src/main.c       HAL/时钟/外设初始化和应用入口
App/                  应用启动、调度、飞行状态机、命令与配置
Service/              USART2 控制台、日志、遥测、电源流程
Module/               BMI088/IMU、舵机、蜂鸣器、电池、OpenMV 设备模块
Algorithm/            姿态数学与北理工开源控制器适配
Algorithm/bit_open/   当前移植适配实际引用的开源算法和数值依赖
```

`main.c` 负责启动 CubeMX 外设并将主循环交给 `DartApp_RunOnce`；中断回调在应用层分派给各模块。默认禁用 OpenMV 运行任务，但保留 USART6 初始化和驱动接口。项目没有引入 RTOS 或额外软件框架。

## 当前行为与限制

- BMI088 完成静止校准后进入 BENCH；默认示例配置 `calibrated=0`，状态查询应显示 `CONFIG_UNCALIBRATED`，舵机 PWM 不启动，台架命令和布防均被拒绝。
- USART2 使用 115200、8N1、无流控和 CRLF 命令。当前命令及日志帧以 [USART2 协议](docs/usart2-protocol.md) 为准。
- 串口三轴读数以 BMI088 姿态估计为准，字段对应关系见 [USART2 协议](docs/usart2-protocol.md)。当前工作区的控制器改动尚未完成验证，不能据此认定整机姿态控制可用。
- DLG2 二进制日志及文本 CSV 通过 RAM 记录导出。旧数字舵机列只在历史 CSV 输入时兼容；新 CSV 使用位置名列。
- 未标定门控是软件保护。Keil 构建和主机测试不能代替舵机波形、机械行程、供电和控制算法的硬件验证。

构建方法见[操作手册](docs/context/RUNBOOK.md)，本次及当前软件检查证据见[软件验证说明](docs/flight-control-test.md)，尚存风险见[风险清单](docs/context/RISKS.md)。

## 代码与协作入口

| 任务 | 入口 |
| --- | --- |
| 修改长期协作约定 | [AGENTS.md](AGENTS.md) |
| 查找资料和模块 | [PROJECT_INDEX.md](PROJECT_INDEX.md) |
| 查看当前状态 | [docs/context/NOW.md](docs/context/NOW.md) |
| 修改引脚、时钟或 CubeMX 外设 | [Dart_v2.ioc](Dart_v2.ioc)、生成的 `Core/Src` 初始化文件及 [Keil 工程](MDK-ARM/Dart_v2.uvprojx) |
| 修改飞行状态、命令或配置 | `App/` |
| 修改串口、日志、电源服务 | `Service/` |
| 修改传感器、执行器或设备驱动 | `Module/` |
| 修改姿态数学或控制适配 | `Algorithm/` |
| 查构建、串口回收和验证步骤 | [docs/context/RUNBOOK.md](docs/context/RUNBOOK.md) |

主机侧日志查看器位于 `tools/flight_viewer/`，命令行导出器位于 `tools/flight_log.py`。源码目录、配置关系及工程文件清单见[项目映射](docs/context/MAP.md)。
