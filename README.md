# Dart 飞镖控制器

本仓库包含基于 STM32F411RET6、STM32 HAL/CMSIS 和 Keil MDK 的飞镖控制固件。固件当前由应用状态机、设备服务、硬件模块和北理工开源控制移植组成。默认配置按用户确认设为已标定，因此启动四路舵机 PWM，并允许手动布防和 IMU 就绪后的自动布防尝试。该软件标记不代表控制算法、全行程或整机飞行已通过硬件验收。

当前工程入口是 `MDK-ARM/Dart_v2.uvprojx`，CubeMX 配置是 `Dart_v2.ioc`。目录职责和资料路由见 [项目索引](PROJECT_INDEX.md) 与[项目映射](docs/context/MAP.md)。

## 舵机位置

观察方向为从镖头朝镖尾看：

| 位置名 | 引脚 | 定时器通道 |
| --- | --- | --- |
| 右上 RU | PA6 | TIM3_CH1 |
| 左上 LU | PA1 | TIM2_CH2 |
| 左下 LD | PA0 | TIM2_CH1 |
| 右下 RD | PA7 | TIM3_CH2 |

源码统一用 `SERVO_LEFT_UP`、`SERVO_RIGHT_UP`、`SERVO_LEFT_DOWN` 和 `SERVO_RIGHT_DOWN`。日志与开源混控的既有槽位顺序仍固定为 RU、LU、LD、RD，以保持 DLG2/CSV 兼容；这个内部顺序不代表从左上开始编号。旧 CSV 的 `1/2/3/4` 列分别归一为 RU/LU/LD/RD。

BENCH 台架命令使用 `LU <微秒>`、`RU <微秒>`、`LD <微秒>` 和 `RD <微秒>`。旧数字通道命令会被拒绝。当前装配的四路机械中位为 **1620 μs**，脉宽增加时尾翼均逆时针转动。1420–1820 μs 是暂用软件范围，机械安全行程待核实。见[实测约定](docs/context/DECISIONS.md#d-007)。

### 三轴混控

姿态偏差为设定值减去串口同源的实际值，按最短角差计算。下表表示角度环生效、角速度为零且无历史干扰时的单轴纠偏方向。`+` 表示尾翼逆时针偏转，`−` 表示顺时针偏转。

| 偏差 | RU | LU | LD | RD | 期望镖体动作 |
| --- | --- | --- | --- | --- | --- |
| 正 Pitch | + | − | − | + | 抬头 |
| 负 Pitch | − | + | + | − | 低头 |
| 正 Yaw | − | − | + | + | 左转 |
| 负 Yaw | + | + | − | − | 右转 |
| 正 Roll | + | + | + | + | 顺时针转动 |
| 负 Roll | − | − | − | − | 逆时针转动 |

混控使用角速度环输出，各轴分量分别查表后叠加、限幅。发射后 **超过 500 ms** 时，Pitch 按设计关闭角度环，角速度目标为零；此时静态 Pitch 偏差本身不产生纠偏。Yaw 和 Roll 继续按姿态目标控制。见[阶段约定](docs/context/DECISIONS.md#d-008)。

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

## 控制参数与时序（2026-12-24）

活动控制器已应用固定台架验证的 LpfSweep 最终配置：h/v 速率环 `fuzzy_h_kp`、`fuzzy_v_kp` 全 7 档 **0.2**；h/v 模糊速率环 `fuzzy_h_kd`、`fuzzy_v_kd` 表整体 **×0.2**；仅对送速率内环的 X/Y/Z 陀螺反馈副本加一阶低通，`RATE_GYRO_LPF_PARAM=80.0f`（α=`fc·dt/(1+fc·dt)`，约 0.286@5 ms、τ≈17.5 ms，**不是 80 Hz −3 dB**）。Roll 表、外环、Stage2 纯 D PID、Ki/Kf、模糊规则、sqrt 映射、混控与限幅不变。Roll 有效增益下降是已知副作用，未补偿。

PID、模糊 PID、前馈/微分和反馈低通统一使用**相邻有效控制更新的 DWT 实测步长**，不再使用固定 1 ms；首次有效更新使用本轮 5–10 ms 门控间隔，门控跳过/等待新样本不推进 PID 时钟，由下一次 dt 覆盖；不额外限制控制间隔上限。布防/复位时全量清零 PID、误差与滤波状态。`BitOpenControlLog.pid_dt_s` 仅内部一致性/测试用，不进入 CSV/DLG2。自动布防、发射保护、状态机、PWM 帧、串口协议与日志布局均未改动；详见 [D-009](docs/context/DECISIONS.md#d-009) 与[软件验证说明](docs/flight-control-test.md#当前主机检查)。

**该配置目前只有固定台架/静态数据支撑，不是可飞授权。** 与 LpfSweep 同参数的带舵机固定台架 40 Hz 结果（fin 步长 RMS 3.50°/2.94°，与 LpfSweep 同采样参考 3.65°/2.93° 吻合）仅说明静态残差没有回退；5 ms 全速残差/LPF 相位、真实 PWM/舵机轴/机械/供电、Roll 闭环、大误差方向与飞行均未验证。约束见 [R-013](docs/context/RISKS.md#r-013低增益低通控制链仅固定台架静态验证)。

2026-12-24 用户已自行烧录并手持飞镖手动挥动触发一次流程采集（213 条）：自动布防、阈值触发、保护期、4 s 停波、日志与尾段正常，`error=0`，Kp 日志与迁移配置一致；用户确认舵机趋势方向正确。因该次是手持挥动、姿态变化来自手动输入，不作为飞行或静噪验证；5 ms 全速、真实 PWM/舵机轴/机械/供电与闭环稳定性仍待验证，**不得据此飞行**。用户计划后续将姿态解算算法改为 QEKF，尚未实施。

## 当前行为与限制

- BMI088 完成静止校准后进入 BENCH；默认配置 `calibrated=1`，状态查询应显示 `CALIBRATED`，四路舵机 PWM 启动，台架命令可用，手动布防及 IMU 就绪约 3 秒后的自动布防尝试通过该配置门控。
- USART2 使用 115200、8N1、无流控和 CRLF 命令。当前命令及日志帧以 [USART2 协议](docs/usart2-protocol.md) 为准。
- 串口三轴读数以 BMI088 姿态估计为准，字段对应关系见 [USART2 协议](docs/usart2-protocol.md)。软件测试不证明实际气动响应或整机姿态控制可用。
- DLG2 二进制日志及文本 CSV 通过 RAM 记录导出。旧数字舵机列只在历史 CSV 输入时兼容；新 CSV 使用位置名列。
- 无效配置仍会被门控，拒绝启动 PWM、台架动作和布防。默认配置设为有效是用户对当前参数的确认；Keil 构建和主机测试不能代替舵机波形、机械行程、供电和控制算法的硬件验证。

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
