# Dart 飞镖控制器

本仓库包含基于 STM32F411RET6、STM32 HAL/CMSIS 和 Keil MDK 的飞镖控制固件。固件当前由应用状态机、设备服务、硬件模块和北理工开源控制移植组成；姿态解算使用北理工开源 QEKF（2026-12-24 晚由 Mahony 迁移，见[姿态解算 QEKF](#姿态解算-qekf2026-12-24-晚)）。默认配置按用户确认设为已标定，因此启动四路舵机 PWM，并允许手动布防和 IMU 就绪后的自动布防尝试。该软件标记不代表控制算法、全行程或整机飞行已通过硬件验收。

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

BENCH 台架命令使用 `LU <微秒>`、`RU <微秒>`、`LD <微秒>` 和 `RD <微秒>`。旧数字通道命令会被拒绝。脉宽增加时尾翼均逆时针转动。四路中点由 `Module/servo_limits.h` 的 `SERVO_PWM_RU_CENTER_US` / `SERVO_PWM_LU_CENTER_US` / `SERVO_PWM_LD_CENTER_US` / `SERVO_PWM_RD_CENTER_US` **独立配置（默认各 1620 μs）**；正负偏转幅度四路共用 `SERVO_PWM_MAX_DEVIATION_US`（当前 240 μs）。每路软件脉宽范围 = 本路中点 ± 共用幅度（默认 1380–1860 μs），机械安全行程待核实。见[实测约定](docs/context/DECISIONS.md#d-007)与 [D-013](docs/context/DECISIONS.md#d-013)。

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

混控使用角速度环输出，各轴分量分别查表后叠加、限幅。发射后 `elapsed_ms` **超过 `BIT_STAGE1_TO_STAGE2_MS`（默认 500 ms）** 时，Pitch 按设计关闭角度环，角速度目标为零；此时静态 Pitch 偏差本身不产生纠偏。Yaw 和 Roll 继续按姿态目标控制。见[阶段约定](docs/context/DECISIONS.md#d-008)与 [D-012](docs/context/DECISIONS.md#d-012)。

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

2026-12-24 用户已自行烧录并手持飞镖手动挥动触发一次流程采集（213 条）：自动布防、阈值触发、保护期、4 s 停波、日志与尾段正常，`error=0`，Kp 日志与迁移配置一致；用户确认舵机趋势方向正确。因该次是手持挥动、姿态变化来自手动输入，不作为飞行或静噪验证；5 ms 全速、真实 PWM/舵机轴/机械/供电与闭环稳定性仍待验证，**不得据此飞行**。用户随后要求把姿态解算算法改为 QEKF；2026-12-24 晚已按用户确认完成，见下节。

## 姿态解算 QEKF（2026-12-24 晚）

主工程姿态解算已由 Mahony 互补滤波切换为北理工开源 QEKF（工程内已有 `Algorithm/bit_open/alg_qekf.c` 等移植/加固实现，`Algorithm/attitude.c` 驱动），参数/种子/接口与独立测试工程 `dart_v2_test_HandleFlight_v3` 同源；决策见 [D-010](docs/context/DECISIONS.md#d-010)，风险见 [R-014](docs/context/RISKS.md#r-014-主工程-qekf-姿态仅主机与编译验证)。

- **参数与种子**：`QEKF_Init(..., 10, 0.01f, 1000, 1, 0.03f)`（同开源 `INS_Init`）；保留上电 1000 样本陀螺零偏校准；静止加速度求 Roll/Pitch、Yaw=0 四元数作为初始前后验种子。X/Y 偏置在线估计、Z 固定 0；外部 Euler 保持原固件 Z-Y-X 口径，不直接采用 QEKF 内部 `.roll/.pitch/.yaw`。
- **发射阶段门控（用户确认保留）**：`IMU_Task` 在发射前 `flight_mode=0` 传 `gravity_feedback=1` 融合加速度；检测到发射触发后 `flight_mode=1`（发射保护/飞行/失重）传 0，QEKF 仅陀螺预测，但保留偏置/协方差/IIR 状态；`IMU_SetFlightMode` 不再清除积分/重建滤波器，结束后可恢复融合。不新增加速度模长或失重门限，沿用 QEKF 内部零向量/卡方/自适应与 LPF 规则。
- **时间与保护**：`lib_time.h` 的 `get_time_ms()` 接 `HAL_GetTick()` 使 QEKF 加速度二阶 IIR 递推（PID/反馈 LPF 仍用 DWT dt）；加入 `reset_count`/偏置范围/非有限检查，内部复位或发散时保留上一有效姿态、重播种并返回失败，随后走原 IMU 错误路径。
- **未改范围**：自动布防、发射检测/保护期/飞行状态机、控制链参数、PID/LPF/DWT 步长、舵机映射/PWM 帧、USART2 命令集与日志/CSV/DLG2 均未因 QEKF 迁移改变；**未新增 `version` 命令或日志列**（日志仍无固件版本串）。
- **QEKF 迁移时验证（历史，后续低电压构建已取代）**：`test_runtime_*.py` 13 项、viewer 8 项、core/servo 通过；Keil Code=55784 RO=2024 RW=900 ZI=105756（RAM 106656 B），HEX 162943 B / SHA-256 `8ECFF625795C49E38E64E7BA92BF03DD547CD9774C9EC11995C56FC6E27363D2`（日志 `MDK-ARM/keil-qekf-20261224.log`）。**主工程 QEKF 尚无任何烧录后实机数据；不得据此飞行。**

## 低电压保护（2026-12-24 晚）

按用户确认新增非飞行阶段欠压巡检，决策见 [D-011](docs/context/DECISIONS.md#d-011)，风险见 [R-015](docs/context/RISKS.md#r-015-低电压保护仅主机与编译验证)：

- **监控范围/采样**：除 `LAUNCH_GUARD`、`FLIGHT` 之外的全部状态（BOOT_INIT、CALIBRATING、BENCH、WAIT_LAUNCH、FINISHED、FAULT）；进入监控立即首采，之后每 2 s 采样一次；使用现有 4 样本平均的 `Battery_ReadMillivolts()`，成功均值严格 `< 7000 mV` 即算低；ADC 失败不算低且打断连续低计时，下个 2 s 重试。离开监控进入 LAUNCH_GUARD/FLIGHT 时停止采样并清除连续低；回到监控状态立即重新首采、重新计时。
- **首次低电压**：立即短鸣一声（150 ms 高音），同时把 PB0 拉高并永久锁存；不进入阻塞循环。**按用户选择“只拉高 PB0，其他保持不变”**：不改飞行状态、不停舵机/PWM、不取消自动布防或发射检测、不改命令/日志行为；即使 USB 供电让系统继续运行，其他功能照旧，PB0 持续保持高电平直到复位。现有手动按键关机路径仍为原阻塞 `Power_CutOff()`。
- **连续 6 s 四声**：从首次低样本 t=0 起，之后 t≈2/4/6 s 的采样都成功且 `<7000 mV`（加 t=0 共四次低、跨度 ≥6 s），到满 6 s 响四声（每声 150 ms 高音、间隔 150 ms）。中途任一次 ≥7000 mV 或读取失败就清零当前连续低计时；之后可重新累计完整 6 s 再四声；四声最多成功响一次，单声仅首次低响一次。PB0 锁存始终不释放。
- **提示优先级**：低电压提示优先于布防双响（并取消正在进行的布防提示）；手动按键的释放/关机提示保持原最高优先级。
- **协议不变**：不新增 `version`/`status`/低电压字段或日志列，`battery` 等命令、CSV/DLG2/viewer 均不变；`DartApp_Fatal` 在 `app_ready` 后也会运行巡检与蜂鸣。
- **当前验证（仅主机/编译）**：`test_runtime_*.py` **15 项通过**（原 13 + 新增低电压 2 项，含 9 个状态机模式与 `DartApp_RunOnce` 集成）；viewer 8 项、`test_core.c`、`test_servo_stop.c` 通过；Keil AC5 全量 Rebuild `0 Error / 0 Warning`，Code=56284 RO=2024 RW=932 ZI=105756（RAM 106688 B），HEX 164346 B / SHA-256 `90CC5B49F5ACF02B9A5ED717AD0676F288A1C12CAA48D28B8C05E198FDFA4411`（日志 `MDK-ARM/keil-lowvoltage-20261224.log`）。**本版尚未烧录或做板级/电池实测；软件阈值依赖未校准的 ADC 参考/分压，实际动作电压与 PB0 外部断电能力待核实；不得据此飞行。** 证据与边界见[软件验证说明](docs/flight-control-test.md#当前主机检查)。

## F3 初始舵机姿态与阶段切换参数（2026-12-26）

按 `/grill-me` 逐项确认实现（[D-012](docs/context/DECISIONS.md#d-012)、[R-016](docs/context/RISKS.md#r-016-f3-初始舵机姿态与阶段切换时间参数仅主机与编译验证)）：

- 进入 F3（`WAIT_LAUNCH`）时，`Flight_Arm()` 把 `Module/servo_limits.h` 中 `SERVO_F3_RU_PULSE_US` / `SERVO_F3_LU_PULSE_US` / `SERVO_F3_LD_PULSE_US` / `SERVO_F3_RD_PULSE_US`（绝对脉宽 µs，独立调参，与各舵机中点无关；当前保留已调好的 1740/1500/1500/1740）整帧排队，下一 TIM2 帧边界输出；越界值在 `ServoControl_PublishPulseUS()` 内按该路中点派生的软件范围（默认 1380–1860 µs）钳位。预设保持到进入 F5 后原控制链第一次 `ServoControl_Publish()`；F3 中 `disarm` 回 BENCH 不撤预设；预设提交失败则留在 BENCH。
- Stage1→Stage2 边界由 `Algorithm/bit_open_control.h` 的 `BIT_STAGE1_TO_STAGE2_MS`（默认 500U，单位 ms）配置：`elapsed_ms <= 该值` 仍 Stage1，`>` 后的第一个有效控制更新进入 Stage2；计时仍从发射确认起算，默认行为与旧 500 ms 一致，另两个无关 500 ms 与 100/4000 ms 门控未改。调参须给两阶段留出有效控制帧（说明见 [D-012](docs/context/DECISIONS.md#d-012)）。
- 当前仅完成主机测试与 Keil 全量编译（见[软件验证说明](docs/flight-control-test.md#当前主机检查)）；**未烧录，实际舵面方向/行程/电流/发热、补偿效果与调参后的闭环响应均待硬件验证**。

## 舵机中点独立配置（2026-12-26）

按要求完成（[D-013](docs/context/DECISIONS.md#d-013)、[R-017](docs/context/RISKS.md#r-017-舵机中点独立配置仅主机与编译验证)）：

- 四路中点宏 `SERVO_PWM_RU_CENTER_US` / `SERVO_PWM_LU_CENTER_US` / `SERVO_PWM_LD_CENTER_US` / `SERVO_PWM_RD_CENTER_US` 默认各 `1620U`；只改其中一路不影响其他舵机。`SERVO_PWM_MAX_DEVIATION_US`、`SERVO_US_PER_RAD`、`SERVO_FIN_MIN_RAD/MAX_RAD` 仍为四路共用，不按舵机分设幅度。
- 每路 `SERVO_PWM_<位置>_MIN_US/MAX_US` = 本路中点 ± 共用幅度（默认 1380–1860 µs）。`ServoControl_Init` 用各路 `trim_us` 回中；`ServoControl_Publish` 用本路中点换算、按本路范围校验/钳位；`ServoControl_SetPulse` 与 F3 `ServoControl_PublishPulseUS` 按被操作通道的范围检查/钳位；`FlightConfig_Validate` 要求各路中点与范围都和宏一致；编译期 `#if` 检查每路范围都在 20 ms 单帧内。F3 的四个绝对脉宽宏保持独立，不改写成相对中心的偏移。
- 主机/Keil 验证结果见[软件验证说明](docs/flight-control-test.md#当前主机检查)；**未烧录，实际中位、机械行程、共用幅度与调参后的闭环响应待硬件验证**。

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
