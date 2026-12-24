# Dart_v2 软件验证说明

本文只记录当前重构工程的软件检查和验证边界。构建操作见[操作手册](context/RUNBOOK.md)，串口命令与数据格式见[USART2 协议](usart2-protocol.md)，硬件风险见[风险清单](context/RISKS.md)。

## 当前默认行为

- `FlightConfig_LoadExample` 设置 `calibrated=1U`，且当前配置通过 `FlightConfig_Validate`。因此启动时尝试启动四路舵机 PWM，合法 BENCH 脉宽命令可用，手动布防和 IMU 就绪约 3 秒后的自动布防尝试都通过配置门控。
- 用户已确认四路机械中位、脉宽增加方向和串口三轴读数方向，见 [D-007](context/DECISIONS.md#d-007)。软件脉宽边界为 1420–1820 μs（1620±200 μs）；机械端点余量、实际波形和全行程安全性仍需硬件核验。
- 无效配置仍应被拒绝。默认配置标记为有效是用户确认的软件状态，不代表控制器闭环方向、动态舵效、控制时序或整机飞行已验收。
- 引脚与控制方向见[舵机位置](../README.md#舵机位置)和[三轴混控](../README.md#三轴混控)。位置枚举和 DLG2/CSV 槽位顺序保持 RU、LU、LD、RD。
- 控制器调用路径为 `App/flight_runtime.c` → `Algorithm/bit_open_control.c`。默认禁用 OpenMV 运行任务。
- 正常结束、过载或截止会请求停止 PWM，并保留尾段日志；HAL 停止结果不证明引脚已经停波或机械卸力。

## 当前主机检查

2026-12-24，在保留工作树先前未提交修改（RU/LD 通道及 Pitch 混控修正等）的基础上，应用台架验证的低增益/低通控制链与实测控制步长后，在当前工作区执行：

| 检查对象 | 结果与范围 |
| --- | --- |
| `test_runtime_*.py` | 11 项通过。包括真实控制器主机的三轴符号/阶段切换、方向与映射回归；新增/更新检查 h/v Kp=0.2、h/v Kd 表 ×0.2、X/Y/Z 反馈一阶低通 `fc=80`、5 ms/10 ms/26 ms 控制步长、NaN/0 dt 拒绝与 Reset 清空调和滤波历史；故障注入覆盖首次 5 ms 步长、控制跳过后的 0.5 s DWT 实测步长及恢复；其余覆盖默认已标定状态、PWM 启动、合法台架命令、自动/手动布防、无效配置拒绝、三轴遥测、日志导出与恢复 |
| `test_core.c` | GCC C99 编译并运行通过。覆盖默认配置有效性、显式清除标定标志后的拒绝、配置端点和日志序列化 |
| `test_servo_stop.c` | GCC C99 编译并运行通过，覆盖四路停止、部分通道停止失败和停止后拒绝新发布 |
| `tools/flight_viewer/test_capture.py` | 8 项通过，覆盖 CSV 校验、故障阶段、历史舵机列兼容和安全命令 |

先前 RU/LD 通道及 Pitch 混控修正的方向/映射回归仍保留：Pitch 正负舵角、Yaw 舵角与模拟通道写反、RU 台架命令未写入预期通道的旧断言现继续通过。新增控制链检查：

- 以零目标、±6° 单轴姿态、零角速度输入生产控制器，核对偏差、控制输出、四路舵角及模拟 TIM2/TIM3 比较值；等量正 Pitch 和正 Yaw 在 RU、LD 相消。500 ms 三轴纠偏；501 ms Pitch 静态偏差仍记录而输出为零，Yaw、Roll 继续纠偏；Pitch 角速度反馈方向相反。
- 5 ms 步长下，零目标、0.25 dps 的 Yaw/Pitch 首步输出精确为 **−0.01485714**（反馈 LPF α=2/7、Kp=0.2、Kd=0.0002）；第二步 10 ms 步长更新后 PID dt 跟随；26 ms 步长可接受；`NaN`/0 控制步长被拒绝。`BitOpenControl_Reset` 后零输入输出严格为 0。
- 运行时故障注入首次控制使用 5 ms 门控步长；注入 0.5 s 观测间隔（中间无有效控制更新）后下一次 `BitOpenControl_Update` 收到 **0.500 s** 实测步长，证明 DWT 差值而非固定 1 ms/门控值驱动控制。
- 四条 BENCH 位置命令使用互不相同的脉宽，核对模拟定时器四个比较值、已生效脉宽和上位机解析的 CSV 列。`Dart_v2.ioc`、`Core/Src/tim.c` 引脚复用与目标映射保持一致。

**Keil 全量构建**：`Dart_v2` 目标使用 Arm Compiler 5.06 update 6 (build 750)，0 错误、0 警告（Rebuild 日志 `MDK-ARM/keil-hfv2-params-20261224.log`）。`Program Size: Code=44432 RO-data=1528 RW-data=544 ZI-data=103512`（RAM 合计 104056 B，约 101.62 KiB）。本次 `MDK-ARM/Dart_v2/` 下生成 `Dart_v2.axf` 与 `Dart_v2.hex`（129553 B，SHA-256 `24F025815754E6BC22A1F898011851910EAC414615D60ACA91BDA970BF3B9A87`）；未执行烧录或板级测试。**主机测试和构建通过不表示板级时序、PWM 波形、舵机轴响应或飞行可用。**

**控制链验证边界**：本轮只应用参数、实测 dt 与复位清理；自动布防、发射保护、真实发射流程、状态机、PWM 帧、串口协议与日志布局未改。固定台架 40 Hz 的 LpfSweep/HandleFlight_v2 数据只支持静态残差同采样参考吻合（3.50°/2.94° vs 3.65°/2.93°），不证明 5 ms 全速残差、LPF 相位、Roll 闭环、大误差方向、真实舵机/机械/供电或飞行可用；详见 [R-013](context/RISKS.md#r-013低增益低通控制链仅固定台架静态验证)。

**后续实机观察（用户执行，2026-12-24 17:59:36）**：用户自行烧录并手持飞镖手动挥动触发加速度门槛，采集 213 条：WAIT→GUARD→FLIGHT→FINISHED、4 s 停波、`error=0`、`clips=0`、F6 输出全 0，Kp 日志符合迁移配置；数据中参考来自 −366 ms 快照，触发时相对参考偏差 yaw 24.8°/pitch 6.0°/roll 5.8°，首控三轴输出饱和、Stage1 16/16 行至少一路限位，Stage2 pitch 误差到 −45.8°、yaw +35.8°、限位 38/139 行。**用户说明当时一直手持并手动挥动飞镖，姿态/角度变化属手动挥动所致，不视为控制失效；用户确认舵机趋势方向正确。** 流程/日志功能正常；该次不是飞行或静噪验收，不能据此宣称可飞。分析归档于 `Dart_v2_test_JitterAnalysis/DART_V2_MAIN_MANUAL_LAUNCH_175936.md`。用户计划后续把姿态解算算法改为 QEKF，尚未实施。

## 2026-12-21 历史软件检查

| 检查 | 当前结果 |
| --- | --- |
| `python -B -m unittest discover -s tests/flight -p 'test_runtime_*.py' -v` | 10 项通过；包括启动/故障/恢复、控制适配、串口与日志集成 |
| `python -B -m unittest discover -s tools/flight_viewer -p 'test_capture.py' -v` | 8 项通过；包括旧表头位置映射与原始 CSV 保留 |
| `test_core.c` + 当前 Algorithm/App/Service 源码 | GCC C99 编译并运行通过 |
| `test_servo_stop.c` + `Module/servo_control.c` | 使用 HAL 桩编译并运行通过，覆盖四路均停、部分通道停失败和停止后拒绝新发布 |
| 位置端到端测试 | `LU 1631`、`RU 1642`、`LD 1653`、`RD 1664` 经生产命令解析和生产 PWM/CSV 代码后，由主机解析为 RU/LU/LD/RD = 1642/1631/1653/1664 |
| Keil Arm Compiler 5 全量构建 | 当时的 `MDK-ARM/keil-v2-refactor.log` 记录 Dart_v2 Rebuild 使用 Arm Compiler 5.06 update 6，0 错误、0 警告。该日志早于当前改动 |
| 烧录/板级测试 | 未执行；无本次硬件验证证据 |

旧日志的数字舵机列兼容关系由 `tools/flight_viewer/flight_data.py` 固定为 1=RU、2=LU、3=LD、4=RD；新固件导出使用位置名表头。测试验证软件链路的槽位语义，物理 PA 引脚电气行为还须核对 `Dart_v2.ioc`、生成 TIM 配置并在板上测量。

## 仍待核实

- 四路引脚的实际 PWM 波形及翼面动作。
- 机械端点余量、角度换算斜率、舵机速度与延迟、供电能力及停止后的保持状态；软件配置中的 `calibrated=1U` 不提供这些测量证据。
- IMU 动态精度、控制时序及姿态控制实机可用性。
- 当前板卡上的固件版本是否对应工作区源码。

主机测试和编译成功都不能代替机构台架、示波器检查或实飞验收。当前控制器未有足够硬件证据支持实飞。
