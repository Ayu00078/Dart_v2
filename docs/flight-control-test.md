# Dart_v2 软件验证说明

本文只记录当前重构工程的软件检查和验证边界。构建操作见[操作手册](context/RUNBOOK.md)，串口命令与数据格式见[USART2 协议](usart2-protocol.md)，硬件风险见[风险清单](context/RISKS.md)。

## 当前默认行为

- `FlightConfig_LoadExample` 设置 `calibrated=1U`，且当前配置通过 `FlightConfig_Validate`。因此启动时尝试启动四路舵机 PWM，合法 BENCH 脉宽命令可用，手动布防和 IMU 就绪约 3 秒后的自动布防尝试都通过配置门控。
- 用户已确认四路机械中位、脉宽增加方向和串口三轴读数方向，见 [D-007](context/DECISIONS.md#d-007)。软件脉宽边界为 1420–1820 μs（1620±200 μs）；机械端点余量、实际波形和全行程安全性仍需硬件核验。
- 无效配置仍应被拒绝。默认配置标记为有效是用户确认的软件状态，不代表控制器闭环方向、动态舵效、控制时序或整机飞行已验收。
- 引脚与控制方向见[舵机位置](../README.md#舵机位置)和[三轴混控](../README.md#三轴混控)。位置枚举和 DLG2/CSV 槽位顺序保持 RU、LU、LD、RD。
- **姿态解算当前为北理工开源 QEKF**（`Algorithm/attitude.c` 驱动 `Algorithm/bit_open/alg_qekf.c`；见 [D-010](context/DECISIONS.md#d-010)）：`QEKF_Init(..., 10, 0.01f, 1000, 1, 0.03f)`，保留上电 1000 样本陀螺零偏校准，以静止加速度 Roll/Pitch、Yaw=0 四元数为种子；外部 Euler 仍用原固件 Z-Y-X 口径，不直接采用 QEKF 内部 `.roll/.pitch/.yaw`；`lib_time.h` 接 `HAL_GetTick()` 使加速度二阶 IIR 递推。
- **发射阶段门控保留 `flight_mode`**（用户 2026-12-24 确认）：发射前 `flight_mode=0` → `Attitude_UpdateMode(...,1)` 融合加速度；检测到发射触发后 `flight_mode=1`（发射保护/飞行/失重）→ 传 0，QEKF 仅用陀螺预测但保留偏置/协方差/IIR 状态；`IMU_SetFlightMode` 不重置滤波器，结束后可恢复融合。未额外增加加速度模长/失重门限（沿用 QEKF 内部零向量/卡方/自适应规则），不采用 Mahony 0.7–1.3 g 反馈门限。
- 控制器调用路径为 `App/flight_runtime.c` → `Algorithm/bit_open_control.c`。默认禁用 OpenMV 运行任务；自动布防、发射检测/保护期/飞行状态机、PWM 帧、舵机映射、日志/CSV/DLG2、USART2 命令集均未因 QEKF 迁移改变；**未新增 `version` 命令或日志列**。
- 正常结束、过载或截止会请求停止 PWM，并保留尾段日志；HAL 停止结果不证明引脚已经停波或机械卸力。

## 当前主机检查

2026-12-24 晚，在已迁移控制链的基础上把主工程姿态解算从 Mahony 替换为 QEKF，并在当前工作区执行：

| 检查对象 | 结果与范围 |
| --- | --- |
| `test_runtime_*.py` | **13 项通过**（原 11 项 + 新增 QEKF 2 项）。新增 `test_runtime_qekf.py` 编译真实 `Algorithm/attitude.c`、QEKF/KF/矩阵/滤波源码与 `Module/imu_task.c`；原有控制、状态机、日志、恢复测试全部通过 |
| `test_core.c` | GCC C99 编译并运行通过（原范围） |
| `test_servo_stop.c` | GCC C99 编译并运行通过（原范围） |
| `tools/flight_viewer/test_capture.py` | 8 项通过（原范围） |

QEKF 主机检查细节：

- `tests/flight/test_attitude_qekf.c`（8 组 PASS）：参数 Q1=10/Q2=0.01/R=1000/lambda=1/accLPF=0.03、种子写入、Euler 口径、无效初始化回退；水平与 Roll=12°/Pitch=−7° 2 s 静态保持；feedback=1 融合 vs feedback=0 纯预测（残余 gyro +0.02/−0.015 rad/s 2 s：融合 Roll/Pitch=0.108°/−0.081°、偏置估计约 +0.0145/−0.0109 rad/s；纯预测漂到 2.29°/−1.72°、偏置仍 0）；1 g/0.5 g 倾斜加速度跟踪、零向量保护、IIR 时间基准真实递推（0→2 m/s² 一步 0.085、二步 0.219、最终 2.0）、非法输入 `memcmp` 状态不变、多实例隔离与 `Attitude_Update` 兼容；内部复位/发散拒绝（注入零先验四元数触发 `q2sum` 回退、`1e38` 有限偏置、`Inf` 偏置，均返回 0、保留上一有效四元数/Euler、重播种后恢复）。
- `tests/flight/test_imu_flightmode_qekf.c`（真实 `Module/imu_task.c` + 假 BMI088/HAL，两场景 PASS）：
  - `prelaunch`：标定后保持 `flight_mode=0`，注入残余陀螺原始 (−20,+15,0)（机体系约 +0.0213/−0.0160 rad/s）与水平加速度 2 s（200 Hz），Roll/Pitch=**0.1145°/−0.0859°**、Yaw≈−0.0001°、四元数模长 1、状态 RUNNING/error 0；若不融合应纯陀螺漂约 2.44°/−1.83°。
  - `gated`：先 `flight_mode=0` 融合 2 s 学习偏置（同上 0.1145°/−0.0859°）；调用 `IMU_SetFlightMode(1)` 模拟发射触发后再纯预测 2 s，Roll/Pitch=**0.7791°/−0.5846°**（融合若仍开启应被拉回约 0.1°；偏置若被清零则漂约 2.4°/−1.8°）；再设 `flight_mode=0`、零陀螺 2 s 恢复融合，回到 **−0.2639°/+0.1979°**，全程样本有效、模长 1、无 error。该测试直接验证主工程所选“发射前融合 / 发射后仅陀螺预测且保留状态 / 结束后恢复”的门控。
- `test_runtime_recovery.py` 的 IMU 提取测试同步改为初始化 QEKF 并链接 QEKF 源；原 SPI 失败/削顶/恢复/超时断言全部保留通过。其它运行时测试未改行为。

**Keil 全量构建（2026-12-24 20:02）**：`Dart_v2` 目标使用 Arm Compiler 5.06 update 6 (build 750)，`0 Error(s), 0 Warning(s)`（Rebuild 日志 `MDK-ARM/keil-qekf-20261224.log`）。`Program Size: Code=55784 RO-data=2024 RW-data=900 ZI-data=105756`（RAM 合计 106656 B，约 104.16 KiB，低于 128 KiB；ROM 合计 57916 B）。当前输出 `MDK-ARM/Dart_v2/Dart_v2.axf`（888320 B，SHA-256 `B132FB644D7A6941942F22E3F37AF220AD7E02D2D8860628352C6C924A7561D8`）与 `Dart_v2.hex`（**162943 B**，SHA-256 `8ECFF625795C49E38E64E7BA92BF03DD547CD9774C9EC11995C56FC6E27363D2`）。map 确认 `imu_task.o → Attitude_UpdateMode → QEKF_Update`、`Filter_IIRLowpassN → get_time_ms`，QEKF/KF/matrix/filter 均已链接。**未执行烧录或主工程板级测试。**

**验证边界**：本轮只改变姿态解算及其必要的时间/复位保护；控制链参数、PID、LPF、DWT 步长、自动布防/发射流程、状态机、PWM 帧、舵机映射、串口协议与日志布局均未改。`.axf` 无新增版本串（用户选择不加 `version`）。主机测试中 `Attitude_Init` 的种子、Euler 与纯预测/融合数值均为软件断言，**不等于主工程实机精度或飞行可用**。v3 测试工程的两份静止日志有独立分析记录（QEKF 静态稳定，fin RMS 相对 v2 固定基线偏高约 +17.5%/+27.8% 但无限位/>20°/饱和）；v3 与主工程代码路径同源但板级条件不同，不能替代主工程实机数据。详见 [R-014](context/RISKS.md#r-014-主工程-qekf-姿态仅主机与编译验证)。

## 先前控制链迁移检查（历史，QEKF 前）

以下为 2026-12-24 较早时候控制链迁移时的检查记录，保留用于对照；其中的测试数、构建尺寸、HEX 哈希和“尚未实施 QEKF”的状态均不代表当前代码。

2026-12-24，在保留工作树先前未提交修改（RU/LD 通道及 Pitch 混控修正等）的基础上，应用台架验证的低增益/低通控制链与实测控制步长后，当时执行：

| 检查对象 | 结果与范围 |
| --- | --- |
| `test_runtime_*.py` | 当时 11 项通过。包括真实控制器主机的三轴符号/阶段切换、方向与映射回归；h/v Kp=0.2、h/v Kd 表 ×0.2、X/Y/Z 反馈一阶低通 `fc=80`、5 ms/10 ms/26 ms 控制步长、NaN/0 dt 拒绝与 Reset 清空调和滤波历史；故障注入覆盖首次 5 ms 步长、控制跳过后的 0.5 s DWT 实测步长及恢复 |
| `test_core.c` | GCC C99 编译并运行通过。覆盖默认配置有效性、显式清除标定标志后的拒绝、配置端点和日志序列化 |
| `test_servo_stop.c` | GCC C99 编译并运行通过，覆盖四路停止、部分通道停止失败和停止后拒绝新发布 |
| `tools/flight_viewer/test_capture.py` | 8 项通过，覆盖 CSV 校验、故障阶段、历史舵机列兼容和安全命令 |

先前控制链迁移的检查要点（历史）：

- 以零目标、±6° 单轴姿态、零角速度输入生产控制器，核对偏差、控制输出、四路舵角及模拟 TIM2/TIM3 比较值；等量正 Pitch 和正 Yaw 在 RU、LD 相消。500 ms 三轴纠偏；501 ms Pitch 静态偏差仍记录而输出为零，Yaw、Roll 继续纠偏；Pitch 角速度反馈方向相反。
- 5 ms 步长下，零目标、0.25 dps 的 Yaw/Pitch 首步输出精确为 **−0.01485714**（反馈 LPF α=2/7、Kp=0.2、Kd=0.0002）；第二步 10 ms 步长更新后 PID dt 跟随；26 ms 步长可接受；`NaN`/0 控制步长被拒绝。`BitOpenControl_Reset` 后零输入输出严格为 0。
- 运行时故障注入首次控制使用 5 ms 门控步长；注入 0.5 s 观测间隔（中间无有效控制更新）后下一次 `BitOpenControl_Update` 收到 **0.500 s** 实测步长，证明 DWT 差值而非固定 1 ms/门控值驱动控制。
- 四条 BENCH 位置命令使用互不相同的脉宽，核对模拟定时器四个比较值、已生效脉宽和上位机解析的 CSV 列。`Dart_v2.ioc`、`Core/Src/tim.c` 引脚复用与目标映射保持一致。
- 当时 Keil 全量构建：`Code=44432 RO-data=1528 RW-data=544 ZI-data=103512`（RAM 104056 B），HEX 129553 B，SHA-256 `24F025815754E6BC22A1F898011851910EAC414615D60ACA91BDA970BF3B9A87`，日志 `MDK-ARM/keil-hfv2-params-20261224.log`。
- 控制链边界：只应用参数、实测 dt 与复位清理；自动布防、发射保护、真实发射流程、状态机、PWM 帧、串口协议与日志布局未改。固定台架 40 Hz 的 LpfSweep/HandleFlight_v2 数据只支持静态残差同采样参考吻合（3.50°/2.94° vs 3.65°/2.93°），不证明 5 ms 全速残差、LPF 相位、Roll 闭环、大误差方向、真实舵机/机械/供电或飞行可用。

**后续实机观察（用户执行，2026-12-24 17:59:36，QEKF 前）**：用户自行烧录并手持飞镖手动挥动触发加速度门槛，采集 213 条：WAIT→GUARD→FLIGHT→FINISHED、4 s 停波、`error=0`、`clips=0`、F6 输出全 0，Kp 日志符合迁移配置；数据中参考来自 −366 ms 快照，触发时相对参考偏差 yaw 24.8°/pitch 6.0°/roll 5.8°，首控三轴输出饱和、Stage1 16/16 行至少一路限位，Stage2 pitch 误差到 −45.8°、yaw +35.8°、限位 38/139 行。**用户说明当时一直手持并手动挥动飞镖，姿态/角度变化属手动挥动所致，不视为控制失效；用户确认舵机趋势方向正确。** 流程/日志功能正常；该次不是飞行或静噪验收，不能据此宣称可飞；且为 QEKF 迁移前数据。分析归档于 `Dart_v2_test_JitterAnalysis/DART_V2_MAIN_MANUAL_LAUNCH_175936.md`。

## 2026-12-21 历史软件检查

| 检查 | 当时结果 |
| --- | --- |
| `python -B -m unittest discover -s tests/flight -p 'test_runtime_*.py' -v` | 10 项通过；包括启动/故障/恢复、控制适配、串口与日志集成 |
| `python -B -m unittest discover -s tools/flight_viewer -p 'test_capture.py' -v` | 8 项通过；包括旧表头位置映射与原始 CSV 保留 |
| `test_core.c` + 当前 Algorithm/App/Service 源码 | GCC C99 编译并运行通过 |
| `test_servo_stop.c` + `Module/servo_control.c` | 使用 HAL 桩编译并运行通过，覆盖四路均停、部分通道停失败和停止后拒绝新发布 |
| 位置端到端测试 | `LU 1631`、`RU 1642`、`LD 1653`、`RD 1664` 经生产命令解析和生产 PWM/CSV 代码后，由主机解析为 RU/LU/LD/RD = 1642/1631/1653/1664 |
| Keil Arm Compiler 5 全量构建 | 当时 `MDK-ARM/keil-v2-refactor.log` 记录 Dart_v2 Rebuild 使用 Arm Compiler 5.06 update 6，0 错误、0 警告。该日志早于当前改动 |
| 烧录/板级测试 | 未执行；无当时硬件验证证据 |

旧日志的数字舵机列兼容关系由 `tools/flight_viewer/flight_data.py` 固定为 1=RU、2=LU、3=LD、4=RD；新固件导出使用位置名表头。测试验证软件链路的槽位语义，物理 PA 引脚电气行为还须核对 `Dart_v2.ioc`、生成 TIM 配置并在板上测量。

## 仍待核实

- 四路引脚的实际 PWM 波形及翼面动作。
- 机械端点余量、角度换算斜率、舵机速度与延迟、供电能力及停止后的保持状态；软件配置中的 `calibrated=1U` 不提供这些测量证据。
- IMU 动态精度、控制时序及姿态控制实机可用性；**主工程 QEKF 尚无任何烧录后实机数据**，bias/动态/强机动/Yaw 与飞行门控的实际表现待核实（见 [R-014](context/RISKS.md#r-014-主工程-qekf-姿态仅主机与编译验证)）。
- 当前板卡上的固件版本是否对应工作区源码（未新增 `version` 命令、日志无版本串）。

主机测试和编译成功都不能代替机构台架、示波器检查或实飞验收。当前控制器未有足够硬件证据支持实飞。
