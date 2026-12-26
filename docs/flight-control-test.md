# Dart_v2 软件验证说明

本文只记录当前重构工程的软件检查和验证边界。构建操作见[操作手册](context/RUNBOOK.md)，串口命令与数据格式见[USART2 协议](usart2-protocol.md)，硬件风险见[风险清单](context/RISKS.md)。

## 当前默认行为

- `FlightConfig_LoadExample` 设置 `calibrated=1U`，且当前配置通过 `FlightConfig_Validate`。因此启动时尝试启动四路舵机 PWM，合法 BENCH 脉宽命令可用，手动布防和 IMU 就绪约 3 秒后的自动布防尝试都通过配置门控。
- 用户已确认脉宽增加方向和串口三轴读数方向，见 [D-007](context/DECISIONS.md#d-007)。四路中点由 `Module/servo_limits.h` 的 `SERVO_PWM_RU_CENTER_US`/`SERVO_PWM_LU_CENTER_US`/`SERVO_PWM_LD_CENTER_US`/`SERVO_PWM_RD_CENTER_US` 独立配置（默认各 1620 µs），幅度四路共用 `SERVO_PWM_MAX_DEVIATION_US`（当前 240 µs）；每路软件脉宽边界 = 本路中点 ± 共用幅度（默认 1380–1860 µs），见 [D-013](context/DECISIONS.md#d-013)。机械端点余量、实际波形和全行程安全性仍需硬件核验。
- 无效配置仍应被拒绝。默认配置标记为有效是用户确认的软件状态，不代表控制器闭环方向、动态舵效、控制时序或整机飞行已验收。
- 引脚与控制方向见[舵机位置](../README.md#舵机位置)和[三轴混控](../README.md#三轴混控)。位置枚举和 DLG2/CSV 槽位顺序保持 RU、LU、LD、RD。
- **姿态解算当前为北理工开源 QEKF**（`Algorithm/attitude.c` 驱动 `Algorithm/bit_open/alg_qekf.c`；见 [D-010](context/DECISIONS.md#d-010)）：`QEKF_Init(..., 10, 0.01f, 1000, 1, 0.03f)`，保留上电 1000 样本陀螺零偏校准，以静止加速度 Roll/Pitch、Yaw=0 四元数为种子；外部 Euler 仍用原固件 Z-Y-X 口径，不直接采用 QEKF 内部 `.roll/.pitch/.yaw`；`lib_time.h` 接 `HAL_GetTick()` 使加速度二阶 IIR 递推。
- **发射阶段门控保留 `flight_mode`**（用户 2026-12-24 确认）：发射前 `flight_mode=0` → `Attitude_UpdateMode(...,1)` 融合加速度；检测到发射触发后 `flight_mode=1`（发射保护/飞行/失重）→ 传 0，QEKF 仅用陀螺预测但保留偏置/协方差/IIR 状态；`IMU_SetFlightMode` 不重置滤波器，结束后可恢复融合。未额外增加加速度模长/失重门限（沿用 QEKF 内部零向量/卡方/自适应规则），不采用 Mahony 0.7–1.3 g 反馈门限。
- **低电压保护（2026-12-24 晚，用户确认，见 [D-011](context/DECISIONS.md#d-011)）**：除 `LAUNCH_GUARD`/`FLIGHT` 外全部状态（含 `BOOT_INIT`、`CALIBRATING`、`BENCH`、`WAIT_LAUNCH`、`FINISHED`、`FAULT`）进入监控立即首采，之后每 2 s 用现有 4 样本平均读取；成功均值严格 `<7000 mV` 时**立即单声 150 ms 高音 + 拉高 PB0 并永久锁存**；从首次低起 t≈2/4/6 s 都成功且低（4 次低、跨度≥6 s）→ **四声**（150 ms 高音、间隔 150 ms）。ADC 失败不算低且打断连续低；离开监控停止采样/清除计时，回来立即重采重计；四声最多成功一次、单声仅首次低一次。**按用户选择“只拉高 PB0，其他保持不变”**：不改状态/PWM/舵机/自动布防/发射检测/命令/日志；USB 供电使系统仍运行时对照常动作，只持续保持 PB0。风险见 [R-015](context/RISKS.md#r-015-低电压保护仅主机与编译验证)。
- 控制器调用路径为 `App/flight_runtime.c` → `Algorithm/bit_open_control.c`。默认禁用 OpenMV 运行任务；自动布防、发射检测/保护期/飞行状态机、PWM 帧、舵机映射、日志/CSV/DLG2、USART2 命令集均未因 QEKF 迁移改变；**未新增 `version` 命令或日志列**。
- 正常结束、过载或截止会请求停止 PWM，并保留尾段日志；HAL 停止结果不证明引脚已经停波或机械卸力。
- **F3 初始舵机姿态（2026-12-26，[D-012](context/DECISIONS.md#d-012)）**：`Module/servo_limits.h` 的 `SERVO_F3_RU_PULSE_US`/`SERVO_F3_LU_PULSE_US`/`SERVO_F3_LD_PULSE_US`/`SERVO_F3_RD_PULSE_US` 为绝对脉宽（µs，独立于各舵机中点；当前保留已调好的 1740/1500/1500/1740）；`Flight_Arm()` 全部门控通过后整帧排队，下一 TIM2 帧边界生效，保持到进入 F5 后第一次 `ServoControl_Publish()`；越界值在 `ServoControl_PublishPulseUS()` 内按该路中点派生的软件范围（默认 1380–1860 µs）钳位；F3 `disarm` 不撤预设；提交失败则留在 BENCH。
- **Stage1→Stage2 切换时间参数（2026-12-26，[D-012](context/DECISIONS.md#d-012)）**：`Algorithm/bit_open_control.h` 的 `BIT_STAGE1_TO_STAGE2_MS` 默认 `500U`（ms）；只替换 `bit_open_control.c` 的 `elapsed_ms <= 500U`，保留 `<=`、计时起点 `launch_tick`、`>100 ms` 控制门控与 `>=4000 ms` 截止。过小/过大可使某阶段无有效控制帧，边界条件见 D-012/R-016。

## 当前主机检查

### 2026-12-26 晚：舵机中点独立配置（当前）

在保留工作区既有修改（PID/`alg_pid.c`、`SERVO_PWM_MAX_DEVIATION_US=240U`、F3 预设 1740/1500/1500/1740）的基础上完成 [D-013](context/DECISIONS.md#d-013)，并执行：

| 检查对象 | 结果与范围 |
| --- | --- |
| `test_runtime_*.py` | **16 项通过**（含 `test_runtime_f3_preset.py` 按新模型扩展） |
| `test_core.c` | GCC C99 编译并运行通过（扩展默认中点/范围/校验断言） |
| `test_servo_stop.c` | GCC C99 编译并运行通过（改为四路独立中点/范围） |
| `tools/flight_viewer/test_capture.py` | 8 项通过（原范围） |
| Keil AC5 全量 Rebuild | `Dart_v2` 目标 0 Error / 0 Warning，见下 |

- `test_core.c`：`FlightConfig_LoadExample` 的四路 `trim_us` 分别等于 `SERVO_PWM_RU/LU/LD/RD_CENTER_US`，`min_us/max_us` 分别等于对应 `SERVO_PWM_<位置>_MIN_US/MAX_US`（=本路中点±共用幅度）；只改一路中点而不同步改派生范围会被 `FlightConfig_Validate` 拒绝；原日志序列化样本值改为不依赖中位的 1717U。
- `test_runtime_f3_preset.py`：用自定义四路不同中点 `{1580,1620,1660,1600}` 驱动真实 `Module/servo_control.c`。初始化/回中输出各自中点；`SetPulse` 1840 对 LU 合法（上限 1860）但对 RU 非法（上限 1820），改一路不影响其它已生效通道；越界输入分别按该路范围钳位到 `{1340,1380,1900,1840}`；F3 绝对脉宽整帧原子提交、原 `ServoControl_Publish(全零)` 回各路自身 trim、空指针/停输出拒绝等原断言保留。
- `test_runtime_bit_open.py`：PWM 方向断言以 `cfg.servo.trim_us[i]` 为各路零点，不再引用已移除的共用中点宏。
- `test_runtime_integration.py` 与 `runtime_mock/scenarios.c`：默认回中/过载/F3 applied 期望从 `servo_limits.h` 的中点或按路范围推导（Python 用 `servo_centers()` 读取四路宏），不再硬编码 1620；`test_runtime_recovery.py` 的预设入口桩断言继续按四路宏值传入。
- Keil `Dart_v2` 目标 AC5 V5.06 update 6 (build 750) 全量 Rebuild：`0 Error(s), 0 Warning(s)`（日志 `MDK-ARM/keil-servo-centers-20261226.log`），`Program Size: Code=56608 RO-data=2088 RW-data=932 ZI-data=105756`（RAM 合计 106688 B；ROM 合计 59628 B）；`Dart_v2.axf` 895240 B / SHA-256 `E7424146BB0840893A3AEE37515526D3479438CABA74893038ED57BEDC2FEB03`，`Dart_v2.hex` 165447 B / SHA-256 `72AF3CE2B9C162CF3D08011A00E934A766592CD67627848D8B5BECE773287512`。

**验证边界（2026-12-26 晚，当前）**：只执行主机测试和 Keil 全量编译，**未烧录、未做板级/舵机/电池测试**。各舵机真实机械零位/方向/行程、共用幅度与软件范围、单路调参后其它通道输出独立、F3 绝对预设在新中点下的偏转/钳位、实际 PWM/电流/温升与闭环响应均待硬件验证；仅默认四路 1620U 时主机测试确认输出与改前行为一致。风险见 [R-017](context/RISKS.md#r-017-舵机中点独立配置仅主机与编译验证)。

### 2026-12-26 早些时候：F3 初始舵机姿态与 Stage 切换时间参数化（历史）

在保留工作区既有未提交 PID/`alg_pid.c` 修改的基础上完成 [D-012](context/DECISIONS.md#d-012)，并执行：

| 检查对象 | 结果与范围 |
| --- | --- |
| `test_runtime_*.py` | **16 项通过**（原 15 + 新增 `test_runtime_f3_preset.py` 1 项） |
| `test_core.c` | GCC C99 编译并运行通过（原范围） |
| `test_servo_stop.c` | GCC C99 编译并运行通过（原范围） |
| `tools/flight_viewer/test_capture.py` | 8 项通过（原范围） |
| Keil AC5 全量 Rebuild | `Dart_v2` 目标 0 Error / 0 Warning，见下 |

- `test_runtime_f3_preset.py`（新增）：真实 `Module/servo_control.c` + mock HAL。四路不同脉宽一次 `ServoControl_PublishPulseUS()` 后，帧边界前 applied/比较值均不变，跨一次 TIM2 帧边界四路 CCR 同批改变、再跨一次 applied 全为预设值；`{1000,1419,1821,70000}` → `{1420,1420,1820,1820}`、`{1420,0,UINT32_MAX,1821}` → `{1420,1420,1820,1820}`（运行期钳位）；预设后 `ServoControl_Publish(全零)` 整帧覆盖回 1620；空指针与停输出后拒绝且不改已停状态。
- `test_runtime_bit_open.py`：Stage1/Stage2 及后续取样时刻改由 `BIT_STAGE1_TO_STAGE2_MS` 推导（宏值仍 Stage1、`+1` 进入 Stage2），调参后不再依赖 500/501 字面量。
- `test_runtime_recovery.py`：新增 `ServoControl_PublishPulseUS` 桩；`Flight_Arm()` 成功前传入四个宏值、失败留 BENCH/不置 `auto_arm_attempted`/不改 `flight_error`与 PWM 状态。
- `runtime_mock/scenarios.c`：手动命令 `5` 与自动布防进入 F3 后，经真实 `servo_control` 两次帧回调，`applied` 四路等于钳位到软件范围后的宏值；原启动/停止/故障场景保持通过。
- Keil `Dart_v2` 目标 AC5 V5.06 update 6 (build 750) 全量 Rebuild：`0 Error(s), 0 Warning(s)`（日志 `MDK-ARM/keil-f3preset-stage-20261226.log`），`Program Size: Code=56424 RO-data=2040 RW-data=932 ZI-data=105756`（RAM 合计 106688 B；ROM 合计 59396 B）；`Dart_v2.axf` 893908 B / SHA-256 `F511F02B163CB261A20ABF5EAA168611E984AA0B684C265A0585BD64FAF213AA`，`Dart_v2.hex` 164788 B / SHA-256 `0824BB4DC0252A4797DFFE452BAAB01AECBA4EB5D580344CAC882BC909C757E9`。

**验证边界（2026-12-26）**：只执行主机测试和 Keil 全量编译；**未烧录、未做板级/舵机/电池测试**。预设的实际舵面方向、机械行程、静态偏转电流/发热、对早期低头的补偿效果、进入 F3 到首帧预设的延迟、`disarm` 后保持及阶段宏调参后的姿态响应均待硬件验证；`BIT_STAGE1_TO_STAGE2_MS` 过小/过大时某阶段无有效控制帧（`>100 ms` 门控、`>=4000 ms` 截止与 5 ms 控制节拍决定）。风险见 [R-016](context/RISKS.md#r-016-f3-初始舵机姿态与阶段切换时间参数仅主机与编译验证)。工作区既有未提交修改不属本次改动，仍保留在原处。

### 2026-12-24 晚：QEKF 与低电压保护（历史）

2026-12-24 晚，在已迁移控制链的基础上把主工程姿态解算从 Mahony 替换为 QEKF，随后又按用户确认加入低电压保护，并在当前工作区执行：

| 检查对象 | 结果与范围 |
| --- | --- |
| `test_runtime_*.py` | **15 项通过**（原 11 + QEKF 2 + 低电压 2）。新增 `test_runtime_qekf.py` 与 `test_runtime_low_voltage.py`；原有控制、状态机、日志、恢复测试全部通过 |
| `test_core.c` | GCC C99 编译并运行通过（原范围） |
| `test_servo_stop.c` | GCC C99 编译并运行通过（原范围） |
| `tools/flight_viewer/test_capture.py` | 8 项通过（原范围） |

QEKF 主机检查细节：

- `tests/flight/test_attitude_qekf.c`（8 组 PASS）：参数 Q1=10/Q2=0.01/R=1000/lambda=1/accLPF=0.03、种子写入、Euler 口径、无效初始化回退；水平与 Roll=12°/Pitch=−7° 2 s 静态保持；feedback=1 融合 vs feedback=0 纯预测（残余 gyro +0.02/−0.015 rad/s 2 s：融合 Roll/Pitch=0.108°/−0.081°、偏置估计约 +0.0145/−0.0109 rad/s；纯预测漂到 2.29°/−1.72°、偏置仍 0）；1 g/0.5 g 倾斜加速度跟踪、零向量保护、IIR 时间基准真实递推（0→2 m/s² 一步 0.085、二步 0.219、最终 2.0）、非法输入 `memcmp` 状态不变、多实例隔离与 `Attitude_Update` 兼容；内部复位/发散拒绝（注入零先验四元数触发 `q2sum` 回退、`1e38` 有限偏置、`Inf` 偏置，均返回 0、保留上一有效四元数/Euler、重播种后恢复）。
- `tests/flight/test_imu_flightmode_qekf.c`（真实 `Module/imu_task.c` + 假 BMI088/HAL，两场景 PASS）：
  - `prelaunch`：标定后保持 `flight_mode=0`，注入残余陀螺原始 (−20,+15,0)（机体系约 +0.0213/−0.0160 rad/s）与水平加速度 2 s（200 Hz），Roll/Pitch=**0.1145°/−0.0859°**、Yaw≈−0.0001°、四元数模长 1、状态 RUNNING/error 0；若不融合应纯陀螺漂约 2.44°/−1.83°。
  - `gated`：先 `flight_mode=0` 融合 2 s 学习偏置（同上 0.1145°/−0.0859°）；调用 `IMU_SetFlightMode(1)` 模拟发射触发后再纯预测 2 s，Roll/Pitch=**0.7791°/−0.5846°**（融合若仍开启应被拉回约 0.1°；偏置若被清零则漂约 2.4°/−1.8°）；再设 `flight_mode=0`、零陀螺 2 s 恢复融合，回到 **−0.2639°/+0.1979°**，全程样本有效、模长 1、无 error。该测试直接验证主工程所选“发射前融合 / 发射后仅陀螺预测且保留状态 / 结束后恢复”的门控。
- `test_runtime_recovery.py` 的 IMU 提取测试同步改为初始化 QEKF 并链接 QEKF 源；原 SPI 失败/削顶/恢复/超时断言全部保留通过。其它运行时测试未改行为。

低电压主机检查细节（`tests/flight/test_runtime_low_voltage.py`，2 项 PASS）：

- `test_low_voltage.c`（生产 `Service/power.c`、`Module/buzzer.c`，电池 ADC 用脚本替身；每个模式独立进程）：`high`（7000/7500 mV 不动作）；`single`（7000 不算低、6999 mV 单声+PB0，之后回升不释放 PB0）；`four`（t=0/2/4/6 s 低 → t=6 s 四声；持续低到 12 s 不重复）；`interrupted`（t=2 s 回升打断，t=4/6/8/10 s 重新连续低 → t=10 s 四声）；`read_fail`（ADC 失败打断，t=10 s 四声）；`fail_first`（首次失败不动，t=2 s 首次低单声，t=8 s 四声）；`state_restart`（t=0 低后进入飞行停采清计时，t=6 s 回到监控立即重采并重新累计 → t=12 s 四声）；`excluded`（全程飞行态不采不响不写 PB0）；`arm_priority`（布防双响进行中低电压取消布防双响，只发单声）。逐毫秒核对 150 ms 高音/150 ms 间隔脉冲、PB0 仅首次写 SET、单声/四声次数；9 个模式全部 PASS。
- `test_low_voltage_app.c`（真实 `App/dart_app.c` + `Service/power.c` + `Module/buzzer.c`，Flight 用桩）：`DartApp_RunOnce` 在 BENCH 首采低 t=1000 ms → 单声(1000–1150)+PB0；切到 FLIGHT 不采样；t=3000 回 `WAIT_LAUNCH` 立即重采并累计 t=3000/5000/7000/9000 → t=9000 四声；确认运行循环确实按状态门控，且不改其它 Flight 行为（桩仅验证接线/状态判断）。**`DartApp_Fatal` 的 FAULT 巡检与蜂鸣仅代码接线；无独立无限循环主机断言。**

**Keil 全量构建（2026-12-24 21:38，含低电压保护）**：`Dart_v2` 目标使用 Arm Compiler 5.06 update 6 (build 750)，`0 Error(s), 0 Warning(s)`（Rebuild 日志 `MDK-ARM/keil-lowvoltage-20261224.log`）。`Program Size: Code=56284 RO-data=2024 RW-data=932 ZI-data=105756`（RAM 合计 106688 B，约 104.19 KiB，低于 128 KiB；ROM 合计 58416 B）。当前输出 `MDK-ARM/Dart_v2/Dart_v2.axf`（892620 B，SHA-256 `790527F92E92AB32A2757987B9FF2F6F0834E66357223D453A72BCE44F6FE951`）与 `Dart_v2.hex`（**164346 B**，SHA-256 `90CC5B49F5ACF02B9A5ED717AD0676F288A1C12CAA48D28B8C05E198FDFA4411`）。map 确认 `imu_task.o → Attitude_UpdateMode → QEKF_Update`、`Filter_IIRLowpassN → get_time_ms`，以及 `DartApp_RunOnce/DartApp_Fatal → Power_LowVoltageTask/Power_UpdateBuzzer`、`Buzzer_Alert/RequestPowerCutoff` 已链接。**此前 QEKF 迁移时（20:02）构建为 Code=55784/HEX 162943 B SHA-256 `8ECFF625…73D2`（日志 `keil-qekf-20261224.log`），已被本次构建取代。未执行烧录或主工程板级测试。**

**验证边界**：QEKF 迁移只改变姿态解算及必要时间/复位保护；随后低电压保护只新增巡检/蜂鸣/PB0 锁存及相应测试/文档。控制链参数、PID、LPF、DWT 步长、自动布防/发射流程、状态机、PWM 帧、舵机映射、串口协议与日志布局均未改。`.axf` 无新增版本串（用户选择不加 `version`）。低电压阈值 7000 mV 依赖未校准 ADC 参考/分压；**用户确认“只拉高 PB0，其他保持不变”，所以 USB 供电持续运行时自动布防/发射检测/舵机/命令照旧，欠压锁存不阻止这些行为**；PB0 外部断电能力、蜂鸣实际声音、WAIT_LAUNCH 每 2 s ADC 采样对发射检测的时序影响均未实测。主机测试中 QEKF 数值与低电压状态机均为软件断言，**不等于主工程实机精度或飞行可用**。v3 测试工程的两份静止日志有独立分析记录（QEKF 静态稳定，fin RMS 相对 v2 固定基线偏高约 +17.5%/+27.8% 但无限位/>20°/饱和）；v3 与主工程代码路径同源但板级条件不同，不能替代主工程实机数据。详见 [R-014](context/RISKS.md#r-014-主工程-qekf-姿态仅主机与编译验证)、[R-015](context/RISKS.md#r-015-低电压保护仅主机与编译验证)。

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
- 电池实测电压与 ADC 读数标定、电池化学体系/串数/保护板、软件 7000 mV 阈值对应真实端电压；PB0 实际拉高与外接电源板断电/保持效果；蜂鸣器单声/四声实际响度与时序；WAIT_LAUNCH/FAULT 巡检实际行为、USB 下欠压锁存时仍可自动布防/发射的风险、ADC 失败/回升/中断重计的真实边界（见 [R-003](context/RISKS.md#r-003电池电压换算未校准低压软件保护已接入但未板级实测)、[R-015](context/RISKS.md#r-015-低电压保护仅主机与编译验证)）。
- 当前板卡上的固件版本是否对应工作区源码（未新增 `version` 命令、日志无版本串）。

主机测试和编译成功都不能代替机构台架、示波器检查或实飞验收。当前控制器未有足够硬件证据支持实飞。
