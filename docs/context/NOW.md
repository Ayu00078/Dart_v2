# 当前工作状态

本文件记录当前有效状态。项目能力和使用方式以[README](../../README.md)、串口细节以[USART2 协议](../usart2-protocol.md)为准。

## 当前目标与结果

2026-12-21 已按用户确认完成 `Dart_v2` 结构整理：工程/配置入口统一为 Dart_v2；应用、服务、设备模块和算法分层；舵机台架命令与 CSV 字段改用位置名；移除未在当前构建中使用的旧控制链源码，并将有价值的旧计划/审查正文保存在 history。具体映射见 [MAP.md](MAP.md)。

当前源码入口为 `Core/Src/main.c` → `App/dart_app.c` → 应用状态机、服务、设备模块与算法适配器。活动控制器入口为 `Algorithm/bit_open_control.c`，其开源依赖位于 `Algorithm/bit_open/`。OpenMV 任务默认关闭，USART6 初始化与模块保留。默认配置 `calibrated=1`，通过配置门控后启动舵机 PWM，并允许合法 BENCH 操作、手动布防及自动布防尝试；主机测试另覆盖显式无效配置的拒绝路径。

2026-12-24 已把固定台架验证的 LpfSweep 最终控制链应用到主工程：h/v Kp=0.2、h/v 模糊 Kd 表 ×0.2、X/Y/Z 速率反馈一阶低通 `fc=80`；PID/滤波改用相邻有效控制更新的 DWT 实测步长，布防/复位全量清 PID 与滤波历史。自动布防、发射保护、真实发射流程、状态机、PWM 帧、串口协议和日志布局均未改动。主工程主机测试与 Keil 全量构建通过；其后用户自行烧录并手持飞镖手动挥动触发加速度门槛，采集 213 条日志（`Dart Flight Logs/2026-12-24_17-59-36`）：WAIT→GUARD→FLIGHT→FINISHED、4 s 停波、`error=0`、clips=0 正常，Kp 字段与迁移配置一致，**用户确认舵机趋势方向正确**。日志中首控三轴饱和、Stage1 全行限位、Stage2 pitch 误差到 −45.8°、yaw +35.8°，**用户说明这是因为一直手持并手动挥动飞镖，姿态变化属预期，不视为控制失效或方向问题**；该次仍不是飞行或静噪验收，不能据此宣称可飞。**未做 5 ms/PWM/舵机轴/闭环/飞行验证，禁止飞行。** 详见 [D-009](DECISIONS.md#d-009)、[R-013](RISKS.md#r-013低增益低通控制链仅固定台架静态验证) 及工作区外分析报告 `Dart_v2_test_JitterAnalysis/DART_V2_MAIN_MANUAL_LAUNCH_175936.md`。本次改动与此前已存在的修改已一并提交到本地 Git；`tmp/` 未跟踪文件不在提交内，未推送。

2026-12-24 晚，用户要求“同样的，把主工程也改成 qekf”。已按用户确认完成主工程姿态解算迁移：`Algorithm/attitude.c` 驱动北理工开源 QEKF（`QEKF_Init(...,10,0.01f,1000,1,0.03f)`；保留 1000 样本陀螺零偏校准；当前加速度 Roll/Pitch、Yaw=0 种子；Euler 仍用原固件 Z-Y-X 口径；`lib_time.h` 接 `HAL_GetTick()` 使加速度 IIR 递推；`reset_count`/偏置范围/非有限保护）。**用户选择保留主工程发射阶段门控**：发射前 `flight_mode=0` 融合加速度；检测发射触发后 `flight_mode=1` 仅用陀螺预测，但保留 QEKF 偏置/协方差/IIR 状态；`IMU_SetFlightMode` 不再清零滤波器，结束后恢复融合；未新增外部模长/失重门限。**未改**自动布防、发射保护、真实发射流程、状态机、控制链、舵机、PWM、日志/CSV/DLG2、USART2 命令集；按用户选择**未新增 `version` 命令或日志列**。详见 [D-010](DECISIONS.md#d-010)、[R-014](RISKS.md#r-014-主工程-qekf-姿态仅主机与编译验证)、[软件验证说明](../flight-control-test.md#当前主机检查)。QEKF 迁移时主机测试 13 项、Keil Code=55784/HEX 162943 B SHA-256 `8ECFF625…73D2`（`keil-qekf-20261224.log`，已被后续低压构建取代）；**该版本尚未烧录，无主工程 QEKF 实机数据；仍禁止飞行。** 同源 v3 测试工程已回传两份静止日志（见 `Dart_v2_test_JitterAnalysis/HANDLEFLIGHT_V3_STATIC_FIXTURE.md`）：QEKF 静态稳定、无阻断问题，但 fin 步长 RMS 比 v2 固定基线偏高约 +17.5%/+27.8%，静态数据不能验证偏置/动态/Yaw/强机动；不能替代主工程实机验证。

2026-12-24 更晚，用户要求修复“主工程没有检查电压是否欠压”，经 `/grill-me` 确认后已实现非飞行阶段低电压保护（[D-011](DECISIONS.md#d-011)）：除 `LAUNCH_GUARD`/`FLIGHT` 外全部状态（含 `WAIT_LAUNCH`/`FINISHED`/`FAULT`）进入监控立即首采、之后每 2 s 用现有 4 样本平均采样；首次成功均值 `<7000 mV` → 单声 150 ms 高音 + 拉高 PB0 并永久锁存；从首次低起 t≈2/4/6 s 都成功且低（4 次低、跨度 ≥6 s）→ 四声（150 ms 高音/150 ms 间隔）；中途 ≥7000 mV 或 ADC 失败清零连续低，可重新累计；四声最多成功一次、单声仅首次低一次；离开监控停采/清计时，回来立即重采。**用户明确选择“只拉高 PB0，其他保持不变”**：不改状态/PWM/舵机/自动布防/发射检测/命令/日志，USB 供电时这些照常运行；手动按键原阻塞 `Power_CutOff()` 保留。当前 `test_runtime_*.py` **15 项**（新增 `test_runtime_low_voltage.py` 9 个状态机模式 + `DartApp_RunOnce` 集成）、viewer 8 项、`test_core.c`、`test_servo_stop.c` 通过；Keil AC5 全量 Rebuild 0 Error/0 Warning，Code=56284 RO=2024 RW=932 ZI=105756，RAM 合计 106688 B，HEX 164346 B / SHA-256 `90CC5B49F5ACF02B9A5ED717AD0676F288A1C12CAA48D28B8C05E198FDFA4411`（日志 `MDK-ARM/keil-lowvoltage-20261224.log`）。**尚未烧录、无电池/ADC/PB0/蜂鸣/板级实测；无新增串口/日志字段；仍禁止飞行。** 风险见 [R-003](RISKS.md#r-003电池电压换算未校准低压软件保护已接入但未板级实测)、[R-015](RISKS.md#r-015-低电压保护仅主机与编译验证)。

2026-12-26，经 `/grill-me` 逐项确认完成两项改动（[D-012](DECISIONS.md#d-012)）：① `Module/servo_limits.h` 新增 `SERVO_F3_RU_PULSE_US`/`SERVO_F3_LU_PULSE_US`/`SERVO_F3_LD_PULSE_US`/`SERVO_F3_RD_PULSE_US`（默认各 1620U，绝对脉宽 µs，运行期钳位 1420–1820 µs）；`Flight_Arm()` 门控通过后整帧排队，进 F3 后下一 TIM2 帧边界生效并保持到进入 F5 后第一次 `ServoControl_Publish()` 接管，`disarm` 回 BENCH 不撤预设，提交失败留在 BENCH；② `Algorithm/bit_open_control.h` 新增 `BIT_STAGE1_TO_STAGE2_MS`（默认 500U），只替换 `elapsed_ms <= 500U` 一处，含等号边界、从 `launch_tick` 起算与其它门控不变。当前 `test_runtime_*.py` **16 项**（新增 `test_runtime_f3_preset.py`）、viewer 8 项、`test_core.c`、`test_servo_stop.c` 通过；Keil AC5 全量 Rebuild 0 Error/0 Warning，Code=56424 RO=2040 RW=932 ZI=105756（RAM 106688 B），HEX 164788 B / SHA-256 `0824BB4DC0252A4797DFFE452BAAB01AECBA4EB5D580344CAC882BC909C757E9`（日志 `MDK-ARM/keil-f3preset-stage-20261226.log`）。**未烧录、无板级数据；F3 预设姿态的实际转向/行程/补偿效果、F3 静态偏置的电流/发热、进入 F3 到首帧延迟、阶段时间改参后的姿态响应均待硬件验证；仍禁止飞行。** 工作区既有未提交 PID/`alg_pid.c` 修改原样保留；本次与低压保护等改动仍未提交/推送。风险见 [R-016](RISKS.md#r-016-f3-初始舵机姿态与阶段切换时间参数仅主机与编译验证)。

2026-12-26 更晚（**当前状态**，取代上一段的舵机宏值/范围/构建记录）：按要求完成舵机中点独立配置（[D-013](DECISIONS.md#d-013)、[R-017](RISKS.md#r-017-舵机中点独立配置仅主机与编译验证)）。`Module/servo_limits.h` 用 `SERVO_PWM_RU_CENTER_US`/`SERVO_PWM_LU_CENTER_US`/`SERVO_PWM_LD_CENTER_US`/`SERVO_PWM_RD_CENTER_US` 四个独立宏配置各路中点（默认各 1620U），四路共用 `SERVO_PWM_MAX_DEVIATION_US`（工作区既有值 240U）及 `SERVO_US_PER_RAD`（400）/`SERVO_FIN_MIN_RAD/MAX_RAD`；每路 `SERVO_PWM_<位置>_MIN_US/MAX_US` = 本路中点 ± 共用幅度（默认 1380–1860U），原共用 `SERVO_PWM_CENTER_US`/`MIN_US`/`MAX_US` 移除。`FlightConfig_LoadExample/Validate` 按路取中点/范围；`ServoControl_Init` 用各路 `trim_us`；`ServoControl_Publish` 按本路中点换算与范围钳位；`SetPulse` 与 F3 `PublishPulseUS` 按被操作通道范围检查/钳位；编译期检查每路中点 ± 幅度在单个 20 ms 帧内。F3 四个宏保持绝对脉宽且独立于中点（当前保留工作区既有值 1740/1500/1500/1740）。当前 `test_runtime_*.py` **16 项**、viewer 8 项、`test_core.c`、`test_servo_stop.c` 通过；Keil AC5 全量 Rebuild 0 Error/0 Warning，Code=56608 RO=2088 RW=932 ZI=105756（RAM 106688 B，ROM 59628 B），HEX 165447 B / SHA-256 `72AF3CE2B9C162CF3D08011A00E934A766592CD67627848D8B5BECE773287512`（日志 `MDK-ARM/keil-servo-centers-20261226.log`）。**未烧录、无板级数据；各舵机实际中点、方向、行程、共用幅度、独立调参后的真实 PWM/电流/闭环响应均待硬件验证；仍禁止飞行。** 工作区未提交的 PID/`alg_pid.c` 修改仍原样保留；所有改动未提交/推送。

## 舵机命名与验证

2026-12-23 已按用户更正的[舵机位置](../../README.md#舵机位置)交换 RU、LD 的 PWM 输出通道，修正 Pitch 混控符号，保留 Yaw、Roll 符号和[第二阶段关闭 Pitch 角度环的设计](DECISIONS.md#d-008)。枚举和 DLG2/CSV 槽位未变；解读旧记录前需核对固件及接线。

沿用用户确认的[默认标定状态](DECISIONS.md#d-003只有有效配置允许执行器输出和布防)及[读数方向](DECISIONS.md#d-007)。[主机检查与 Keil 全量构建](../flight-control-test.md#当前主机检查)通过；用户随后自行烧录并完成一次手持挥动触发采集（见上），本工作区未操作硬件。

## 未决事项

- 舵机安全行程、角度换算斜率、供电和 PWM 波形仍待硬件核验。
- 北理工移植控制器的实际闭环方向、时序和飞行性能没有本次硬件证据；不得将本次软件重构或主机测试视为实飞可用。
- 机构装配/飞镖板版本、完整标定数据和 OpenMV 实装固件版本待核实。
- 低 Kp + 低通控制链目前只有 `HandleFlight_v2` 固定台架 40 Hz 静态证据：5 ms 高采样、LPF 相位、Roll 有效增益下降后的闭环、大误差/扰动方向、真实舵机/机械/供电与飞行均未验证。
- 主工程 QEKF 尚无烧录后的实机数据：X/Y 偏置/动态强机动/Yaw、发射后纯陀螺阶段、1 kHz 采样下耗时/丢样、内部故障恢复及带载/闭环/飞行均未验证；自动布防/发射流程虽未改，但姿态源更换后的实际触发与保护行为仍需日志确认。
- 低电压保护尚无板级数据：7000 mV 软件阈值依赖未校准的 3.3 V 参考/1:4 分压，不等于实测保护板阈值；PB0 实际拉高/外接电源板切断、蜂鸣单声/四声实际声音、WAIT_LAUNCH/FAULT 巡检时序、ADC 失败/回升边界均待实测。按用户选择，欠压后不停 PWM/不取消布防/发射检测；USB 供电下仍可能继续布防或触发，不能当作防过放/安全停机保护。
- F3 初始舵机姿态与阶段切换时间均只有主机/编译验证（[R-016](RISKS.md#r-016-f3-初始舵机姿态与阶段切换时间参数仅主机与编译验证)）：预设脉宽的实际转向/行程/电流/发热、补偿低头效果、进入 F3 到首帧延迟、`disarm` 保持行为、阶段宏调参后的闭环姿态响应均未实测；宏值被运行期钳位、切换边界受 100 ms/4000 ms 门控限制。
- 各舵机中点独立配置与共用幅度只有主机/编译验证（[R-017](RISKS.md#r-017-舵机中点独立配置仅主机与编译验证)）：各路实际机械零位、方向、行程、电流/温升及调参后其余通道不受影响均未实测；软件范围由本路中点 ± 共用幅度派生（默认 1380–1860 µs），只是暂用软件限制；F3 绝对预设脉宽在新中点下的偏转角/钳位会变化，需一并台架核对。
- 本次控制链迁移及此前已存在的修改已保存在本地 Git，未推送；`tmp/` 未跟踪文件未纳入提交。板上烧录固件与本地提交/HEX 的对应关系建议保留记录（日志无版本 ID）。
- QEKF 迁移已提交到本地 `47faae2`（未推送）；低电压保护改动目前留在工作树，尚未提交/推送。

## 下一步

1. 若要把当前主工程烧入板卡，先在固定台架、卸载/限流、可立即断电的条件下核对构建与板上固件对应关系；先做安全静态与无载荷波形检查，不带镖、不带载、不飞行。
2. 继续核验机构行程、舵效、DWT 实测控制间隔/PWM 波形和闭环小扰动响应；默认配置已标记有效，不得把软件标记当作这些硬件验证的替代证据。
3. 5 ms 级高采样、PA0/PA1/PA6/PA7 PWM/CCR、舵机轴位置/电流/机械行程与外部姿态测量通过前，不把当前固件升级为实飞版本。
4. QEKF 已接入主工程（保留 `flight_mode` 发射后纯陀螺门控、无新增 version/日志列）；下一步先在不装镖/不带载/不发射的地面固定台架或按用户计划的手持挥动条件下采集主工程 QEKF 日志，检查触发门控、姿态稳定/动态、误差/限位/停波与 error/flags；再评估是否具备更广测试条件。未取得主工程 QEKF 实机证据前不得飞行。
5. 低电压保护需在卸载/限流/可立即断电条件下先做板级核对：外部万用表对照 ADC 读数/阈值、PB0 与外部电源板实际断电保持、蜂鸣单声/四声及优先级、WAIT_LAUNCH/FAULT/回退状态采样时序、ADC 失败/回升重计；确认安全后再评估是否满足使用需求。低电压锁存不停止舵机/布防/发射，调试或试验时须额外防止误触发和过放。
6. F3 初始姿态与阶段时间：先在不带镖/卸载/限流的台架上逐路核对四个预设脉宽（含钳位）、舵机实际角度/电流/温升、进入 F3 到首帧 applied 的延迟、`disarm` 后保持行为；每次调宏后在台架确认 Stage1/Stage2 的切换帧和姿态响应，并保持 `>100 ms` 启动、`>=4000 ms` 截止与原始 PID/限幅机制不变。验证前不得带镖带载飞行。
7. 舵机中点独立配置：在安全限流台架上逐路校准并核对 `SERVO_PWM_<位置>_CENTER_US` 对应的实际零偏转脉宽、方向、行程与电流/温升，确认改单路中点只改变该路且默认 1620U 时输出与旧行为一致；共用幅度与 F3 绝对预设在新中点下的相容性也须实测，在此之前不得带载/带镖飞行。

操作入口见 [RUNBOOK.md](RUNBOOK.md)，安全边界见 [RISKS.md](RISKS.md)，已确认设计见 [DECISIONS.md](DECISIONS.md)。
