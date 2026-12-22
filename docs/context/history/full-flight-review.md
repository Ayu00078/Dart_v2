# 全流程审查与整改记录（P0–P2 软件范围）

本文件是 [全流程开发执行书](ai-full-flight-development-plan.md) 第 2–7 节所述本次审查的底稿和整改记录。它记录当前工作区、已经核对的符号/测试和仍待实机确认的边界，不表示飞行控制可用、已经命中或获准发布。长期规则与验证要求以 [AGENTS.md](../AGENTS.md) 为准；当前可接续状态见 [NOW.md](context/NOW.md)。

## 1. 基线与复核范围

- **日期**：2026-12-19。
- **仓库根目录**：`C:\Project\RM\Dart\Dart_v1`；`HEAD` 为 `53c22fc`。接手时已有 22 个已修改文件，另有未跟踪的 [安全执行书](ai-safety-recovery-plan.md)、[执行书](ai-full-flight-development-plan.md)、`tests/flight/runtime_mock/` 和 `tests/flight/test_runtime_integration.py`；这些文件全部保留，未清理、未提交。
- **主机工具**：Python 3.11.15、GCC (MinGW-w64) 15.2.0。本次未找到 `UV4.exe` 或 `armcc.exe`，因此没有执行 Keil 全量构建。现有 `MDK-ARM/keil-recovery-build.log` 是 2026-12-18 的历史证据，不能作为本次改动后的构建结果。
- **范围**：按用户使用顺序复核启动、设备初始化、等待、发射、初段姿态、视觉、目标/导引、接触停止、回收和结束状态；只对主机可验证的软件缺陷作修改。实机时序、舵机、相机和命中均未验收。
- **基线测试**：修改前，`test_runtime_*.py` 7 项、`test_capture.py` 7 项、`test_core.c` 与 `test_servo_stop.c` 均通过。修改后命令与结果见第 6 节。

## 2. 按使用顺序的审查

P0 要求“新鲜度、有效性、阶段”分别回答。下表的“允许输出”指正常调度下的软件行为，不代表引脚波形或机械保持力。

| 阶段 | 实际入口与调用条件 | 输入是否新且有效 | 实际允许的输出 | 异常/恢复 | 证据 | 缺口与下一步 |
| --- | --- | --- | --- | --- | --- | --- |
| 01 上电与开机提示 | `main()`；TIM4 初始化后双响，90 与 390 ms 的比较值 | 不涉及传感器 | 蜂鸣器；此时舵机 PWM 尚未初始化 | 蜂鸣器启动失败或后续初始化失败转入 `Error_Handler`，只轮询按键 | 主机 `test_boot_and_stop`、`test_display_and_faults`；软件调用证据 | 实际供电、声响和按键边界待实机；上电是硬件行为，固件不能验证 |
| 02 设备初始化 | `IMU_SetInstallMatrix`、`IMU_Init`、`FlightLog_Init`、`BitOpenControl_Init`；`FlightConfig_Validate` 通过才调用 `ServoControl_Init` 并启动四路 PWM | BMI088 DRDY 序号、`IMU_FLAG_VALID`、削顶与间隙标志、`IMU_STATUS` 由 `imu_task.c` 建立 | 仅配置校验通过才启动舵机；默认示例跳过 PWM 启动 | 初始化/校准失败使 `IMU_STATE_ERROR`；IMU 分步非阻塞初始化未实现；`OPENMV_ENABLE=0U`，视觉未纳入就绪门控 | `test_boot_and_stop` 的 `dstatus/dmanual/dfault/fault`；`test_imu_timeout_and_clipping_retry_without_recalibration` | 读就绪条件缺视觉；IMU 初始化仍阻塞并有 `HAL_Delay` 重试；实机初始化时序待核实 |
| 03 等待发射（3 s） | `V2FlightControlTask` 的 `BENCH` 分支从 IMU 就绪计时；`ArmFlight` 共用配置、PWM、日志、IMU 检查；自动只尝试一次 | 进入 `WAIT_LAUNCH` 后，只有 `IMU_CopyLatest` 得到新序号才继续 | 此阶段没有飞行输出；进入 F3 才双响 | 配置无效拒绝布防；`disarm` 提前取消；故障锁存到 F7 | `test_boot_and_stop`（2999/3000/回绕/取消）、`test_core.c` 配置校验 | 默认示例留在 F2 是预期行为；视觉就绪（P4）未纳入；实机提示未验证 |
| 04 发射确认 | `V2FlightControlTask` 的 `WAIT_LAUNCH` 分支：加速度幅值 ≥ 15 m/s²、候选后 ≥ 6 ms 且陀螺序号差 ≥ 5 | 只看带 `IMU_FLAG_VALID` 的新序号；削顶仍可能满足幅值，未单独要求轴向分量 | 只触发日志和进入 F4；不直接写 PWM | 候选取消、锚点失败转 F7；F4 内无新样本不补积分 | 主机场景直接注入候选并确认；代码符号见 `V2FlightControlTask` | 阈值、轴向、样本数无实机数据；6 g 量程与 80 ms 保护期是否合理待数据；G0-4 与真实发射/搬运段 |
| 05 初段姿态与阻尼 | 保护期结束后 `FLIGHT` 分支调用 `BitOpenControl_Update`（QEKF、弹道轴、PID/模糊 PID、平方根翼面表），再 `ServoControl_Publish` | 只处理新序号且带 `IMU_FLAG_VALID` 的样本；本次改用样本 `dt_s` 并拒绝 `dt<=0`、`dt>=20 ms`；重复序号返回失败 | 通过 `ServoControl_Publish` 发布一整帧；缺测/异常只保留已提交帧 | 飞行中 IMU、计算、发布失败只保持上一帧并继续保留独立截止；新样本恢复后继续 | `test_runtime_bit_open.py`（重复序号、无效 dt、dt 确实参与 QEKF 积分）、`test_flight_faults_...`；先前实飞显示姿态发散，当前仍不可用 | **主要缺口**：主循环仍每约 5 ms 才取一次最新样本，不是 1 kHz；开源 PID 固定 `dt=0.001 s`；配置 `cfg` 在适配层未使用（`(void)cfg`），增益、矩阵与舵效仍硬编码；QEKF 在发射加速阶段仍可能用加速度修正；失重切换、坐标符号和快照回滚缺实机证据。下一步是 G0-4 台架标定与回放，不是实飞调参 |
| 06 视觉量测 | `main.c` 中 `OPENMV_ENABLE=0U`；仅保留旧 `openmv_task.c` 的 7 字节色块帧解析 | 旧帧无序号、CRC、无目标帧或捕获时刻，只有找到目标才发帧 | 当前没有视觉输入进入控制；`OpenMV_Task` 不运行 | 旧状态机有超时和重启，但没有与主状态机连接 | 代码与 `docs/context/RISKS.md` R-005 | P4 整段未做：协议、重同步、无目标/故障帧、帧号与时间校验、标定和延迟数据均缺；G0-2/3 需要用户提供相机与靶标信息 |
| 07 目标状态与导引 | 当前工程没有目标相对状态、测距、LOS 角速度或导引律；控制阶段 2 仅保持垂直角速度环 | 不适用 | 无视觉导引输出；仅有初段/保持逻辑 | 无目标时仍沿阶段 2 到 4 s 截止；没有“按目标短暂预测后退回姿态保持”的实现 | 源码路径与 `ai-full-flight-development-plan.md` 2.2 节 | P5 未做；需要 G0-1/2/3 的靶、距离、相机/标定信息和纯质点/气动仿真门槛 |
| 08 接触停止、截止与结束 | `V2FlightTask` 在发射后 ≥ 80 ms 检查新加速度过载；满 4000 ms 独立截止；F4/F5 的 `disarm`；`V2FinishFlight` → `StopServoOutput` → `ServoControl_Stop` | 过载来自本轮新读取的加速度；缺测/削顶不伪造过载；结束判断不依赖 IMU 是否有效 | F6 后 `output_enabled=0`，帧回调和 `ServoControl_Publish` 都拒绝新帧；尾段只读已停止的输出 | 缺测只保持不停止；陀螺削顶/姿态无效不触发停止；停止失败保留记录与失败状态；迟到样本不能恢复 | `test_flight_faults_...`、`test_servo_stop.c`、`test_commands_and_recovery`；本次新增故障先于控制块时的保持测试 | 80 ms 前冲击被忽略，保护期与碰撞区分缺数据；只有一个 6 g 量程；无独立硬件停脉冲；`HardFault`/主循环挂死/掉电时软件不能自保。G0-5 待用户决定 |
| 09 回收与日志 | `V2LogTask` 每 25 ms 写 64 B；触发前 32 条、主区 224 条共 16 KiB SRAM；`FlightLog_Freeze` 后经 `0` 文本或 DLG2 读取 | 记录时间戳按发射时 IMU 时间加主循环经过时间生成；无新样本时清除 VALID、置间隙、`dt_us=0`；非新样本不冒充测量 | 日志写入失败不影响停止；冻结后修改接口已被拒绝 | RAM 日志在复位/掉电后丢失；掉电/复位前不能保证留存；F6 后约 500 ms 尾段再冻结 | `test_firmware_to_disk`（固件格式化到磁盘）、`test_capture.py`、`test_core.c` 冻结快照不变性 | **P1 缺口**：无构建/会话/参数/相机标定标识与事件区，25 ms 记录不含 1 kHz 控制/IMU 与视觉帧，无掉电保持；G0-6 待用户选择调试器行为与是否允许非易失存储 |

## 3. 实际编入与调用清单

依据 `MDK-ARM/Dart_v1.uvprojx` 的 `Application/User/Core` 组和当前源码调用点。Keil 本次未重新构建，因此“编入”指工程文件清单，不是本次链接结果。

| 源文件/模块 | 来源 | Keil 编入 | 运行入口与调用状态 | 输出/共享资源 | 测试替身或隔离 |
| --- | --- | --- | --- | --- | --- |
| `main.c` | 本仓库 | 是 | `main`、主循环、USART2/TIM 回调和状态机；实际运行 | 唯一状态机、停止请求、串口帧和日志写入入口 | `runtime_mock/scenarios.c`、`test_runtime_recovery.py` 提取函数 |
| `imu_task.c`、`attitude.c`、`bmi088.c` | 本仓库 | 是 | `IMU_Task`、EXTI 回调和 `IMU_CopyLatest`；实际运行 | BMI088 采样、姿态传播、`IMU_Sample` 快照 | `test_runtime_recovery.py` 的 IMU 桩；`runtime_mock` 的 IMU 桩 |
| `bit_open_control.c` 与 `bit_open/` 下 QEKF、弹道、PID、wing、查表、矩阵/数学/滤波、`alg_kf.c` | 开源移植（本仓库适配） | 是 | `BitOpenControl_Init/Reset/ObservePrelaunch/Update/GetLogData`；`Update` 只在飞行分支调用 | 四翼角请求；经 `ServoControl_Publish` 间接拥有 PWM | `test_runtime_bit_open.py` 用示例配置跑数值；`test_runtime_recovery.py` 用 `BitOpenControl_Update` 桩测试状态机 |
| `bit_open_compat.c` | 开源兼容适配 | 是 | 提供 `shooting_fsm` 等符号和 MicroLIB 的 `system` 桩；无运行入口 | 无输出 | GCC 主机链接验证 |
| `flight_config.c` | 本仓库 | 是 | 启动加载、`FlightConfig_Validate`、`ArmFlight` 与台架命令检查 | 默认 `calibrated=0`；配置校验决定是否启动 PWM 和布防 | `test_core.c`；`runtime_mock/scenarios.c` 的独立有效测试配置 |
| `servo_control.c` | 本仓库 | 是 | `ServoControl_Init/Publish/Stop`、TIM2 更新回调 `ServoControl_OnFrameStart`；实际运行 | 独占四路 CCR 提交、整帧与停止锁存 | `tests/flight/servo_mock`、`test_servo_stop.c` |
| `flight_log.c`、`flight_log_csv.c` | 本仓库 | 是 | `FlightLog_*`、`FlightLogCsv_FormatRow`；由 `V2LogTask` 和命令分支调用 | 16 KiB RAM 日志；冻结快照 | `test_core.c`、`test_runtime_recovery.py`、`test_firmware_to_disk` |
| `flight_reference.c` | 本仓库 | 是 | 仅 `FlightReference_ClearAnchor/SetAnchor/Reset` 在活动路径；`FlightReference_Update` 在 `#if 0` 内 | 仅发射前锚点；不发布 PWM | `test_core.c`、`test_runtime_recovery.py` 桩 |
| `flight_control.c`、`control_allocator.c` | 本仓库（旧 v2） | 是 | 仅 `FlightControl_Reset` 在活动路径被调用；`FlightControl_Update`/`ControlAllocator_Update` 在 `#if 0` 内，不参与运行 | 无活动 PWM 输出 | `test_core.c` 的算法测试，不代表运行路径 |
| `openmv_task.c` | 本仓库 | 是 | `main.c` 的 `OPENMV_ENABLE=0U` 使 `OpenMV_Init/Task/OpenMVDebugOutputTask` 不执行；USART6 回调仍保留符号 | 当前无视觉输出 | 无主路径测试；只有旧的 7 字节解析状态机 |
| 厂商 HAL、CMSIS、`startup_stm32f411xe.s` | 生成/厂商 | 是 | 时钟、UART、TIM、SPI、ADC、GPIO 和中断入口 | 外设寄存器与语法时序的最终执行者 | `tests/flight/runtime_mock/stm32f4xx_hal.h` 只覆盖所需接口；不验证真实中断延迟 |

只读但不在本轮整改范围：`Extern_visioncode/mian.py`（相机脚本，当前运行路径未启用）、`tools/flight_viewer/`（回收工具，保留现有行为并已在联测中使用）、`docs/flight-control-v2-implementation-plan.md` 与 `docs/bit-open-source-control-port-plan.md`（历史设计/方案，不是运行证据）。

## 4. 本轮发现的缺陷与修改

以下都是主机注入可复现的软件问题；它们不改变“默认示例不布防”和“当前控制不可用于实飞”的结论。

### V-01 飞行中 IMU 状态报错后，同一轮仍可消费故障前样本

- **复现输入**：`tests/flight/test_runtime_recovery.py` 中新增场景把 `IMU_Status.state` 置为 `IMU_STATE_ERROR`，在控制块之前调用 `V2FlightTask(1005)`，并保留一个序号尚未处理的旧样本。
- **修改前**：`V2FlightControlTask` 顶部调用 `V2EnterFault(FLIGHT_ERROR_IMU_STALE)` 后继续向下执行，`v2_last_imu_sequence` 与 `sample.sequence` 不同，于是调用 `BitOpenControl_Update` 并发布，违反了“陀螺削顶/状态错误时保持上一有效输出”。
- **根因与修改**：状态检查分支只设置保持标志，没有结束本轮；在 `Core/Src/main.c` 的该分支补上返回，保证 `V2EnterFault` 后不再执行采样消费和发布。
- **复测**：新场景断言 `publishes==0`、`v2_control_valid==0`；恢复 `IMU_STATE_RUNNING/OK` 后下一个样本才重新发布。

### V-02 保护期结束可能用发射时旧样本重置参考

- **复现输入**：`flight_v2_state=LAUNCH_GUARD`、`v2_last_imu_sequence` 等于发射样本序号，80 ms 后没有新样本或只有无效样本。
- **修改前**：保护期结束分支只检查 `IMU_CopyLatest` 成功，不检查序号与 `IMU_FLAG_VALID`，会用旧 `q_nb` 重置参考并进入 `FLIGHT`。
- **根因与修改**：`Core/Src/main.c` 的保护期结束分支要求 `sample.sequence!=v2_last_imu_sequence` 且样本有 `IMU_FLAG_VALID`，否则 `V2EnterFault(FLIGHT_ERROR_IMU_STALE)` 并保持/等待；成功时一并更新最后序号与样本时刻。
- **复测**：新增三步行依次断言：同一序号不得进入 FLIGHT；无效样本不得进入；新有效样本才进入并更新 `v2_last_sample_tick`。

### V-03 活动控制器忽略样本实际周期，重复序号会返回“成功 + 中立舵面”

- **复现输入**：`tests/flight/test_runtime_bit_open.py` 用示例配置初始化控制器，先完成发射前快照和目标捕获，再用相同序号调用 `BitOpenControl_Update`；另分别在 `dt_s=0`、`dt_s=0.020`、无效标志和 `dt_s=0.001/0.004` 下调用。
- **修改前**：`update_ins` 向 `QEKF_Update` 固定传 `0.001f`，忽略 `IMU_Sample.dt_s`；重复序号分支把 `out` 清成四路零并返回 1，若调用方直接接受该返回，就会把“重复样本”变成中立舵面指令；对无效 dt 也没有统一拒绝。
- **根因与修改**：`Core/Src/bit_open_control.c` 增加 `sample_dt` 检查（有限、`0<dt<0.020`），把样本实际 `dt_s` 传给 QEKF；`ObservePrelaunch` 与 `Update` 共用；`Update` 对非 `IMU_FLAG_VALID` 样本、重复序号或无法取得 dt 的样本返回 0，保持调用者上一帧而不改写输出数组。
- **复测**：新测试断言重复序号返回 0 且输出数组与调用前逐字相同；无效 dt/标志返回 0；同一初始条件下 `dt=0.004` 的滚转积分量大于 `dt=0.001` 的两倍，证明实际 dt 参与而不是固定 1 ms。
- **仍未关闭**：主循环只约每 5 ms 调用一次控制器且开源 PID 仍固定 `dt=0.001 s`；本轮没有改调度和 PID 参数。必须先量最坏执行时间，再决定 1 kHz 调度/样本队列；在此之前不宣称满足 1 kHz 控制要求。

### V-04 冻结日志的元数据仍可被接口改写

- **复现输入**：`tests/flight/test_core.c` 先生成并序列化非空记录，调用 `FlightLog_Freeze` 后直接调用 `FlightLog_SetLastError`、`FlightLog_NoteQuantizationClip`，再比较序列化字节和裁剪计数。
- **修改前**：`FlightLog_Append` 检查冻结，但这两个接口没有；直接调用会改写已导出快照的内容/计数。正常调度调用侧已有检查，因此这是接口层缺陷，是否现场触发不能由主机断言。
- **根因与修改**：`Core/Src/flight_log.c` 在 `FlightLog_SetLastError` 与 `FlightLog_NoteQuantizationClip` 入口增加冻结检查，冻结后保持原错误与裁剪计数。
- **复测**：新断言在冻结后两条接口调用不改变 64 字节序列化结果和 `FlightLog_QuantizationClips()`；追加记录仍被拒绝。

### V-05 电池查询在状态切换后仍会在飞行窗口轮询 ADC

- **复现输入**：`tests/flight/test_runtime_recovery.py` 新用例设置 `battery_report_pending=1`，在 `FLIGHT`/`LAUNCH_GUARD` 状态调用 `BatteryReportTask`，另在 `BENCH` 与 TX 忙时调用。
- **修改前**：`HandleFlightCommand` 在受理时检查状态，`BatteryReportTask` 执行前不再检查；先受理的待处理请求可在进入飞行窗口后执行 `HAL_ADC_Start`/`PollForConversion` 并吞掉数毫秒，违反“飞行窗口不做轮询等待”的规则（见安全执行书 R5）。
- **根因与修改**：`Core/Src/main.c` 的 `BatteryReportTask` 在任何 ADC 访问前复查状态；若已进入 `LAUNCH_GUARD` 或 `FLIGHT`，清除待处理标志并发 `error\r\n` 拒绝回复，不启动 ADC。`BENCH` 允许的正常查询路径不变。
- **复测**：新用例断言飞行/保护状态 `ReadBatteryVoltage` 调用数为 0 且待处理清空；`BENCH` 调用一次并清空；TX 忙时保留 pending 且不采样。

## 5. 仍需用户提供的信息（G0）

这些信息不由代码猜测或用示例值补全。问题采用 [执行书](ai-full-flight-development-plan.md) 的编号；缺少其中一项不阻止其他不依赖它的软件工作。

| 编号 | 最少需要的数据 | 用途与影响 |
| --- | --- | --- |
| G0-1 | 靶区尺寸/允许命中区、工作距离、靶心离地高度、发射架角度与初速 | 确定包络截止、观测误差是否小于靶区、验收条件；不能直接写成固件常量 |
| G0-2 | 靶的固定/移动属性、颜色/图案与光照范围、已有正负样本和失败样本（视频或原始帧） | 判断识别与测距能否可靠，决定 P4/P5 的算法和数据集 |
| G0-3 | 摄像头型号、镜头/分辨率/帧率/曝光、实际安装位置与旋转，已知尺寸标定板或已知角度源的图像 | 内参、安装旋转、像素到视线和延迟标定的前提；没有则不能进入视觉闭环 |
| G0-4 | 质量/惯量/质心、四片舵面与舵机编号、行程、中位、方向、速度/延迟、供电能否支持动作、最大飞行时间 | P3 机构与舵效标定、配置中的 `calibrated` 参数；没有它四路方向或限幅不能确定 |
| G0-5 | 是否允许独立于主控软件的断脉冲/断电通路及其供电方案 | 决定能否关闭 HardFault、主循环挂死和掉电下“不保证停机”的风险；本仓库当前没有此类硬件 |
| G0-6 | 回收时是否只接 USB 串口，是否会接带复位的调试器/断电；是否接受自动写非易失存储 | P1 选择保持供电的 RAM 回收规程或设计非易失记录；当前 RAM 日志复位即失效 |
| G0-7 | 重复使用所需的有效样本数、命中率、允许的无效样本定义与排序方式 | 定义 G9 门槛，不能用一次命中替代 |
| G0-8（本轮补充） | 当前运行程序的唯一构建标识/烧录 HEX 摘要、同版本串口原始 `log info`/`status` 响应、原始 CSV 或 DLG2、发射前无扰动段与真实发射段 | 对照本次修复与实机版本，复核发射阈值、日志时间与 QEKF/姿态观测；没有构建对应关系不能把实飞日志用于归因 |

若板上有尚未导出的本次 RAM 记录，请先按 [操作手册](context/RUNBOOK.md#回收时读取-ram-日志) 在**不复位、不断电**的前提下导出，再提供原文件；不要为补数据复位设备或清空日志。

## 6. 已执行的检查与未执行的验证

### 已执行（2026-12-19，主机）

```powershell
python -B -m unittest discover -s tests/flight -p 'test_runtime_*.py' -v
python -B -m unittest discover -s tools/flight_viewer -p 'test_capture.py' -v
$exe = Join-Path $env:TEMP ('dart-core-'+[guid]::NewGuid()+'.exe')
gcc -std=c99 -ICore/Inc tests/flight/test_core.c Core/Src/flight_math.c Core/Src/flight_config.c Core/Src/flight_reference.c Core/Src/flight_control.c Core/Src/control_allocator.c Core/Src/flight_log.c Core/Src/flight_log_csv.c -lm -o $exe
& $exe
$stopTest = Join-Path $env:TEMP ('dart-stop-'+[guid]::NewGuid()+'.exe')
gcc -std=c99 -Itests/flight/servo_mock -ICore/Inc tests/flight/test_servo_stop.c Core/Src/servo_control.c -o $stopTest
& $stopTest
git diff --check
```

- 运行时 `test_runtime_*.py`：9 项通过（新增 `test_runtime_bit_open.py` 后从 7 项增加到 9 项）。
- 上位机 `test_capture.py`：7 项通过。
- `test_core.c`：退出码 0 通过（含新增冻结快照检查）。
- `test_servo_stop.c`：退出码 0 通过。
- `git diff --check`：无输出（仅空白/冲突标记检查，不代表语义正确）。

### 未执行及原因

- **Keil 全量构建、map、AXF/HEX**：本机未找到 UV4/armcc，不能以历史 2026-12-18 的 `0 Error(s), 39 Warning(s)` 代替；新的 `dt_s`、返回值和电池分支未经过 Arm Compiler 5 编译。需在装有 Keil MDK-ARM 5 + Arm Compiler 5 + STM32F4 DFP 的机器上执行并保存本次日志与 map。
- **烧录、上电、串口实测、舵机、示波器、拉力/气动台架、实飞、视频和命中**：本次无硬件动作授权且未连接设备，均未执行。
- **运行栈/堆峰值、1 kHz 调度可行性、PWM 实际相位与停止波形**：需要实机/示波器和 Keil map，不能用主机测试证明。
- **视觉协议与导引（P4/P5）**：缺 G0-2/G0-3 和相机数据集，且当前 `OPENMV_ENABLE=0U`；未修改协议，避免在两侧未经同版本验证前改变行为。

## 6.1 主循环与慢任务（静态核对，未测最坏时间）

- 当前主循环入口顺序（`Core/Src/main.c` 的 `while (1)`）：`IMU_Task` → `HandleFlightCommand` → `V2FlightTask`（含控制、日志、尾段）→ `BatteryReportTask` → `OpenMV_Task`（宏关闭）→ `HandlePowerButton` → `UpdateBuzzer` → `LogCsvOutputTask` → `RxRecoveryTask` → 溢出/调试输出。状态机、控制、日志都在主循环；EXTI 只记录 BMI088 序号/周期，TIM2 回调只提交 PWM 帧，USART 回调只收字节/释放 TX。控制律没有被放进中断。
- 已经确认的无界或阻塞路径：启动阶段的 `IMU_Init` 三次重试加 `HAL_Delay(10)`，以及 BMI088 初始化内部的延时；`BatteryReportTask` 在本轮修复前可在飞行状态调用 `HAL_ADC_Start`/`HAL_ADC_PollForConversion(1 ms)` 四次。本轮已把后者限制在非飞行/保护状态。`IMU_Task` 的两个 `BMI088_Read*` 是 SPI 阻塞读，超时上界未在主机验证；`IMU_Init` 仍是启动阶段阻塞，不阻塞飞行窗口但会推迟串口命令响应。
- 仅飞行后可进入的慢路径：`log begin` 对整包做 CRC，`0`/`log read` 格式化及串口输出；它们都要求冻结（约 4.5 s 后）或冻结记录，正常情况下不在输出窗口。`LogCsvOutputTask` 每行只做 `snprintf` 与一次异步发送，TX 忙则下一轮再试，不忙等。`V2LogTask` 也只在 25 ms 到达时组装一行。
- 最需要实测的两项：`V2FlightControlTask` 一轮的 QEKF/弹道/PID/查表执行时间（决定能否从当前约 5 ms 调度改成每新样本约 1 kHz），以及 SPI/EXTI 抖动、主循环最大间隔与栈峰值。未测前不能声称满足 1 kHz 要求，也不能以“主机测试通过”替代最坏时延证据。

## 7. 下一步的最小动作

1. 在具备 Keil 的机器上重跑全量构建，确认新代码无新增错误/警告并记录 RW+ZI；若超预算，再按 P1 做 RAM 取舍，禁止用降低安全阈值来换空间。
2. 按第 5 节补齐 G0 输入；在此之前，用现有主机测试锁定安全行为，不作实飞参数调整。
3. 结构上仍待处理：约 5 ms 控制调度与 1 kHz 目标、QEKF 飞行中加速度修正/坐标核对、配置 `cfg` 未进入活动控制、事件/构建/参数元数据和非易失记录。它们分别属于 P3、P3、P3/P4、P1，需要实机数据或 Keil map 后再改，不在本轮用猜测值修。
