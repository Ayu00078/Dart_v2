# 北理工开源控制方案移植计划（第一阶段）

> 状态：方案，未修改固件。依据：2026-11-14 本地工作区。历史 [v2 完整闭环设计](flight-control-v2-implementation-plan.md) 不代表当前控制可用；未完成机构安全验证前不可用于带危险载荷试飞。

## 1. 已确定边界

- 保留现有开关机、布防和发射检测（以“发射已确认”为起点）、BMI088 底层读取与校准、日志及导出、四路 PWM 帧驱动/限幅/停脉冲接口。不移植 Linux 线程/设备驱动、视觉识别、目标制导或开源发射检测。
- 替换当前不可用的姿态控制路径：移植开源 INS/QEKF（包含发射时历史回滚）、弹道轴水平/垂直角与角速度求解、初始目标、前两个阶段的 PID/模糊 PID、弹道平面到 IMU 偏航/俯仰反解、整张平方根翼面查表和四翼混控。不能让旧的 `flight_reference`/`flight_control`/`control_allocator` 飞行路径和新链路同时发布 PWM。
- 第二阶段垂直环按**开源代码原样**移植，不擅自改增益；水平/滚转一直保持初始目标，第二阶段直到 4 s 结束，不进入视觉/目标制导。

## 2. IMU 到 PWM 的来源及适配

| 链路 | 开源依据与迁移动作 |
| --- | --- |
| 原始 IMU → INS/QEKF | 保留本机 `Core/Src/bmi088.c` 与 `Core/Src/imu_task.c` 的采样/零偏/时间戳；移植 [INS](../../opensource/北理工开源/dart_-application/application/func/ins.c) 及 QEKF 纯数学依赖。匹配开源安装变换、单位和轴序，不把现有姿态 `q_nb` 冒充 QEKF，避免重复去偏。 |
| 回滚并捕获初始目标 | 参照 [开源 task_imu](../../opensource/北理工开源/dart_-application/application/app/task_imu.c)：每 0.5 s 保存一次 QEKF 快照、两槽；在本机发射确认沿一次性回滚最旧有效快照，保留开源现时零偏/滤波处理，然后更新弹道轴，再按 [control.c](../../opensource/北理工开源/dart_-application/application/func/control.c) 捕获水平/垂直初始角及滚转最近 360° 倍数目标。无有效快照时记录故障、停止四路 PWM，不用受冲击姿态继续控制。 |
| 弹道轴与反解 | 移植 [alg_ballistic_solution.c](../../opensource/北理工开源/dart_-application/application/alg/alg_ballistic_solution.c) 的 yaw(Z)→pitch(X)→roll(Y) 姿态旋转、机体 +Y 轴导航系指向、连续水平角、垂直角与其角速度、`Alg_BallisticDir_InversePlaneOmegaToImuYawPitch`。核实开源机体轴/方向与本机安装是否一致，不直接套用旧控制器坐标约定。 |
| 控制器 | [task_control.c](../../opensource/北理工开源/dart_-application/application/app/task_control.c) + [alg_pid.c](../../opensource/北理工开源/dart_-application/application/alg/alg_pid.c)：移植前两阶段实际控制调用、PID/模糊 PID 参数、滤波、清理和限幅；开源 `DART_ID_CONTROL` 具体参数组待核实实物。 |
| 四翼角 → PWM | [wing.c](../../opensource/北理工开源/dart_-application/application/func/wing.c)：pitch、roll 先取反，各轴 `alpha` 限 ±10，完整平方根查表得到 `p,y,r`，混控为 `[p+y+r, p−y+r, −p+y+r, −p−y+r]`；每翼再限 ±45°。只在末端适配为本机舵翼角，使用 `ServoControl_Publish` 转四路脉宽并按原 TIM2/TIM3 帧输出；避免开源 `dirs` 与本机 `servo_direction` 双重反转。 |

## 3. 阶段状态机与输出

计时原点：本机 `v2_launch_tick`（发射已确认），同一控制循环**先判断 4 s 结束**，再判断新阶段/计算控制。

| 区间/事件 | 行为 |
| --- | --- |
| `t≤100 ms` 且未失重 | 使用开源 `control_clear()` 清环路，翼面零偏转（中位 PWM，非停止 PWM）。取消原 80 ms 起控等待，否则失重提前触发无法立即执行。 |
| `t>100 ms` **或**已失重 → 阶段 1 | 垂直初始角 − 当前 `face_vertical_angle` 经 `pid_first_half_stage_1_vertical_angle` → 垂直目标角速度 → `fuzzy_pid_get_target_omega_vertical_angle`；水平初始角 − 当前 `face_horizontal_angle_cont` 经 `pid_first_half_horizontal_angle` → `fuzzy_pid_omega_horizontal_angle`；初始滚转目标 − 当前 `ins.roll_consequent` 经 `pid_first_half_roll` → `fuzzy_pid_omega_roll`。三个输出经平面反解和 wing 混控到四舵机。失重阈值按开源发射状态下未滤波加速度模值 `<2.0 m/s²`（平方比较），先检查有效、量纲和裁剪。 |
| `t>500 ms` 且已进入阶段 1 → 阶段 2 | 水平和滚转保持原目标及原角度外环+模糊内环。垂直角度环/对应模糊环清空，垂直目标角速度设零，反馈 `ballistic_dir.omega_face_vertical` 给 `pid_first_half_omega_vertical_angle`，原样保留 `Kp=0, Ki=0, Kd=0.001` 及 PID 实现。其输出主要响应角速度误差的变化，**不等同于已验证的持续角速度比例阻尼**。无视觉目标也一直运行该阶段。 |
| `t≥4000 ms` | 进入 FINISHED，停止四路 PWM；后续不执行姿态 QEKF/弹道轴解算或舵机控制/发布。保留开关机、日志 500 ms 尾段/冻结/导出；停脉冲并非舵机断电或卸力。 |

控制更新目标为**约 1 ms，每个新 IMU 样本只处理一次**；开源 PID 固定 `dt=0.001 s`。实测达不到周期时先停止启用闭环，不按旧 5 ms 调度继续用开源参数。舵机 PWM 保持现有定时器帧频，不把 1 kHz 计算频率误当作 PWM 频率。

## 4. 实施和安全门槛

1. 拆出本机原始 IMU 样本适配、QEKF/快照、弹道方向、阶段控制、翼面混控模块；以 HAL/Arm Compiler 5 兼容代码接入，新增源文件列入 `MDK-ARM/Dart_v1.uvprojx`。逐轴验证 IMU 正负、机体 +Y、连续角、滚转 360° 目标、平面反解和翼面索引。
2. 在 `Core/Src/main.c` 复用当前发射检测事件、开关机和日志接口，仅替换飞行控制路径。验证严格 `>100 ms`、`>500 ms`、`≥4000 ms` 边界、提前失重、一次性锁目标、故障停脉冲、无目标长期留阶段 2。
3. 开源 `WING_DECODE_SCALE=20001`、`ALPHA_RADIATION=0.001`、`ALPHA_MAX=10`；**完整移植 20,001 项 float 平方根查表**，约 80,004 B，不换逐点 `sqrt`。若使用 Flash 保存无损等价表，必须验证逐项值/索引/初始化耗时及 Flash 预算；不做未验证的低精度改写。索引越界、非有限值、翼角/脉宽非法应拒绝并安全停止。
4. 统一正常结束、飞行中 disarm、回滚失败、IMU 超时/裁剪、控制计算或 PWM 发布错误的停止路径。当前 `V2EnterFault()` 只设 FAULT 和冻结日志，**本身不会停止 PWM**；移植实施时必须修补。保留实际四通道停脉冲及错误原因日志，不静默回退到旧控制算法。

## 5. 日志/内存与验收

- 飞行日志从原来的约 **5 ms/条降低到约 10 ms/条**（一半密度），不降低 1 ms 控制频率。记录发射/回滚、失重及阶段切换、4 s 停止和故障，保留真实 IMU/实际 PWM。旧 `omega_sp`/`nu_request` 等模型字段不得直接伪称新控制量；修改字段定义需同步日志导出、协议和 CSV 解析。
- 当前 `FlightLogRecord` 64 B：`FLIGHT_LOG_CAPACITY=1024` 占 65,536 B，`FLIGHT_LOG_PRETRIGGER=100` 占 6,400 B，查表占 80,004 B，总计 **151,940 B**，超过工程配置的 128 KiB SRAM。仅 4 s 按 10 ms/条约 400 条，加 100 条预触发和 500 ms 尾段约 50 条，日志加表仍约 **115,204 B**，还不含 QEKF/快照、其他全局和现有 4 KiB 栈。根据 Keil map 实际空间缩短日志条数、预触发或尾段长度，优先保留事件；保持 10 ms 采样密度，明确记录缺口，**不能删除日志功能或默默取消完整翼面表**。
- 主机测试先覆盖 QEKF 回滚/快照无效、时序边界、失重、PID/表索引/四翼混控、故障停 PWM 和日志缩容/导出；再 Keil 全量构建并检查 map、栈/Flash/最坏 1 ms 预算。然后在无危险载荷台架核对四路舵翼物理编号、中位、正反、行程、PWM 停止波形。软件编译通过不等于实机闭环可用，当前示例舵机参数也不算标定。
- 实施前待核实：开源镖号参数组、IMU 安装与开源轴定义、QEKF 运算与历史快照空间、舵机物理对应与舵效方向、RAM/Flash 实际余量。无法确认时标注“待核实”，不以开源板配置或旧控制器示例数值补全。

本文只交付实施方案；尚未编译、烧录或硬件验收。第一阶段功能确认后再另行规划目标制导。
