# USART2 通信协议

本文记录 `Dart_v2` 当前固件与主机之间的文本命令、调试输出和日志格式。实现入口为 `App/flight_command.c`、`Service/console.c`、`Service/telemetry.c` 和 `Service/log_export.c`。默认配置按用户确认标记为已标定并通过软件门控；该状态不代表舵机动作或飞行控制已通过硬件验收。风险及验证缺口见[风险清单](context/RISKS.md)。

## 物理层与行协议

- PA2 为 USART2 TX，PA3 为 RX；115200 baud、8N1、无流控、3.3 V 逻辑。
- 文本命令为 ASCII，以 CRLF (`0D 0A`) 结束。文本回应和周期调试行也使用 CRLF。`log read` 返回原始二进制帧，不得按文本行解析。
- 命令正文最多 95 字节。接收错误会丢弃当前损坏行直到 CRLF；重新挂接接收失败时主循环至少间隔 10 ms 重试。
- TX 使用一个异步缓冲区，没有消息队列；缓冲区忙时回应可能丢失。主机应逐条发送并等待响应，不要在无确认时盲目重发非幂等命令。
- 默认配置有效时启动四路舵机 PWM，允许 BENCH 动作和布防；无效配置仍拒绝这些操作。

## 周期调试输出

上电默认输出开启。独立命令 `1` 切换输出，设备成功把确认排入 TX 后才改变状态，回复为 `DEBUG OFF` 或 `DEBUG ON`。该开关只控制周期 IMU 行和启用 OpenMV 后的主动调试行，不控制命令回应或日志。

IMU 行约每 200 ms 一次，固定格式：

```text
ms:<u32> F:<u> I:<u> e:<u> R:<i> P:<i> Y:<i> Xdeg:<signed-decimal-1> Ydeg:<signed-decimal-1> Zdeg:<signed-decimal-1> A:<u> G:<u> C:<u> T:<u> V:<u> B:<u> S:<u> U:<u> O:<u> E:<u> key<0-or-1>\r\n
```

`F` 为飞行状态码（0 启动、1 校准、2 BENCH、3 等待发射、4 发射保护、5 飞行、6 结束、7 故障）；`I/e` 是 IMU 状态与 BMI088 错误码。`R/P/Y` 是 roll/pitch/yaw 的 0.1°整数；`Xdeg/Ydeg/Zdeg` 是同一顺序的 0.1°显示值。`A/G` 是加速度/角速度模长乘 100。`S` 表示 PWM 正在启动或停止失败状态，不证明引脚波形。`U/O/E` 是姿态更新、陀螺覆盖和 SPI 错误累计数；末尾 `key0/1` 是 PB1 电平。`C/T/V/B` 保留为兼容字段。

同一行中，`R/10 = Xdeg`（横滚）、`P/10 = Ydeg`（俯仰）、`Y/10 = Zdeg`（偏航）。例如 `P:375 Y:-95` 分别表示俯仰 `37.5°`、偏航 `-9.5°`。短字段 `Y` 与长字段 `Ydeg` 表示不同的轴。当前装配的读数正方向见 [D-007](context/DECISIONS.md#d-007)。

当前 `OPENMV_ENABLE=0U`，默认不会出现 OpenMV 数据行。

## 文本命令

下表命令与回应正文均省略结尾 CRLF。`ok`/`error` 大小写敏感。

| 命令 | 语义 |
| --- | --- |
| `1` | 切换周期调试输出，回复 `DEBUG OFF` 或 `DEBUG ON` |
| `status` | 返回 `state:<F> error:<code> config:<state> stop:<state>`。配置为 `CALIBRATED` 或 `CONFIG_UNCALIBRATED`；stop 为 `NA`、`PENDING`、`OK` 或 `FAILED`，只反映固件/HAL 状态 |
| `5` | 请求布防；必须通过配置、IMU、PWM 和日志门控。当前默认配置有效，但 IMU 或其他门控失败时仍会拒绝 |
| `disarm` | 取消本次自动尝试；等待发射时回 BENCH；发射保护或飞行中进入结束流程并请求停 PWM |
| `battery` | 允许的状态下异步读取电池电压，回应形如 `Battery:7.40V` 或 `Battery ADC error`；飞行/发射保护状态拒绝 |
| `LU <us>` | 设置左上单路 BENCH 脉宽 |
| `RU <us>` | 设置右上单路 BENCH 脉宽 |
| `LD <us>` | 设置左下单路 BENCH 脉宽 |
| `RD <us>` | 设置右下单路 BENCH 脉宽 |
| `0` | 对含发射起点的冻结日志启动 CSV 流 |
| `log info` | 返回记录数、冻结标记和量化裁剪数 |
| `log begin` | 启动冻结日志二进制会话并返回会话号、字节数和 CRC32 |
| `log read <offset> <length>` | 读取 1–128 字节二进制载荷；重复 offset 可重试 |
| `log cancel` | 取消二进制/CSV 导出 |
| `log clear` | BENCH/FINISHED 且日志冻结、未导出时清空记录 |

台架位置从镖头朝镖尾观察，引脚及定时器通道见[舵机位置](../README.md#舵机位置)。`<us>` 为四位十进制微秒值，各路软件范围 = 本路独立中点 ± 四路共用幅度（`SERVO_PWM_<位置>_CENTER_US` ± `SERVO_PWM_MAX_DEVIATION_US`，默认即 1380–1860 μs，见 [D-013](context/DECISIONS.md#d-013)），并受该路配置角度限制；当前默认配置有效，合法 BENCH 命令可输出。旧 `1 <us>` 至 `4 <us>` 数字通道语法被拒绝。

非飞行阶段低电压巡检（[D-011](context/DECISIONS.md#d-011)）是后台保护行为：它不新增命令、回复、`status` 字段、`version` 命令或日志/CSV/DLG2 字段，也不改变 `battery` 命令及既有命令行为。低电压触发时只拉高 PB0、发单声/四声提示并保持 PB0，主循环和上述串口功能继续；不能通过串口字段判断是否已锁存断电，需观察 PB0/蜂鸣或外部电源状态。仍应遵守 [R-003](context/RISKS.md) 与 [R-015](context/RISKS.md) 的硬件验证边界。

## CSV 文本日志

日志冻结后发送 `0`。成功输出 `CSV_BEGIN,<count>,<launch_guard_time_us>`、列名、`count` 条记录和 `CSV_END,<count>`。当前固件列名固定如下：

```text
i,t_ms,time_us,imu_seq,dt_us,F_flags,error,roll10,vertical10,horizontal10,rollref10,verticalref10,horizontalref10,rollerr10,verticalerr10,horizontalerr10,rollout10,verticalout10,horizontalout10,gx10,gy10,gz10,ax_mg,ay_mg,az_mg,fin_RU_10,fin_LU_10,fin_LD_10,fin_RD_10,p_RU_us,p_LU_us,p_LD_us,p_RD_us,kp_roll100,kp_vertical100,kp_horizontal100,phase
```

舵机列槽位遵循 RU、LU、LD、RD，与固件枚举和 DLG2 固定布局一致。观察位置的空间排列不决定字段顺序。主机接收历史表头 `fin1_10...fin4_10,p1_us...p4_us` 时按 1=RU、2=LU、3=LD、4=RD 映射为位置名；原始 CSV 内容仍原样保存。

**旧日志注意**：采用修正前映射的固件将 RU 和 LD 两个逻辑槽位写到了相反的物理通道。日志没有固件标识，查看器不会自动互换这两列；分析实际翼面前需核对当时的固件和接线。

`verticalerr10` 记录 Pitch 角度偏差，`verticalout10` 记录 Pitch 控制输出。`phase=2` 时已关闭 Pitch 角度环，前者非零不代表后者必须非零，见[阶段约定](context/DECISIONS.md#d-008)。

`t_ms` 以首条 F4/LAUNCH_GUARD 为零点，触发前数据可为负；`F_flags` 低 3 位为状态码，其余位表示 IMU 有效、陀螺削顶、加速度削顶、采样间隙和已校准。角度/舵角及内部控制量按字段倍率记录，PWM 单位为微秒。PWM 是软件已提交脉宽，不是位置反馈。主机应核对 BEGIN/END 数量和实际记录数；CSV 没有整包 CRC，需完整性校验时使用 DLG2。

## DLG2 二进制日志

`log begin` 返回总字节数 `64 × count`。每个 `log read` 响应是 20 字节头、1–128 字节载荷和 4 字节 CRC32；头为小端，字段是 `DLG2` magic、version=2、kind=1、header_len=20、session、offset、payload_len 和 reserved。帧 CRC 覆盖头与载荷，整包 CRC 由 `log begin` 提供。冻结日志和协议细节的主机读取实现见 [`tools/flight_log.py`](../tools/flight_log.py)。二进制槽位仍为 RU、LU、LD、RD。

完整日志配置头和事件区目前未导出。RAM 日志在复位或掉电后丢失。相关操作步骤见[操作手册](context/RUNBOOK.md)，软件与硬件证据边界见[软件验证说明](flight-control-test.md)。
