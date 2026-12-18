# USART2 通信协议（当前 v1 结束工作区）

本文是当前固件 `Core/Src/main.c`、`Core/Src/flight_log_csv.c`、`Core/Src/flight_log.c` 和 `tools/flight_log.py` 所实现的 USART2 协议说明，供串口主机/自动化软件开发使用；不代表姿态控制可用、已完成 Keil 构建或实机测试。操作安全与限制见 [风险清单](context/RISKS.md)。

## 物理层和会话

- PA2=MCU TX，PA3=MCU RX；3.3 V 逻辑，共地；115200 baud、8N1、无流控。
- 主机发送 ASCII 命令，以 `\r\n`（十六进制 `0D 0A`）结束；命令内容不包含终止符。设备文本响应和周期调试行也以 CRLF 结束；`log read` 的响应是**二进制**，不可用逐行读取。
- 接收缓冲区为 98 字节；扣除 CRLF 后命令正文最多 95 字节。接收过长、空行或前一条命令尚未处理时可能出现 `UART RX overflow\r\n`。命令逐条发送并等待回复；TX 只有一个异步发送缓冲，忙时回复可能丢失，不保证每条命令都有响应。
- 四路 PWM 上电即输出，示例配置可能在 IMU 就绪约 3 秒后自动布防；串口静音命令**不影响**舵机、布防、飞行控制或 RAM 日志采集。

## 周期调试输出与静音

上电默认允许周期调试输出。独立命令 `1\r\n` 每成功执行一次**切换**输出状态：关闭时回复 `DEBUG OFF\r\n`，打开时回复 `DEBUG ON\r\n`。切换只在回复成功进入 TX 缓冲区后生效；若无回复，不要假定切换已发生。`1 <us>\r\n` 是不同的舵机台架命令，不能混淆。静音仅抑制周期 IMU 行以及启用 OpenMV 后的主动 OpenMV 调试行，不抑制命令回复、异步电池回复、错误/溢出提示或 `0` 的 CSV 流。二进制导出会话与 CSV 导出期间均禁止切换。切换确认入队前可能已有调试行正在发送：主机须完整读完该行再等 `DEBUG OFF`。

周期 IMU 行约每 200 ms 一次（TX 忙时可能丢行），字面格式如下，字段顺序固定：

```text
ms:<u32> F:<u> I:<u> e:<u> R:<i> P:<i> Y:<i> Xdeg:<signed-decimal-1> Ydeg:<signed-decimal-1> Zdeg:<signed-decimal-1> A:<u> G:<u> C:<u> T:<u> V:<u> B:<u> S:<u> U:<u> O:<u> E:<u> key<0-or-1>\r\n
```

| 字段 | 实际来源与单位 |
| --- | --- |
| `ms` | `HAL_GetTick()`；上电后毫秒，32 位回绕 |
| `F` | v2 `FlightStateCode`：0 BOOT_INIT、1 CALIBRATING、2 BENCH、3 WAIT_LAUNCH、4 LAUNCH_GUARD、5 FLIGHT、6 FINISHED、7 FAULT |
| `I`、`e` | BMI088/IMU 状态：`I` 为 0 UNINITIALIZED、1 CALIBRATING、2 RUNNING、3 ERROR；`e` 为 `BMI088_Status` 数值，具体枚举见 `Core/Inc/bmi088.h`，不等同于 v2 飞行错误码 |
| `R/P/Y` | IMU 的 roll/pitch/yaw，**整数，单位 0.1°**；例如 `R:-12` 表示约 -1.2°，按 C 整数强制转换截断 |
| `Xdeg/Ydeg/Zdeg` | 同一 IMU roll/pitch/yaw 的带 1 位小数显示（°），依次对应滚转/俯仰/偏航；不是位置坐标、不是绝对航向，也不是设计文档旧版的负号交换映射 |
| `A`、`G` | 加速度模长 ×100（m/s²）及角速度模长 ×100（rad/s），均转为无符号整数 |
| `C/T/V/B/S` | 旧版状态变量：`C` 发射候选，`T` 旧 `FLIGHT_ASCENDING` 状态下距旧发射时刻 ms（否则 0），`V` 旧顶点事件，`B` 旧顶点蜂鸣窗口，`S` 旧舵机输出标记。**不能据此判断 v2 是否已发射/舵机是否安全**；使用 `F` 和 `status` |
| `U/O/E` | IMU 姿态更新次数 / 陀螺数据覆盖次数 / SPI 错误次数（累计值） |
| `key` | PB1 按键读取值，末尾为 `key0` 或 `key1`，不是 `key:<值>` |

可选 OpenMV 主动调试行（当前 `OPENMV_ENABLE=0`，默认不出现）：`OpenMV x:<u> y:<u> w:<u> h:<u> cx:<u> cy:<u>\r\n`（新目标）或 `OpenMV error:<u>\r\n`。这两类同样受调试开关控制；协议不保证调试行与命令响应的严格先后顺序。

## 文本命令与响应

下表每条命令和响应均以 CRLF 结束，表中省略终止符。`ok`、`error` 为小写且大小写敏感；未列命令一般回复 `error`。

| 命令正文 | 响应/用途 |
| --- | --- |
| `1` | `DEBUG OFF` 或 `DEBUG ON`，切换周期调试输出；上电默认 ON |
| `status` | `state:<F> error:<v2-error> config:CALIBRATED` 或 `config:CONFIG_UNCALIBRATED`；配置有效仅是软件数值门控，不等于实机标定 |
| `5` | `ok`/`error`；满足配置、IMU 与 RAM 日志门控时进入 WAIT_LAUNCH；当前还有约 3 秒自动布防尝试。`arm` 在当前解析器中存在已知缺陷：替换首字符后未更新长度，因此会返回 `error`，不要把它当作可用别名 |
| `disarm` | `ok`/`error`；布防前取消该次上电自动尝试，等待发射时回 BENCH；FLIGHT 时进 FINISHED 并停止四路 PWM（仍供电）；其他状态不因该命令停止 PWM |
| `battery` | 非 FLIGHT/LAUNCH_GUARD 时异步 `Battery:<整数>.<两位小数>V` 或 `Battery ADC error`；禁止期间回复 `error` |
| `1 <us>` 至 `4 <us>` | BENCH 单通道舵机脉宽命令；当前共用范围 1420～1820 μs，成功 `ok`，否则 `error`；`1` 与 `1 <us>` 必须精确区分，未经机械确认不得动作 |
| `0` | 冻结且含发射保护记录时启动 CSV 流；未冻结/空日志回复 `ERR LOG_NOT_FROZEN`，无发射记录回复 `ERR NO_FLIGHT` |
| `log info` | `OK LOG count:<u> frozen:<0-or-1> clips:<u>`；冻结后方可导出 |
| `log clear` | 仅 BENCH 或 FINISHED、非导出且已冻结时 `ok`，否则 `error`；清除 RAM 记录 |
| `log begin` | 冻结且非空时 `OK LOG <session-u32> <total-bytes-u32> <CRC32-hex8>`；否则 `ERR LOG_NOT_FROZEN` |
| `log read <offset> <length>` | 已开始二进制导出且范围有效时返回 DLG2 原始二进制帧；`length` 为 1～128 字节，越界/语法错误回复 `ERR LOG_RANGE`；同一 offset 可重试 |
| `log cancel` | 二进制导出时结束会话回复 `ok`；CSV 流中请求取消后回复 `CSV_CANCELLED`；非导出时仍回复 `ok` |

二进制导出期间除 `log read` 和 `log cancel` 之外的命令回复 `ERR EXPORT_ACTIVE`；CSV 进行中其他命令被忽略，只有 `log cancel` 可请求取消。CSV 导出期间不输出周期调试行。`status.error` 对应 v2 枚举：0 NONE、1 CONFIG、2 IMU_STALE、3 IMU_CLIPPED、4 MATH、5 ALLOCATOR、6 LOG_FULL；请勿与调试字段 `e` 混用。

## `0` 文本日志流

发射后等待日志冻结（常规路径约发射后 4.5 秒），用 `log info` 检查 `frozen:1`。当前移植控制器以 25 ms 记录一次，64 字节/条；224 条主记录（最多约 5.6 秒）和 32 条独立触发前记录合计占用 16 KiB SRAM。触发时最多保留最近 32 条发射前样本，并把它们复制进主记录区，触发后剩余 192 条可覆盖约 4.8 秒，覆盖发射起算的 4 秒运行窗口（包含约 80 ms 发射保护）及 500 ms 尾段。字段依次为状态/错误/控制阶段、三轴当前控制反馈与参考、内环误差及控制输出、陀螺仪/加速度、四片限幅舵角、四路已提交 PWM、各轴模糊 PID 当前 Kp。流格式：

```text
CSV_BEGIN,<count>,<launch_guard_first_time_us>
i,t_ms,time_us,imu_seq,dt_us,F_flags,error,roll10,vertical10,horizontal10,rollref10,verticalref10,horizontalref10,rollerr10,verticalerr10,horizontalerr10,rollout10,verticalout10,horizontalout10,gx10,gy10,gz10,ax_mg,ay_mg,az_mg,fin1_10,fin2_10,fin3_10,fin4_10,p1_us,p2_us,p3_us,p4_us,kp_roll100,kp_vertical100,kp_horizontal100,phase
<count 条数据记录>
CSV_END,<count>
```

每行以 CRLF 结尾；`i` 从 0 开始；`t_ms` 以首条 LAUNCH_GUARD 记录为零点，预触发记录可为负；`F_flags` 低 3 位为状态码，其余位依次标记 IMU valid、陀螺仪削顶、加速度削顶、采样间隙和已校准；`error` 为飞行错误码；`phase` 为移植控制器阶段。姿态目标/反馈和舵角为 ×10 整数；内环误差与控制输出为控制器内部量的 ×10 整数；角速度 ×10 得 °/s，加速度为 mg，舵角 ×10 得 °，PWM 为 μs，`kp_*100` 除以 100 得当前 Kp。PWM 是软件已提交脉宽，不是舵机位置反馈；实际 PID 参数表仍需在源码读取，日志记录每样本实际调度出的 Kp。必须检查首尾 count 相同且实际收到 count 行；CSV 无整包 CRC，异常可见 `ERR CSV_RECORD`。RAM 日志在复位或断电时丢失。

### 飞行期间的异常与日志

- F4/F5 期间 IMU 超时、陀螺仪削顶、控制计算失败或 PWM 发布被拒绝时，跳过当次控制更新，保持上一组成功发布的有界舵角；不因此进入 F7、停止 PWM 或冻结日志。恢复有效采样/计算后重新发布命令。初始化、校准和发射前的故障门控保留。
- IMU 已校准且处于飞行模式时，运行期错误会重试采样，不重新执行静止校准。首个跨越长缺测区间的样本只重建时间基准，后续有效样本恢复更新，不补做缺测积分；驱动自身错误在有效更新后清除。
- 结束时钟独立于控制成功与否：发射起算约 4 秒（包含发射保护）转 F6 并请求停止 PWM；人工 disarm 可提前结束。F6 再记录约 500 ms。PWM 停止失败也保留此日志尾段，错误码置为 5。
- error 在飞行期间保留最近一次非零异常，直到下一次成功布防初始化，不因下一条有效数据自动归零。它是异常历史提示；F4/F5 中非零 error 不等于控制程序已停止。
- 发射后的日志时间戳按发射时 IMU 时间加主循环经过时间生成，缺测期间仍前进。没有可用或新的正常 IMU 样本时，沿用可读缓存（无缓存则数值置零），清除 F_flags 的 IMU valid 位、设置采样间隙位、令 dt_us=0；此类行不代表新的传感器测量。飞行中舵角保留最后有效命令，失败/缺测行的控制输出记零。
- 滚转角直接使用 QEKF 的连续角度输出，不再重复执行弧度转度。内环误差和控制输出字段除以 10 后仍为控制器内部量，不能统一当作姿态角。
- 日志记录周期和 16 KiB 数组预算不变；记录满、正常尾段结束或断电/复位仍会停止记录。CPU 停机、HardFault 或断电不属于可由主循环恢复的采样错误。

## DLG2 二进制日志

推荐现成主机脚本 `python tools/flight_log.py --port COM5 --out flight-log`（先安装 `pyserial`，并独占串口）。`log begin` 返回的总字节数为 64 × 记录数。每次 `log read` 返回**无文本前缀**的 `20 字节头 + N 字节载荷 + 4 字节 CRC32`：头按小端顺序为 magic `DLG2`(4)、version=2(u8)、kind=1(u8)、header_len=20(u16)、session(u32)、offset(u32)、payload_len(u16)、reserved=0(u16)；末尾 CRC32 覆盖头和载荷。整包 CRC32 来自 `log begin`，对拼接后的全部记录字节校验。完整记录格式和 CSV 转换见 [主机脚本](../tools/flight_log.py) 与 [记录声明](../Core/Inc/flight_log.h)；当前二进制流只包含新的 64 字节移植控制器记录，没有完整配置头/事件区，版本 1 的旧记录布局不兼容。

## 自动化软件建议流程

1. 打开串口并逐行读取；识别可能已在途的 `ms:` 调试行。发送 `1\r\n` 后等待 `DEBUG OFF` 或 `DEBUG ON`；若收到 ON，再发送一次并等待 OFF；未收到确认时不要盲目重复切换（可能是 TX 忙/响应丢失），先重新同步状态。切换命令不是幂等的。
2. 发送 `log info\r\n`，等待 `frozen:1` 和 `count>0`；如果要导出可读文本，发送 `0\r\n`，只把 `CSV_BEGIN` 到 `CSV_END` 的数据当作日志，核对条数；如果要 CRC 校验，改用 `log begin/read/cancel` 或主机脚本，不要与 `0` 同时使用。
3. 完成导出后再考虑 `log clear\r\n`；日志仍在 RAM，必须先保存再断电。重复发送 `1\r\n` 可恢复调试输出，但应等待 `DEBUG ON` 确认。

主机应按响应前缀分类，避免把 `ms:` 行、`UART RX overflow`、`Battery:` 及 `CSV_BEGIN` 混为一种响应；现有 TX 无队列，若切换确认丢失，无法仅靠再次发送翻转命令可靠推断当前状态，必要时人工/复位恢复默认 ON 后重新同步。
