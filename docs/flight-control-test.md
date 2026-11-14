# 飞镖调试 v2 软件与台架验证说明

本文记录当前 v2 串口操作与软件验证入口；命令、周期调试行和帧格式的权威定义见 [USART2 通信协议](usart2-protocol.md)。v1 试验版本由固定标签 `flight-debug-v1` 保存；本文不表示本次已构建、烧录或完成硬件测试。实施设计见[飞镖调试 v2 工程代码实施方案](flight-control-v2-implementation-plan.md)，硬件安全和待核实项见[风险清单](context/RISKS.md)。

## 当前默认行为

- USART2：115200、8N1、无流控，命令以 CRLF 结束。
- BMI088 启动后进行连续静止校准；校准完成进入 BENCH，并从此时开始 3 秒自动布防计时；IMU 故障进入锁存故障状态。
- 当前工作区的 `CONFIG_EXAMPLE` 不是实机标定值，但 `calibrated=1`；`status` 可能显示 `CALIBRATED`，这只表示软件校验通过，不能证明实际舵效和机构参数正确。当前还没有串口参数设置命令来写入完整标定配置。
- 计时到 3 秒时只尝试自动布防一次，复用手动 `arm` 的配置、IMU 和日志门控；当前示例配置校验通过时可能进入 WAIT_LAUNCH。提前发送 `disarm` 可取消本次上电的自动尝试；`OPENMV_ENABLE=0U`，v2 飞行控制不依赖视觉任务。
- PWM 示例配平为 1620 μs、50 Hz；四路共用 `SERVO_PWM_MAX_DEVIATION_US` 限制相对配平的最大偏移。当前宏为 200 μs，软件上下限为 1420–1820 μs。示例舵角范围由宏和每路脉宽换算系数推导，手动命令与飞行控制共用此界限。定时器同步代码已接入，实际帧相位、脉宽和提交延迟仍待示波器检查。
- 控制器约每 5 ms 更新姿态请求；四路舵机目标只在新 20 ms PWM 帧到来时发布一次，避免帧内零速率预算的重复发布覆盖有效偏转。
- 正常飞行计时约 4 秒或飞行中 `disarm` 转 FINISHED 时停止四路 PWM 脉冲，不切断供电；日志继续记录约 500 ms 后冻结，FINISHED 记录的 `p1_us`～`p4_us` 为 0 表示不再输出 PWM。停止脉冲是否会让舵机卸力须硬件确认；4 秒只是试验超时，不是落地检测。

## USART2 命令

| 命令 | 当前语义 |
| --- | --- |
| `1` | 切换主动调试信息；默认开启，关闭/开启分别回复 `DEBUG OFF`/`DEBUG ON`，与 `1 <us>` 不同 |
| `status` | 返回 v2 状态、软件故障码和配置有效性 |
| `5` | 可在自动计时结束前手动进入 WAIT_LAUNCH；完整配置、IMU、日志等条件不满足时失败；当前 `arm` 别名解析失败，见[协议](usart2-protocol.md) |
| `disarm` | 布防前取消本次自动尝试；WAIT_LAUNCH 返回 BENCH 并冻结预触发日志；飞行中进入 FINISHED 并停止四路 PWM 脉冲 |
| `0` | 冻结日志有发射记录时，逐行输出姿态与四路 PWM 的 CSV；飞行期间返回 `ERR LOG_NOT_FROZEN` |
| `battery` | 查询电池电压；FLIGHT/LAUNCH_GUARD 期间拒绝，以免阻塞关键路径 |
| `1 <us>`…`4 <us>` | BENCH 单通道台架测试；还需确认实际机构行程 |
| `6 <us>`…`9 <us>` | 旧降落预设命令不再支持 |
| `log info` | 查询日志记录数、冻结状态和量化裁剪计数 |
| `log begin` | 对冻结记录建立读取会话并返回字节长度与整包 CRC32 |
| `log read <offset> <length>` | 读取 1–128 字节 DLG2 帧；重复相同偏移可重试 |
| `log cancel` | 结束二进制或文本导出会话；文本流返回 `CSV_CANCELLED` |
| `log clear` | 仅 BENCH/FINISHED 且未导出时清除旧记录 |

TX 目前仍是单异步缓冲区，忙时响应可能丢失。主机应一次发一条命令；块响应超时后重试原 offset。日志二进制载荷是显式小端序列化的 64 字节记录流，尚未包含完整配置头和事件区。

## 串口文本导出

在发射后等待至少 4.5 秒，可先发送 `1\r\n` 并等到 `DEBUG OFF`，再发送 `log info\r\n`，确认 `frozen:1`，最后发送字节 `0\r\n`（十六进制 `30 0D 0A`）。`1` 是切换开关，若收到 `DEBUG ON` 应再发送一次并等待 `DEBUG OFF`；无回复时不可盲目重发。串口工具启用“接收保存到文件”，从 `CSV_BEGIN` 保存到 `CSV_END`；核对首尾记录数后，删除这两行再导入电子表格。断电或 `log clear` 会清除 RAM 日志；上次日志未清除时不能再次布防。

```text
CSV_BEGIN,<记录数>,<发射保护首条时间戳_us>
i,t_ms,F,R10,P10,Y10,Rref10,Pref10,Yref10,p1_us,p2_us,p3_us,p4_us,gx10,gy10,gz10,ux10,uy10,uz10,mx10,my10,mz10
...
CSV_END,<记录数>
```

`t_ms` 相对发射保护首条记录：负数是发射前缓存；`F=3/4/5/6` 分别为 WAIT_LAUNCH、LAUNCH_GUARD、FLIGHT、FINISHED。`R/P/Y` 是 IMU 估计的机体欧拉角，`Rref/Pref/Yref` 是飞行段的参考姿态，数值除以 10 得到度；非飞行段参考角记 0。这些角度不是飞行轨迹方向。`p1_us` 至 `p4_us` 是当时已提交至定时器的脉宽，属于命令记录，并非舵机位置反馈；正常转 FINISHED 后四路为 0，表示 PWM 输出已被停止，不代表 0 μs 脉冲或舵机已断电。`g*10` 为角速度的 0.1 度/秒，`u*10` 与 `m*10` 分别为请求和示例模型估计的角加速度的 0.1 弧度/秒²。飞行段约每 5 ms 一行，PWM 每 20 ms 更新一次，因此连续几行脉宽相同是正常的；CSV 行数含发射前和结束后记录。`CSV_END` 的数量与 `CSV_BEGIN` 相同才算文本流完整；需要 CRC 校验时使用下述二进制导出。

## 主机日志导出

`tools/flight_log.py` 通过 pyserial 导出并检查 DLG2 帧 CRC、会话、偏移和整包 CRC，生成 `flight_log.bin`、带单位的 `flight_log.csv` 及 `flight_log_info.json`。示例：

```powershell
python tools/flight_log.py --port COM5 --out flight-log
```

该工具需要主机安装 `pyserial`。图表/CSV 中角度和控制量来自机载模型；不能据此推断真实航迹、攻角、位置或命中率。

## 当前已执行的软件检查

- `tests/flight/test_core.c` 覆盖四元数单位/符号、示例配置校验及无效标记拒绝布防、参考更新、姿态反馈方向、四舵面分配边界、触发前日志缓存和 CSV 行格式。
- 主机核心以 GCC C99 编译运行；STM32 应用源以本机 GCC 做语法检查。它们不等于 Arm Compiler 5/Keil 全量构建。

硬件验证顺序和参数辨识方法仍以实施方案为设计要求；只有在单独获得硬件动作授权并落实机械安全后执行。当前未完成台架、示波器、供电、气动舵效或实飞验证。
