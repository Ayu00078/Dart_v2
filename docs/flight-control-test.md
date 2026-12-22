# Dart_v2 软件验证说明

本文只记录当前重构工程的软件检查和验证边界。构建操作见[操作手册](context/RUNBOOK.md)，串口命令与数据格式见[USART2 协议](usart2-protocol.md)，硬件风险见[风险清单](context/RISKS.md)。

## 当前默认行为

- `FlightConfig_LoadExample` 设置 `calibrated=0`。配置校验不通过时不启动四路舵机 PWM，台架脉宽命令、手动布防和自动布防都被门控拒绝。
- 用户已确认四路机械中位与转向，见 [D-007](context/DECISIONS.md#d-007)。软件边界为 1420–1820 μs，机械安全行程仍待核实。
- 从镖头往镖尾看，LU=PA1/TIM2_CH2、RU=PA0/TIM2_CH1、LD=PA6/TIM3_CH1、RD=PA7/TIM3_CH2。位置枚举和 DLG2/CSV 槽位顺序为 RU、LU、LD、RD。
- 控制器调用路径为 `App/flight_runtime.c` → `Algorithm/bit_open_control.c`。默认禁用 OpenMV 运行任务。
- 正常结束、过载或截止会请求停止 PWM，并保留尾段日志；HAL 停止结果不证明引脚已经停波或机械卸力。

## 2026-12-22 主机检查

| 检查对象 | 结果与范围 |
| --- | --- |
| `test_runtime_integration.py` | 5 项通过。模拟串口检查三轴正、零、负读数和单位；默认配置拒绝四个合法位置名的中位命令，未启动 PWM |
| `test_runtime_recovery.py` | 4 项通过。包括遥测读取的三轴顺序、单位、符号与读数刷新 |
| `test_core.c`、`test_servo_stop.c` | GCC C99 编译并运行通过。覆盖配置校验、日志与模拟 HAL 停止路径 |

上述测试使用模拟数据和外设，未验证实际飞行控制器或混控输出。本次未进行 Keil 全量构建、烧录或板级测试。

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

旧日志的数字舵机列兼容关系由 `tools/flight_viewer/flight_data.py` 固定为 1=RU、2=LU、3=LD、4=RD；新固件导出使用位置名表头。新测试验证软件链路的槽位语义，物理 PA 引脚电气行为还须核对 `Dart_v2.ioc`、生成 TIM 配置并在板上测量。

## 仍待核实

- 当前工作区的 Keil 构建结果以及四路引脚的实际 PWM 波形。
- 机械行程、角度换算斜率、舵机速度与延迟、供电能力及停止后的保持状态。
- IMU 动态精度、控制时序及姿态控制实机可用性。
- 当前板卡上的固件版本是否对应工作区源码。

主机测试和编译成功都不能代替机构台架、示波器检查或实飞验收。当前控制器未有足够硬件证据支持实飞。
