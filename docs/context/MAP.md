# 项目映射

本文件描述“修改目标、配置源和运行对象”之间的必要关系。功能参数和用户操作的权威说明见 [../../README.md](../../README.md)。

## 目录与职责

| 路径 | 职责 | 备注 |
| --- | --- | --- |
| `Core/Inc/` | 应用与生成模块头文件 | CubeMX 生成文件与手工模块并存 |
| `Core/Src/` | 主程序、应用模块和外设初始化 | 自定义生成代码优先位于 `USER CODE` 区域 |
| `Drivers/CMSIS/` | CMSIS 与 STM32 设备支持 | 第三方/厂商代码，不默认读取或修改 |
| `Drivers/STM32F4xx_HAL_Driver/` | STM32F4 HAL 驱动 | 第三方/厂商代码，不默认读取或修改 |
| `MDK-ARM/` | Keil 工程、启动文件和本地构建目录 | `MDK-ARM/Dart_v1/` 为被忽略的构建产物目录 |
| `docs/context/` | AI 接续和专题上下文 | 按 [../../PROJECT_INDEX.md](../../PROJECT_INDEX.md) 条件读取 |

## 配置与生成关系

| 配置或入口 | 影响对象 | 修改时的最小核对范围 |
| --- | --- | --- |
| `Dart_v1.ioc` | 时钟、引脚、ADC、SPI、定时器、UART 等 CubeMX 配置 | 对应 `Core/Src` 初始化文件及 Keil 工程文件 |
| `MDK-ARM/Dart_v1.uvprojx` | 编译目标、源文件组、宏、包含路径和输出 | 新增/删除源文件及 HAL 模块时核对 |
| `Core/Src/tim.c` 与 `Dart_v1.ioc` | TIM2/TIM3 舵机 PWM、TIM2 TRGO 与 TIM3 ITR1 同步 | 定时器同步和 50 Hz 波形修改时两处核对 |
| `Core/Src/main.c` | 初始化顺序、主循环和使用者交互 | 相关外设句柄、回调和 README 行为说明 |
| `.gitignore` | 构建产物、日志和用户态文件边界 | 新工具产生文件时核对是否应跟踪 |

## 主要模块关系

```text
main.c
├─ adc.c                    电池采样外设
├─ tim.c                    四路舵机与蜂鸣器 PWM；TIM2 同步 TIM3
├─ servo_control.c          双缓冲、整帧 CCR 提交与已应用脉宽
├─ usart.c
│  ├─ USART2               用户控制与调试输出
│  └─ USART6               OpenMV 通信
├─ openmv_task.c            视觉握手与目标帧解析
├─ spi.c -> bmi088.c        BMI088 总线与驱动
├─ imu_task.c -> attitude.c 实际 dt、静止校准与姿态传播
├─ flight_math.c            纯 C 四元数/向量数学
├─ flight_reference.c       名义弹道姿态和参考整形（当前仅为流程框架）
├─ flight_control.c         三轴姿态/角速度串级控制（当前算法不可用）
├─ control_allocator.c      四变量有界加权最小二乘
├─ flight_log.c             RAM 预触发、冻结和 64 字节记录序列化
└─ flight_log_csv.c         冻结记录的姿态与四路 PWM 文本格式化

主循环 `V2FlightTask` 串接状态机、参考、控制、分配、PWM 和日志；该链路是当前流程参考，不代表姿态控制可用。当前示例配置标记为已标定但参数未实测，可能通过软件布防门控。主机日志工具位于 `tools/flight_log.py`，串口文本导出由 `0` 命令触发。当前没有机头方向向量 `face_dir_nav`、QEKF、视觉目标闭环或实际速度方向估计。
```

## 版本与工具映射

| 对象 | 当前已知值 | 证据范围 |
| --- | --- | --- |
| MCU | STM32F411RET6 | `Dart_v1.ioc` 与 Keil 目标配置 |
| CubeMX | 6.17.0 | `Dart_v1.ioc` |
| Keil 工程 | `MDK-ARM/Dart_v1.uvprojx` | 仓库文件 |
| 编译器 | Arm Compiler 5；最近记录为 V5.06 update 6 | 已执行构建日志；未来构建需重新确认 |
| 主分支 | `main` | 当前 Git 状态 |
| 远程仓库 | `https://github.com/Ayu00078/Dart_v1.git` | 当前 Git `origin` 配置 |

## 部署与运行对象

- 目标运行对象：STM32F411RET6 配套飞镖控制硬件。
- 下载接口：README 记录为 ST-Link/SWD。
- 具体 ST-Link 型号、烧录速度、复位模式和量产流程：待核实。
- OpenMV 端代码或固件不在当前仓库中，其仓库和版本：待核实。
- PCB 原理图、BOM 和机构模型未在当前根目录文档中定位到，其存放位置：待核实。

## 核验记录

- 2026-10-17：映射范围限于项目根目录、已有 README 和已确认工程入口；未遍历厂商驱动或构建产物。

## 开源控制移植映射

- `Core/Src/bit_open_control.c`：本机适配入口，负责 IMU 样本、QEKF 快照、阶段状态和舵面输出。
- `Core/Src/bit_open/`：开源算法及兼容头；`wing.c` 保留完整 20,001 项平方根查表。
- `Core/Inc/bit_open_control.h`：适配接口；`MDK-ARM/Dart_v1.uvprojx` 已列入新增源文件和 include path。
