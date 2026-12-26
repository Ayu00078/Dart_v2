# 操作手册

本文件集中记录工程构建和验证方法。说明中的操作步骤本身不构成烧录或硬件动作授权。

## 1. 构建前检查

1. 确认工程根目录包含 `Dart_v2.ioc`、`App/`、`Service/`、`Module/`、`Algorithm/` 和 `MDK-ARM/Dart_v2.uvprojx`。
2. 查看 `git status --short`，保留已有工作区修改。
3. 确认 Keil MDK-ARM 5、Arm Compiler 5 和工程要求的 STM32F4 DFP 已安装。
4. 构建配置应与 [`MDK-ARM/Dart_v2.uvprojx`](../../MDK-ARM/Dart_v2.uvprojx) 一致。

## 2. Keil 全量构建

在 µVision 打开 `MDK-ARM/Dart_v2.uvprojx`，选择 `Dart_v2` target，执行 **Rebuild**。核对日志中的编译器版本、链接、FromELF/HEX 生成、错误和警告；检查本次生成的 `.axf`、`.hex` 及 map 的时间戳和大小。错误数必须为 0；警告需逐条判断与本次改动是否相关。

命令行模板（须以本机已安装的 UV4 路径替换占位符）：

```powershell
& '<UV4.exe路径>' -r '.\MDK-ARM\Dart_v2.uvprojx' -j0 -o '.\MDK-ARM\keil-build.log'
```

等待 UV4 进程退出后再检查完整构建日志。旧工程 `Dart_v1` 的 AXF/HEX 或历史构建记录不能作为本工程的当前构建证据。

## 3. 主机软件测试

在仓库根目录运行：

```powershell
python -B -m unittest discover -s tests/flight -p 'test_runtime_*.py' -v
python -B -m unittest discover -s tools/flight_viewer -p 'test_capture.py' -v
```

截至 2026-12-26（F3 初始舵机姿态与阶段切换参数后），`test_runtime_*.py` 为 **16 项**：此前 15 项（原控制器/运行时/日志/恢复 11 项 + `test_runtime_qekf.py` 的 QEKF 与真实 `IMU_Task` 两场景 + `test_runtime_low_voltage.py` 的低压状态机和 `DartApp_RunOnce` 集成）+ `test_runtime_f3_preset.py`（真实舵机控制器的整帧脉宽入口、钳位与停输出保护）。这些是主机测试，不烧录、不操作硬件；QEKF、低电压保护、F3 初始姿态与阶段时间调参均尚无板级数据，风险见 [R-003](RISKS.md)、[R-014](RISKS.md)、[R-015](RISKS.md)、[R-016](RISKS.md)。低电压测试需 `tests/flight/low_voltage_mock_hal.h`，由测试脚本自动 `-include`，无需手工配置。

核心 C 测试：

```powershell
$exe = Join-Path $env:TEMP ('dart-core-' + [guid]::NewGuid() + '.exe')
gcc -std=c99 -ICore/Inc -IApp -IService -IModule -IAlgorithm `
  tests/flight/test_core.c Algorithm/flight_math.c App/flight_config.c `
  Service/flight_log.c Service/flight_log_csv.c -lm -o $exe
if ($LASTEXITCODE -ne 0) { throw '核心测试编译失败' }
& $exe
if ($LASTEXITCODE -ne 0) { throw '核心测试失败' }
```

舵机停止路径测试：

```powershell
$exe = Join-Path $env:TEMP ('dart-servo-' + [guid]::NewGuid() + '.exe')
gcc -std=c99 -Itests/flight/servo_mock -ICore/Inc -IApp -IService `
  -IModule -IAlgorithm tests/flight/test_servo_stop.c `
  Module/servo_control.c Algorithm/flight_math.c -o $exe
if ($LASTEXITCODE -ne 0) { throw '舵机测试编译失败' }
& $exe
if ($LASTEXITCODE -ne 0) { throw '舵机停止测试失败' }
```

这些测试验证软件逻辑和模拟 HAL 路径，不验证实际引脚波形、机械位置、供电或飞行性能。

## 4. USART2 检查与日志回收

串口格式、命令和位置命名以[USART2 协议](../usart2-protocol.md)为准。硬件检查前需确认机构隔离、无危险载荷、供电/限流及物理断电措施；当前默认配置已标记有效并会启动 PWM，因此连接舵机时必须按存在输出处理。

基础查询使用 USART2 PA2/PA3、115200、8N1、无流控和 CRLF。先发送 `status`，确认配置和停止状态。BENCH 单路语法为 `LU <us>`、`RU <us>`、`LD <us>`、`RD <us>`，只在机械安全且参数已确认时使用；默认配置有效时会接受合法命令。

读取 RAM 日志前不要复位、重新下载或发送 `log clear`。发送 `log info` 检查冻结状态和记录数，再用 `0` 读取 CSV 或通过 DLG2 `log begin/read/cancel` 读取有 CRC 的数据。核对 CSV BEGIN/END 计数及记录行数；RAM 日志在掉电/复位后丢失。详细格式见协议文档。

## 5. CubeMX 配置修改

在 `Dart_v2.ioc` 中修改外设配置后，应核对相关 `Core/Src` 生成文件及 `MDK-ARM/Dart_v2.uvprojx` 的文件/宏/包含路径，检查自定义逻辑是否仍位于 USER CODE 区域或独立模块。重新生成后运行全量构建和对应的软件检查；引脚或硬件行为变化还需另行核验波形和板级动作。

## 6. 交付前检查

1. 重读本次修改的区域和直接关联文档。
2. 运行 `git diff --check`。
3. 检查新增或变更的仓库内相对链接和 Keil 源文件路径。
4. 分别报告编译、主机软件测试、硬件验证、用户验收和发布状态；不得用历史结果替代本次证据。

提交、推送、烧录和发布操作需对应任务明确授权；本手册不构成执行授权。
