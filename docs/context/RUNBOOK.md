# 操作手册

本文件是构建、烧录、串口验证和 Git 同步方法的权威来源。命令仅为操作说明，**不构成执行授权**；执行前必须确认当前任务允许相应动作。

## 1. 通用前置检查

1. 确认仓库根目录包含 `Dart_v1.ioc`、`Core/` 和 `MDK-ARM/Dart_v1.uvprojx`。
2. 读取适用的 [../../AGENTS.md](../../AGENTS.md)，再按任务选择本文件对应章节。
3. 检查 `git status --short --branch`，识别并保护已有未提交改动。
4. 只读取和操作当前任务直接相关的文件、目标和设备。

## 2. Keil 全量构建

### 前置条件

- 已安装 Keil MDK-ARM 5、Arm Compiler 5 和 STM32F4 Device Family Pack。
- Keil 工程中的源文件与当前工作区一致。

### IDE 操作

1. 打开 `MDK-ARM/Dart_v1.uvprojx`。
2. 选择目标 `Dart_v1`。
3. 执行 **Rebuild**，不要只依据旧产物判断成功。
4. 在当前构建输出中确认最终错误和警告数量。
5. 需要固件时确认生成 `MDK-ARM/Dart_v1/Dart_v1.axf` 和 `Dart_v1.hex`。

### 命令行模板

以下模板尚未在所有开发机上验证，`UV4.exe` 路径应按实际安装位置填写：

```powershell
& '<UV4.exe路径>' -r '.\MDK-ARM\Dart_v1.uvprojx' -j0 -o '.\MDK-ARM\keil-build.log'
```

等待 UV4 进程结束后再读取日志末尾；进程启动返回成功不等于编译已完成。

### 验证标准

- 日志出现链接和 FromELF/HEX 生成结果；
- 最终结果为 `0 Error(s)`；
- 警告必须报告并判断是否与本次改动相关，不能只报告“构建成功”。

## 3. 固件烧录

### 前置条件

- 已完成当前代码的全量构建；
- 已确认目标板、供电、电机/舵机机械安全和 SWD 接线；
- 当前任务明确授权烧录或硬件测试。

### 操作

1. 通过 ST-Link 连接 SWDIO、SWCLK、GND，并按硬件需要连接目标电压参考。
2. 在 Keil 中选择正确调试器和 STM32F411RE 目标。
3. 下载当前构建生成的 AXF/HEX。
4. 复位并观察启动提示，不携带危险载荷执行首次验证。

### 待核实

- 当前项目固定使用的 ST-Link 型号和 Keil Flash Download 配置；
- 是否需要特定复位方式；
- 量产烧录和版本标记流程。

## 4. USART2 基础验证

串口参数和命令语义以 [USART2 通信协议](../usart2-protocol.md) 为准。

### 前置条件

- 3.3 V 逻辑电平兼容并共地；
- USART2 使用 PA2/PA3；
- 终端配置为 115200、8N1、无流控，并发送 CRLF。

### 最小验证顺序

1. 仅在机构已隔离、无危险载荷并准备物理断电时上电：固件启动后四路舵机 PWM 即输出示例中心 1620 µs，且示例参数可能在 IMU 校准约 3 秒后通过布防门控。
2. 发送 `status\r\n`，检查返回的 `state:<数字> error:<数字> config:<状态>`；`CALIBRATED` 仅代表软件数值校验通过。
3. 如需取消本次自动布防尝试，及时发送 `disarm\r\n`；此命令不会停止四路 PWM。
4. 在非飞行/发射保护状态发送 `battery\r\n`，检查电压回复或 ADC 错误。
5. 独立 `1\r\n` 用于切换周期调试输出，等到 `DEBUG OFF` 才发送 `0\r\n` 导出冻结日志；`1 <us>` 至 `4 <us>` 是 BENCH 舵机台架命令，仅在机械安全且脉宽经核实后使用。旧单字节 `8` 和视觉启动命令不用于验证当前 v2 路径。

### 结果边界

- 串口响应只证明对应通信路径和当次命令执行；
- 舵机有 PWM 输出不等于机械动作安全或标定正确；
- 电压有读数不等于测量已校准；
- 当前 v2 默认禁用 OpenMV 任务；本节不验证视觉识别。

## 5. CubeMX 重新生成

1. 在 `Dart_v1.ioc` 中进行有依据的外设修改。
2. 生成前保护工作区，并确认自定义代码位于 `USER CODE` 区域或独立模块。
3. 生成后检查相关外设初始化、`stm32f4xx_hal_conf.h` 和 Keil 源文件组。
4. 检查 `git diff`，避免生成器覆盖手工模块。
5. 执行全量构建，再按受影响功能执行硬件验证。
6. 若能力或使用方式变化，更新 [README.md](../../README.md)；若映射变化，更新 [MAP.md](MAP.md)。

## 6. Git 提交、版本标签与 GitHub 下载

仅在当前任务明确要求提交或推送时执行。

```powershell
git status --short --branch
git diff --check
git add <本次任务文件>
git diff --cached --check
git commit -m '<准确描述实质变化的备注>'
git push origin main
```

推送后核对：

```powershell
git status --short --branch
git rev-parse HEAD
git rev-parse origin/main
git ls-remote --heads origin main
```

本地提交成功不等于远程推送成功；必须分别报告。不得在未确认远程历史时强制推送。

### 为每个完成版本创建固定标签

Git commit 保存代码历史；Git 分支会随新提交前移，不适合作为不可变版本号。每个需要长期固定并单独下载的版本，在对应提交上创建**唯一的新标签**并推送。不要删除或把旧版标签移动到新提交。

例如，为飞镖调试 v1 的既有提交固定版本（本项目已执行）：

```powershell
git tag -a flight-debug-v1 c9adbfa39e36640c12186e940c70dee7a2f4ceb4 -m '飞镖调试 v1：舵机角度与飞行角度测试'
git push origin refs/tags/flight-debug-v1:refs/tags/flight-debug-v1
```

后续版本应先检查工作区，只暂存目标文件；提交并推送代码后，在该新提交创建下一个唯一标签（例如 `flight-debug-v2`）：

```powershell
git status --short --branch
git diff --check
git add <本次版本文件>
git diff --cached --check
git commit -m '<版本的实质变化>'
git push origin main
git tag -a flight-debug-v2 HEAD -m '飞镖调试 v2：<简要说明>'
git push origin refs/tags/flight-debug-v2:refs/tags/flight-debug-v2
```

推送后验证标签确实指向预期提交：

```powershell
git ls-remote origin 'refs/tags/flight-debug-v2*'
git rev-list -n 1 flight-debug-v2
```

GitHub 仓库的 Releases 页面可将该标签发布为 Release；GitHub 也为推送成功的标签提供源码 ZIP，无需先建立 Release 页面。下载格式：

```text
https://github.com/Ayu00078/Dart_v1/archive/refs/tags/flight-debug-v2.zip
```

浏览版本文件可使用 `https://github.com/Ayu00078/Dart_v1/tree/flight-debug-v2`。若仓库 owner/name 变化，应以当前 GitHub 仓库地址更新链接。源码 ZIP 不是已构建固件；要分发 `.hex`，必须先对该标签对应源码独立构建、核验并把匹配的固件作为该版本附件上传，不能复用其他提交的构建产物。

## 7. 文档变更检查

1. 重新读取本次修改区域，不重新遍历整个项目。
2. 执行 `git diff --check`。
3. 检查新增或修改的项目内相对链接。
4. 核对同一类事实是否只有一个权威来源，其他文档是否仅保留摘要和链接。
5. 报告待核实项；文档任务通常无需因此重新烧录硬件。

## 已执行证据

- 2026-10-17：此前在提交 `f379bb0` 的 README 阶段记录过 Keil 全量构建结果 `0 Error(s), 14 Warning(s)`。这是历史范围证据，不能代替未来代码变更后的重新构建。
- 2026-10-18：提交 `c9adbfa` 推送到 `main`，并推送不可变标签 `flight-debug-v1` 指向该提交；远端标签引用已核对。GitHub 仓库迁移提示现地址为 `https://github.com/Ayu00078/Dart_v1.git`。此项不代表已创建 GitHub Release，也不代表已构建或发布 `.hex`。
