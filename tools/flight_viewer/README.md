# 飞镖飞行数据查看器

Windows 桌面程序。飞行结束后选择 COM 口，点击“开始获取”，软件发送 log info 和 0，校验 CSV 的列名、序号及首尾记录数，然后自动保存并绘图。不会发送布防、舵机或清除日志命令。

## 使用

1. 确认设备运行与 [USART2 协议](../../docs/usart2-protocol.md)一致的固件。飞行结束后保持设备供电，连接 USART2 的 3.3 V TX/RX 与 USB 串口适配器，共地；设备 TX 接适配器 RX，设备 RX 接适配器 TX。
2. 使用兼容包时，双击 `dist/CSV-Compatible/DartFlightViewer/DartFlightViewer.exe`。按下方命令自行打包时，程序位于 `dist/DartFlightViewer/DartFlightViewer.exe`。复制到其他电脑时要复制整个 `DartFlightViewer` 文件夹。选择 COM 口并点击“开始获取”。串口参数固定为 115200、8N1。
3. 成功后文件保存在用户“文档/Dart Flight Logs/时间戳”目录：flight_raw.csv 是设备原始文本，flight_normalized.csv 把角度、角速度、舵角和 Kp 等定点字段换算为实际单位，metadata.json 保存采集时间、COM 口、记录条数和裁剪数。
4. 图表页签显示姿态反馈/目标、控制误差/输出、陀螺仪、加速度、四片舵角、四路 PWM 和模糊 PID Kp；“其他字段”可选择 37 列 CSV 中任意字段。位置按 RU、LU、LD、RD 逻辑槽位解释，当前引脚见[舵机位置](../../README.md#舵机位置)。历史 CSV 的数字列按 1=RU、2=LU、3=LD、4=RD 转成统一位置字段。分析旧记录时注意[修正前的 RU、LD 通道差异](../../docs/usart2-protocol.md#csv-文本日志)。F_flags 的低 3 位是飞行状态，其余位是 IMU/采样标志。可导出当前图表 PNG，或打开 flight_raw.csv 离线查看。

图例和“其他字段”将 `roll10`、`vertical10`、`horizontal10` 显示为 `roll`（横滚）、`pitch`（俯仰）、`yaw`（偏航）。姿态图用实线表示反馈、同色虚线表示目标；控制图用实线表示误差、同色虚线表示输出。曲线数值已按倍率换算，图例省略 `10`、`100` 后缀，CSV 列名保持原样。

程序区分空日志、未冻结和各接收阶段超时。首条 F4 的 `time_us` 需与 `CSV_BEGIN` 声明一致，`t_ms` 应为 0。三份文件在临时目录写全后才移入正式目录，同秒重复保存另加编号。自动保存失败时另存原始文件需使用新文件名。

RAM 日志在复位或断电后消失，软件不会自动清除设备日志。CSV 协议没有整份 CRC，结构与条数检查不能检测每个数值的静默误码。flight_raw.csv 与 flight_normalized.csv 不能混用，离线打开请选择前者。

## 从源码运行与打包

在 Windows 上安装 Python 3.11 或更新版本，然后在仓库根目录执行：

~~~powershell
python -m pip install -r tools/flight_viewer/requirements.txt
python tools/flight_viewer/app.py
python -m unittest discover -s tools/flight_viewer -p 'test_*.py' -v
python -m PyInstaller --noconfirm --clean --windowed --onedir --name DartFlightViewer --distpath tools/flight_viewer/dist --workpath tools/flight_viewer/build --specpath tools/flight_viewer tools/flight_viewer/app.py
~~~

本机没有与目标固件联机验证时，串口功能仅经过模拟设备测试；首次现场使用前请用实际设备做一次完整导出核对。
