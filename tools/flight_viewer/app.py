"""PySide6 飞行日志查看器：后台读取冻结日志，保存原始/归一化 CSV 并绘图。"""
from __future__ import annotations

import json
import sys
import tempfile
from datetime import datetime
from pathlib import Path

import pyqtgraph as pg
import pyqtgraph.exporters
from PySide6.QtCore import Qt, QThread, Signal
from PySide6.QtWidgets import (QApplication, QComboBox, QFileDialog, QFormLayout,
                               QHBoxLayout, QLabel, QMainWindow, QMessageBox,
                               QPushButton, QScrollArea, QTabWidget, QVBoxLayout, QWidget)
from serial.tools import list_ports

from flight_data import HEADER, FlightData, STATES, normalized_csv, parse_csv
from serial_capture import capture

# 默认保存到用户文档目录；每次采集使用独立时间戳文件夹，避免覆盖历史结果。
SAVE_ROOT = Path.home() / "Documents" / "Dart Flight Logs"

# 每组按显示顺序列出「CSV 字段 → 图例」。10、100 是存储倍率，
# FlightData.value 已换算数值，这里只负责显示名称和单位。
SERVO_POSITIONS = {"LU": "左上 LU", "RU": "右上 RU", "LD": "左下 LD", "RD": "右下 RD"}
GROUPS = [
    ("姿态反馈/目标", "°", {
        "roll10": "roll", "vertical10": "pitch", "horizontal10": "yaw",
        "rollref10": "roll 目标", "verticalref10": "pitch 目标", "horizontalref10": "yaw 目标",
    }),
    ("控制误差/输出", "°", {
        "rollerr10": "roll 误差", "verticalerr10": "pitch 误差", "horizontalerr10": "yaw 误差",
        "rollout10": "roll 输出", "verticalout10": "pitch 输出", "horizontalout10": "yaw 输出",
    }),
    ("陀螺仪", "°/s", {"gx10": "gx", "gy10": "gy", "gz10": "gz"}),
    ("加速度", "mg", {"ax_mg": "ax", "ay_mg": "ay", "az_mg": "az"}),
    ("舵角", "°", {f"fin_{pos}_10": label for pos, label in SERVO_POSITIONS.items()}),
    ("PWM 脉宽", "µs", {f"p_{pos}_us": label for pos, label in SERVO_POSITIONS.items()}),
    ("模糊 PID Kp", "", {
        "kp_roll100": "roll Kp", "kp_vertical100": "pitch Kp", "kp_horizontal100": "yaw Kp",
    }),
]

# 单独选字段时没有页签标题，需区分同一位置的舵角和脉宽。
FIELD_INFO = {
    "i": ("记录序号", ""), "t_ms": ("相对时间", "ms"), "time_us": ("时间戳", "µs"),
    "imu_seq": ("IMU 序号", ""), "dt_us": ("采样间隔", "µs"),
    "F_flags": ("状态与标志", ""), "error": ("错误码", ""), "phase": ("控制阶段", ""),
}
for group, unit, labels in GROUPS:
    for field, label in labels.items():
        name = f"{label} {group}" if field.startswith(("fin_", "p_")) else label
        FIELD_INFO[field] = (name, unit)


def save_flight(data: FlightData, clips: int, port: str) -> Path:
    """先写入临时目录，再原子改名为正式目录，避免留下半套采集文件。"""
    SAVE_ROOT.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    meta = {"captured_at": datetime.now().astimezone().isoformat(), "port": port,
            "count": len(data.rows), "clips": clips,
            "launch_guard_first_time_us": data.launch_guard_first_time_us,
            "format": "USART2 CSV v2 (37 columns)"}
    with tempfile.TemporaryDirectory(dir=SAVE_ROOT, prefix=".partial-") as tmp:
        staging = Path(tmp) / "capture"
        staging.mkdir()
        (staging / "flight_raw.csv").write_bytes(data.raw_csv.encode("ascii"))
        (staging / "flight_normalized.csv").write_text(normalized_csv(data), encoding="utf-8-sig")
        (staging / "metadata.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        folder = SAVE_ROOT / stamp
        serial = 2
        while folder.exists():
            folder = SAVE_ROOT / f"{stamp}_{serial}"
            serial += 1
        return staging.rename(folder)


class CaptureThread(QThread):
    """把阻塞串口读操作移出 GUI 线程，并用信号回报进度/成功/失败。"""
    progress = Signal(str)
    completed = Signal(object, int)
    failed = Signal(str)

    def __init__(self, port: str):
        super().__init__()
        self.port = port

    def run(self):
        try:
            data, clips = capture(self.port, self.progress.emit)
            self.completed.emit(data, clips)
        except Exception as exc:
            self.failed.emit(f"{type(exc).__name__}: {exc}")


class MainWindow(QMainWindow):
    """负责串口选择、历史 CSV 打开、字段分组绘图和图像导出。"""
    def __init__(self):
        super().__init__()
        self.setWindowTitle("飞镖飞行数据查看器")
        self.resize(1050, 780)
        self.data: FlightData | None = None
        self.worker: CaptureThread | None = None
        self.plots: list[pg.PlotWidget] = []

        root = QWidget()
        self.setCentralWidget(root)
        layout = QVBoxLayout(root)
        controls = QHBoxLayout()
        layout.addLayout(controls)
        controls.addWidget(QLabel("COM 口"))
        self.ports = QComboBox()
        self.ports.setMinimumWidth(220)
        controls.addWidget(self.ports)
        refresh = QPushButton("刷新串口")
        refresh.clicked.connect(self.refresh_ports)
        controls.addWidget(refresh)
        self.get_button = QPushButton("开始获取")
        self.get_button.clicked.connect(self.start_capture)
        controls.addWidget(self.get_button)
        open_button = QPushButton("打开历史 CSV")
        open_button.clicked.connect(self.open_csv)
        controls.addWidget(open_button)
        controls.addStretch()
        self.status = QLabel("飞行结束并保持设备供电后，选择 COM 口点击开始获取。")
        layout.addWidget(self.status)
        self.summary = QLabel("尚未加载数据")
        layout.addWidget(self.summary)
        self.tabs = QTabWidget()
        layout.addWidget(self.tabs)
        self.extra = QWidget()
        extra_layout = QFormLayout(self.extra)
        self.extra_field = QComboBox()
        # 显示名可自由修改，实际查找数据始终使用原始字段名。
        for field in HEADER:
            self.extra_field.addItem(FIELD_INFO[field][0], field)
        self.extra_field.currentIndexChanged.connect(self.draw_extra)
        extra_layout.addRow("字段", self.extra_field)
        self.extra_plot = pg.PlotWidget()
        self.extra_plot.setMinimumHeight(360)
        extra_layout.addRow(self.extra_plot)
        self.tabs.addTab(self.extra, "其他字段")
        export = QPushButton("导出当前图表为 PNG")
        export.clicked.connect(self.export_image)
        layout.addWidget(export)
        self.refresh_ports()

    def refresh_ports(self):
        chosen = self.ports.currentData()
        self.ports.clear()
        for port in list_ports.comports():
            self.ports.addItem(f"{port.device} — {port.description}", port.device)
        if chosen:
            index = self.ports.findData(chosen)
            if index >= 0:
                self.ports.setCurrentIndex(index)
        if not self.ports.count():
            self.status.setText("未发现串口；连接设备后点击刷新串口。")

    def start_capture(self):
        port = self.ports.currentData()
        if not port:
            QMessageBox.warning(self, "未选择串口", "请先连接设备并选择 COM 口。")
            return
        self.get_button.setEnabled(False)
        self.worker = CaptureThread(port)
        self.worker.progress.connect(self.status.setText)
        self.worker.completed.connect(self.capture_done)
        self.worker.failed.connect(self.capture_failed)
        self.worker.finished.connect(lambda: self.get_button.setEnabled(True))
        self.worker.start()

    def capture_done(self, data: FlightData, clips: int):
        """采集结束后自动保存；失败时保留内存数据并允许另存原始 CSV。"""
        try:
            folder = save_flight(data, clips, self.worker.port)
        except Exception as exc:
            self.show_data(data)
            path, _ = QFileDialog.getSaveFileName(self, "另存原始 CSV", str(Path.home() / "flight_raw.csv"), "CSV (*.csv)")
            if path:
                try:
                    with Path(path).open("xb") as dest:
                        dest.write(data.raw_csv.encode("ascii"))
                    self.status.setText(f"自动保存失败，原始 CSV 已另存：{path}")
                    return
                except Exception as second:
                    exc = second
            self.status.setText("自动保存失败；数据仍显示在窗口中，请检查磁盘并重新获取。")
            QMessageBox.critical(self, "保存失败", f"保存失败：{exc}\n设备日志仍保留，可检查磁盘后重试。")
            return
        self.show_data(data)
        self.status.setText(f"已保存：{folder}")
        self.summary.setText(f"{len(data.rows)} 条记录 · 量化裁剪 {clips} 次 · {folder}")

    def capture_failed(self, message: str):
        self.status.setText("获取失败；设备日志未被清除，可检查后重试。")
        QMessageBox.critical(self, "获取失败", f"{message}\n请确认固件协议、串口占用和设备供电后重试。")

    def open_csv(self):
        path, _ = QFileDialog.getOpenFileName(self, "打开原始飞行 CSV", str(SAVE_ROOT), "CSV (*.csv)")
        if not path:
            return
        try:
            data = parse_csv(Path(path).read_bytes().decode("ascii"))
        except Exception as exc:
            QMessageBox.critical(self, "打开失败", f"CSV 校验失败：{exc}\n请选择本软件保存的 flight_raw.csv。")
            return
        self.show_data(data)
        self.status.setText(f"已打开：{path}")
        self.summary.setText(f"{len(data.rows)} 条记录 · 历史文件 {path}")

    def show_data(self, data: FlightData):
        """按姿态、控制、IMU、舵角和脉宽分组重建曲线页。"""
        self.data = data
        while self.tabs.count() > 1:
            self.tabs.removeTab(0)
        self.plots.clear()
        x = [row["t_ms"] / 1000 for row in data.rows]
        colors = ("#1565C0", "#C24D0C", "#008166", "#7B46AC")
        for group, unit, labels in GROUPS:
            title = f"{group} ({unit})" if unit else group
            plot = pg.PlotWidget()
            plot.setBackground("w")
            plot.showGrid(x=True, y=True, alpha=0.25)
            plot.setLabel("bottom", "相对发射保护时间", units="s")
            plot.setLabel("left", title)
            # 三轴对照图按列配对：第一行实线，第二行同色虚线。
            columns = 3 if len(labels) == 6 else len(labels)
            plot.addLegend(colCount=columns, labelTextColor="#1F2937",
                           brush=pg.mkBrush(255, 255, 255, 235), verticalSpacing=0)
            for index, (field, label) in enumerate(labels.items()):
                style = Qt.PenStyle.SolidLine if index < columns else Qt.PenStyle.DashLine
                pen = pg.mkPen(colors[index % columns], width=2, style=style)
                plot.plot(x, [data.value(row, field) for row in data.rows],
                          pen=pen, name=label)
            self.tabs.insertTab(self.tabs.count() - 1, plot, title)
            self.plots.append(plot)
        self.tabs.setCurrentIndex(0)
        self.draw_extra()

    def draw_extra(self):
        """绘制用户从字段下拉框选择的单条曲线。"""
        self.extra_plot.clear()
        if self.data is None:
            return
        field = self.extra_field.currentData()
        label, unit = FIELD_INFO[field]
        self.extra_plot.setBackground("w")
        self.extra_plot.showGrid(x=True, y=True, alpha=0.25)
        self.extra_plot.setLabel("bottom", "相对发射保护时间", units="s")
        self.extra_plot.setLabel("left", label, units=unit)
        self.extra_plot.plot([row["t_ms"] / 1000 for row in self.data.rows],
                             [self.data.value(row, field) for row in self.data.rows],
                             pen=pg.mkPen("b", width=2))

    def export_image(self):
        if self.data is None:
            QMessageBox.information(self, "没有图表", "请先获取或打开飞行数据。")
            return
        path, _ = QFileDialog.getSaveFileName(self, "导出图表", str(SAVE_ROOT / "flight_chart.png"), "PNG (*.png)")
        if not path:
            return
        plot = self.extra_plot if self.tabs.currentWidget() is self.extra else self.plots[self.tabs.currentIndex()]
        exporter = pg.exporters.ImageExporter(plot.plotItem)
        exporter.parameters()["width"] = 1600
        exporter.export(path)
        self.status.setText(f"图表已导出：{path}")


def main():
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    raise SystemExit(app.exec())


if __name__ == "__main__":
    main()
