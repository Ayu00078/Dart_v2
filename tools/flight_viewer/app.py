"""Windows desktop viewer for frozen USART2 flight logs."""
from __future__ import annotations

import json
import sys
from datetime import datetime
from pathlib import Path

import pyqtgraph as pg
import pyqtgraph.exporters
from PySide6.QtCore import QThread, Signal
from PySide6.QtWidgets import (QApplication, QComboBox, QFileDialog, QFormLayout,
                               QHBoxLayout, QLabel, QMainWindow, QMessageBox,
                               QPushButton, QScrollArea, QTabWidget, QVBoxLayout, QWidget)
from serial.tools import list_ports

from flight_data import HEADER, FlightData, STATES, normalized_csv, parse_csv
from serial_capture import capture

SAVE_ROOT = Path.home() / "Documents" / "Dart Flight Logs"
GROUPS = [
    ("姿态反馈/目标 (°)", [
        "roll10", "vertical10", "horizontal10",
        "rollref10", "verticalref10", "horizontalref10",
    ]),
    ("控制误差/输出 (°)", [
        "rollerr10", "verticalerr10", "horizontalerr10",
        "rollout10", "verticalout10", "horizontalout10",
    ]),
    ("陀螺仪 (°/s)", ["gx10", "gy10", "gz10"]),
    ("加速度 (mg)", ["ax_mg", "ay_mg", "az_mg"]),
    ("舵角 (°)", ["fin1_10", "fin2_10", "fin3_10", "fin4_10"]),
    ("PWM 脉宽 (µs)", ["p1_us", "p2_us", "p3_us", "p4_us"]),
    ("模糊 PID Kp", ["kp_roll100", "kp_vertical100", "kp_horizontal100"]),
]
FIELD_UNITS = {field: "°" for field in GROUPS[0][1] + GROUPS[1][1] + GROUPS[4][1]}
FIELD_UNITS.update({field: "°/s" for field in ("gx10", "gy10", "gz10")})
FIELD_UNITS.update({field: "mg" for field in GROUPS[3][1]})
FIELD_UNITS.update({field: "µs" for field in GROUPS[5][1]})
FIELD_UNITS.update({"F_flags": "标志", "error": "错误码", "phase": "阶段",
                    "i": "序号", "t_ms": "ms", "time_us": "µs",
                    "imu_seq": "序号", "dt_us": "µs"})


def save_flight(data: FlightData, clips: int, port: str) -> Path:
    SAVE_ROOT.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    folder = SAVE_ROOT / stamp
    serial = 2
    while folder.exists():
        folder = SAVE_ROOT / f"{stamp}_{serial}"
        serial += 1
    folder.mkdir()
    (folder / "flight_raw.csv").write_bytes(data.raw_csv.encode("ascii"))
    (folder / "flight_normalized.csv").write_text(normalized_csv(data), encoding="utf-8-sig")
    meta = {"captured_at": datetime.now().astimezone().isoformat(), "port": port,
            "count": len(data.rows), "clips": clips,
            "launch_guard_first_time_us": data.launch_guard_first_time_us,
            "format": "USART2 CSV v2 (37 columns)"}
    (folder / "metadata.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return folder


class CaptureThread(QThread):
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
        self.extra_field.addItems(HEADER)
        self.extra_field.currentTextChanged.connect(self.draw_extra)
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
        try:
            folder = save_flight(data, clips, self.worker.port)
        except Exception as exc:
            self.show_data(data)
            path, _ = QFileDialog.getSaveFileName(self, "另存原始 CSV", str(Path.home() / "flight_raw.csv"), "CSV (*.csv)")
            if path:
                try:
                    Path(path).write_bytes(data.raw_csv.encode("ascii"))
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
        self.data = data
        while self.tabs.count() > 1:
            self.tabs.removeTab(0)
        self.plots.clear()
        x = [row["t_ms"] / 1000 for row in data.rows]
        for title, fields in GROUPS:
            plot = pg.PlotWidget()
            plot.setBackground("w")
            plot.showGrid(x=True, y=True, alpha=0.25)
            plot.setLabel("bottom", "相对发射保护时间", units="s")
            plot.setLabel("left", title)
            plot.addLegend()
            for index, field in enumerate(fields):
                color = pg.intColor(index, hues=len(fields), values=1, maxValue=200)
                plot.plot(x, [data.value(row, field) for row in data.rows],
                          pen=pg.mkPen(color, width=2), name=field)
            self.tabs.insertTab(self.tabs.count() - 1, plot, title)
            self.plots.append(plot)
        self.tabs.setCurrentIndex(0)
        self.draw_extra()

    def draw_extra(self):
        self.extra_plot.clear()
        if self.data is None:
            return
        field = self.extra_field.currentText()
        self.extra_plot.setBackground("w")
        self.extra_plot.showGrid(x=True, y=True, alpha=0.25)
        self.extra_plot.setLabel("bottom", "相对发射保护时间", units="s")
        self.extra_plot.setLabel("left", field, units=FIELD_UNITS.get(field, ""))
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
