"""Read a frozen text flight log without sending actuator commands."""
from __future__ import annotations

import re
import time
from collections.abc import Callable

from flight_data import FlightData, parse_csv

CRLF = bytes((13, 10))
INFO = re.compile(rb"OK LOG count:([0-9]+) frozen:([01]) clips:([0-9]+)")
BEGIN = re.compile(rb"CSV_BEGIN,([0-9]+),([0-9]+)")
END = re.compile(rb"CSV_END,([0-9]+)")


def _line(port, deadline: float) -> bytes:
    pending = bytearray()
    while time.monotonic() < deadline:
        chunk = port.read(1)
        if not chunk:
            continue
        pending += chunk
        if len(pending) > 512:
            raise ValueError("串口返回了过长的文本行")
        if pending.endswith(bytes((10,))):
            if not pending.endswith(CRLF):
                raise ValueError("串口行未使用 CRLF")
            return bytes(pending)
    raise TimeoutError("等待设备回复超时")


def _reply(port, command: bytes, accept: Callable[[bytes], bool], timeout: float = 5) -> bytes:
    port.write(command + CRLF)
    port.flush()
    deadline = time.monotonic() + timeout
    while True:
        line = _line(port, deadline)
        if line.startswith((b"ms:", b"OpenMV ", b"Battery:")):
            continue
        if line.startswith((b"ERR ", b"UART RX overflow", b"error")):
            raise RuntimeError(line.decode("ascii", "replace").strip())
        if accept(line):
            return line
        raise ValueError(f"设备回复不符合预期：{line!r}")


def capture(port_name: str, progress: Callable[[str], None] | None = None) -> tuple[FlightData, int]:
    import serial

    report = progress or (lambda _: None)
    with serial.Serial(port_name, 115200, timeout=0.2, write_timeout=2,
                       exclusive=True) as port:
        port.reset_input_buffer()
        report("查询设备日志状态…")
        info = _reply(port, b"log info", lambda line: INFO.fullmatch(line[:-2]) is not None)
        match = INFO.fullmatch(info[:-2])
        assert match is not None
        count, frozen, clips = map(int, match.groups())
        if not frozen or not count:
            raise ValueError("设备日志尚未冻结或没有记录；请确认飞行结束且设备仍供电")
        if count > 1024:
            raise ValueError("设备报告的记录数超过协议容量")
        report(f"正在获取 {count} 条记录…")
        port.write(b"0" + CRLF)
        port.flush()
        deadline = time.monotonic() + 8
        while True:
            line = _line(port, deadline)
            if BEGIN.fullmatch(line[:-2]):
                break
            if line.startswith((b"ms:", b"OpenMV ", b"Battery:")):
                continue
            if line.startswith(b"ERR "):
                raise RuntimeError(line.decode("ascii", "replace").strip())
            raise ValueError(f"CSV 起始回复异常：{line!r}")
        expected = int(BEGIN.fullmatch(line[:-2]).group(1))
        if expected != count:
            raise ValueError("导出前后记录数发生变化")
        parts = [line]
        deadline = time.monotonic() + max(15, count * 0.1)
        for index in range(count + 2):
            line = _line(port, deadline)
            if line.startswith((b"ERR ", b"CSV_CANCELLED")):
                raise RuntimeError(line.decode("ascii", "replace").strip())
            parts.append(line)
            if index and index % 100 == 0:
                report(f"已接收 {index}/{count} 条记录…")
        if not END.fullmatch(parts[-1][:-2]):
            raise ValueError("未收到 CSV_END，日志可能不完整")
        try:
            data = parse_csv(b"".join(parts).decode("ascii"))
        except UnicodeDecodeError as exc:
            raise ValueError("设备返回了非 ASCII CSV 数据") from exc
        report("CSV 已核对，准备保存…")
        return data, clips
