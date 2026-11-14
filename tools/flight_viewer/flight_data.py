"""Validate and normalize the USART2 CSV flight log."""
from __future__ import annotations

import csv
import io
import re
from dataclasses import dataclass

HEADER = (
    "i,t_ms,F,R10,P10,Y10,Rref10,Pref10,Yref10,p1_us,p2_us,p3_us,p4_us,"
    "gx10,gy10,gz10,ux10,uy10,uz10,mx10,my10,mz10"
).split(",")
STATES = {0: "BOOT_INIT", 1: "CALIBRATING", 2: "BENCH", 3: "WAIT_LAUNCH",
          4: "LAUNCH_GUARD", 5: "FLIGHT", 6: "FINISHED", 7: "FAULT"}
SCALED = {name for name in HEADER if name.endswith("10")}


@dataclass(frozen=True)
class FlightData:
    raw_csv: str
    launch_guard_first_time_us: int
    rows: list[dict[str, int]]

    def value(self, row: dict[str, int], field: str) -> float:
        return row[field] / 10 if field in SCALED else row[field]


def parse_csv(text: str) -> FlightData:
    if not text or not text.endswith("\r\n"):
        raise ValueError("CSV 未以 CRLF 完整结束")
    lines = text.split("\r\n")[:-1]
    if len(lines) < 3:
        raise ValueError("CSV 缺少首行、列名或结束行")
    begin = re.fullmatch("CSV_BEGIN,([0-9]+),([0-9]+)", lines[0])
    end = re.fullmatch("CSV_END,([0-9]+)", lines[-1])
    if not begin or not end:
        raise ValueError("CSV 首行或结束行格式错误")
    expected = int(begin.group(1))
    if expected == 0 or expected > 1024 or int(end.group(1)) != expected:
        raise ValueError("CSV 记录数无效或首尾不一致")
    if lines[1].split(",") != HEADER or len(lines) - 3 != expected:
        raise ValueError("CSV 列名或实际记录数不匹配")
    rows = []
    for index, values in enumerate(csv.reader(io.StringIO("\n".join(lines[2:-1])))):
        if len(values) != len(HEADER):
            raise ValueError(f"第 {index + 1} 条记录列数错误")
        try:
            row = {key: int(value) for key, value in zip(HEADER, values)}
        except ValueError as exc:
            raise ValueError(f"第 {index + 1} 条记录含非整数") from exc
        if row["i"] != index or row["F"] not in STATES:
            raise ValueError(f"第 {index + 1} 条记录序号或状态码错误")
        rows.append(row)
    return FlightData(text, int(begin.group(2)), rows)


def normalized_csv(data: FlightData) -> str:
    out = io.StringIO(newline="")
    writer = csv.writer(out, lineterminator="\n")
    writer.writerow(["time_s", "state", *HEADER])
    for row in data.rows:
        writer.writerow([f'{row["t_ms"] / 1000:.3f}', STATES[row["F"]],
                         *(data.value(row, key) for key in HEADER)])
    return out.getvalue()
