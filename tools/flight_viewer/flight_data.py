"""Validate and normalize the USART2 CSV flight log."""
from __future__ import annotations

import csv
import io
import re
from dataclasses import dataclass

HEADER = (
    "i,t_ms,time_us,imu_seq,dt_us,F_flags,error,"
    "roll10,vertical10,horizontal10,rollref10,verticalref10,horizontalref10,"
    "rollerr10,verticalerr10,horizontalerr10,rollout10,verticalout10,horizontalout10,"
    "gx10,gy10,gz10,ax_mg,ay_mg,az_mg,fin1_10,fin2_10,fin3_10,fin4_10,"
    "p1_us,p2_us,p3_us,p4_us,kp_roll100,kp_vertical100,kp_horizontal100,phase"
).split(",")
STATES = {0: "BOOT_INIT", 1: "CALIBRATING", 2: "BENCH", 3: "WAIT_LAUNCH",
          4: "LAUNCH_GUARD", 5: "FLIGHT", 6: "FINISHED", 7: "FAULT"}
SCALED = {
    "roll10", "vertical10", "horizontal10",
    "rollref10", "verticalref10", "horizontalref10",
    "rollerr10", "verticalerr10", "horizontalerr10",
    "rollout10", "verticalout10", "horizontalout10",
    "gx10", "gy10", "gz10",
    "fin1_10", "fin2_10", "fin3_10", "fin4_10",
}
KP_SCALED = {"kp_roll100", "kp_vertical100", "kp_horizontal100"}


@dataclass(frozen=True)
class FlightData:
    raw_csv: str
    launch_guard_first_time_us: int
    rows: list[dict[str, int]]

    def value(self, row: dict[str, int], field: str) -> float:
        if field in SCALED:
            return row[field] / 10
        if field in KP_SCALED:
            return row[field] / 100
        return row[field]

    @staticmethod
    def state(row: dict[str, int]) -> int:
        """Return the low three state bits from the packed F_flags field."""
        return row["F_flags"] & 0x07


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
        if row["i"] != index or row["F_flags"] < 0 or row["F_flags"] > 255:
            raise ValueError(f"第 {index + 1} 条记录序号或状态标志错误")
        if (row["F_flags"] & 0x07) not in STATES:
            raise ValueError(f"第 {index + 1} 条记录序号或状态码错误")
        rows.append(row)
    return FlightData(text, int(begin.group(2)), rows)


def normalized_csv(data: FlightData) -> str:
    out = io.StringIO(newline="")
    writer = csv.writer(out, lineterminator="\n")
    writer.writerow(["time_s", "state", *HEADER])
    for row in data.rows:
        writer.writerow([f'{row["t_ms"] / 1000:.3f}', STATES[data.state(row)],
                         *(data.value(row, key) for key in HEADER)])
    return out.getvalue()
