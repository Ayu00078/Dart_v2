"""校验 USART2 文本日志，并把当前/旧版舵机列统一映射到命名位置。"""
from __future__ import annotations

import csv
import io
import re
from dataclasses import dataclass

# 固件内部/日志槽位顺序是 RU、LU、LD、RD；界面展示再按物理方位命名。
POSITIONS = ("RU", "LU", "LD", "RD")
FIN_FIELDS = [f"fin_{pos}_10" for pos in POSITIONS]
PULSE_FIELDS = [f"p_{pos}_us" for pos in POSITIONS]
HEADER = (
    "i,t_ms,time_us,imu_seq,dt_us,F_flags,error,"
    "roll10,vertical10,horizontal10,rollref10,verticalref10,horizontalref10,"
    "rollerr10,verticalerr10,horizontalerr10,rollout10,verticalout10,horizontalout10,"
    "gx10,gy10,gz10,ax_mg,ay_mg,az_mg"
).split(",") + FIN_FIELDS + PULSE_FIELDS + ["kp_roll100", "kp_vertical100", "kp_horizontal100", "phase"]
LEGACY_HEADER = HEADER[:25] + ["fin1_10", "fin2_10", "fin3_10", "fin4_10",
                               "p1_us", "p2_us", "p3_us", "p4_us"] + HEADER[33:]
STATES = {0: "BOOT_INIT", 1: "CALIBRATING", 2: "BENCH", 3: "WAIT_LAUNCH",
          4: "LAUNCH_GUARD", 5: "FLIGHT", 6: "FINISHED", 7: "FAULT"}
SCALED = {
    "roll10", "vertical10", "horizontal10",
    "rollref10", "verticalref10", "horizontalref10",
    "rollerr10", "verticalerr10", "horizontalerr10",
    "rollout10", "verticalout10", "horizontalout10",
    "gx10", "gy10", "gz10",
    *FIN_FIELDS,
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
        """从打包的 F_flags 字段中取出低三位状态码。"""
        return row["F_flags"] & 0x07


def parse_csv(text: str) -> FlightData:
    """检查 CSV_BEGIN/CSV_END、表头、记录数、整数字段和 F4 起点一致性。"""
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
    # 仅接受两套完整表头。原文保留用于存档，内存与归一化导出统一使用位置名。
    if lines[1].split(",") not in (HEADER, LEGACY_HEADER) or len(lines) - 3 != expected:
        raise ValueError("CSV 列名或实际记录数不匹配")
    # 旧版数字列也按既定槽位顺序解释，写入内存时归一成 RU/LU/LD/RD 字段名。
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
    origin = next((row for row in rows if FlightData.state(row) == 4), None)
    if origin is None:
        raise ValueError("CSV 缺少 F4 起点")
    if origin['time_us'] != int(begin.group(2)) or origin['t_ms'] != 0:
        raise ValueError("CSV 首条 F4 与声明起点不一致")
    return FlightData(text, int(begin.group(2)), rows)


def normalized_csv(data: FlightData) -> str:
    """生成带物理状态名和工程单位的分析 CSV，原始 CSV 另行原样保存。"""
    out = io.StringIO(newline="")
    writer = csv.writer(out, lineterminator="\n")
    writer.writerow(["time_s", "state", *HEADER])
    for row in data.rows:
        writer.writerow([f'{row["t_ms"] / 1000:.3f}', STATES[data.state(row)],
                         *(data.value(row, key) for key in HEADER)])
    return out.getvalue()
