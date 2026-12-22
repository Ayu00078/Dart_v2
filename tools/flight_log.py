#!/usr/bin/env python3
"""通过 USART2 分块读取冻结日志，校验 DLG2 帧并输出二进制与 CSV 文件。

设备端日志在读取期间保持冻结；本工具只发送 log begin/read/cancel，不会清除日志。
"""
from __future__ import annotations

import argparse
import csv
import json
import struct
import sys
import time
import zlib
from pathlib import Path

# DLG2 帧头：magic、版本、类型、头长度、会话号、绝对偏移、载荷长度、保留字段。
FRAME = struct.Struct("<4sBBHIIHH")
# 固件定长记录布局；字段顺序必须与 FlightLog_SerializeRecord 保持一致。
RECORD = struct.Struct("<IBBBB12h3h3h4h4H3BB")


def read_line(port, timeout_s: float = 5.0) -> bytes:
    """等待一条以 LF 结束的串口回复；整体等待受单个 deadline 限制。"""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        line = port.readline()
        if line.endswith(b"\n"):
            return line
    raise TimeoutError("timed out waiting for a CRLF response")


def parse_frame(frame: bytes, session: int, offset: int) -> bytes:
    """验证头字段、载荷长度和覆盖头+载荷的 CRC32，再提取载荷。"""
    if len(frame) < FRAME.size + 4:
        raise ValueError("short DLG2 frame")
    magic, version, kind, header_len, got_session, got_offset, payload_len, reserved = FRAME.unpack_from(frame)
    if (magic, version, kind, header_len, got_session, got_offset, reserved) != (
        b"DLG2", 2, 1, FRAME.size, session, offset, 0
    ):
        raise ValueError("DLG2 header does not match requested session and offset")
    if payload_len > 128 or len(frame) != FRAME.size + payload_len + 4:
        raise ValueError("invalid DLG2 payload length")
    expected_crc = struct.unpack_from("<I", frame, FRAME.size + payload_len)[0]
    if zlib.crc32(frame[: FRAME.size + payload_len]) & 0xFFFFFFFF != expected_crc:
        raise ValueError("DLG2 frame CRC mismatch")
    return frame[FRAME.size : FRAME.size + payload_len]


def download(port, chunk_size: int, retries: int) -> tuple[bytes, dict[str, int]]:
    """按绝对偏移下载日志；某块失败只重读该偏移，避免重复拼接数据。"""
    port.reset_input_buffer()
    port.write(b"log begin\r\n")
    response = read_line(port).decode("ascii", errors="strict").strip()
    fields = response.split()
    if len(fields) != 5 or fields[:2] != ["OK", "LOG"]:
        raise RuntimeError(f"device refused log export: {response}")
    session, total_bytes, package_crc = int(fields[2]), int(fields[3]), int(fields[4], 16)
    if total_bytes % RECORD.size:
        raise ValueError(f"record stream size {total_bytes} is not a multiple of {RECORD.size}")
    # 先取得总长度与整包 CRC，再逐块验证；整包校验通过后才发送取消命令。
    result = bytearray()
    offset = 0
    while offset < total_bytes:
        length = min(chunk_size, total_bytes - offset)
        for attempt in range(retries + 1):
            port.reset_input_buffer()
            port.write(f"log read {offset} {length}\r\n".encode("ascii"))
            port.flush()
            frame = port.read(FRAME.size + length + 4)
            try:
                payload = parse_frame(frame, session, offset)
                if len(payload) != length:
                    raise ValueError("short DLG2 payload")
                result.extend(payload)
                break
            except (ValueError, TimeoutError):
                if attempt == retries:
                    raise
        offset += length
    if zlib.crc32(result) & 0xFFFFFFFF != package_crc:
        raise ValueError("whole-log CRC mismatch")
    port.write(b"log cancel\r\n")
    return bytes(result), {"session": session, "bytes": total_bytes, "crc32": package_crc}


def write_outputs(data: bytes, info: dict[str, int], out_dir: Path) -> None:
    """保存原始记录流，并按固件字段顺序解包成便于分析的 CSV。"""
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "flight_log.bin").write_bytes(data)
    with (out_dir / "flight_log.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow([
            "i", "t_ms", "time_us", "imu_sequence_low", "sample_dt_us", "F_flags", "error_code",
            "roll_measured_deg_x10", "face_vertical_measured_deg_x10", "face_horizontal_measured_deg_x10",
            "roll_target_deg_x10", "face_vertical_target_deg_x10", "face_horizontal_target_deg_x10",
            "roll_error_deg_x10", "face_vertical_error_deg_x10", "face_horizontal_error_deg_x10",
            "roll_output_x10", "face_vertical_output_x10", "face_horizontal_output_x10",
            "gyro_x_dps_x10", "gyro_y_dps_x10", "gyro_z_dps_x10",
            "accel_x_mg", "accel_y_mg", "accel_z_mg",
            "fin_RU_deg_x10", "fin_LU_deg_x10", "fin_LD_deg_x10", "fin_RD_deg_x10",
            "pulse_RU_us", "pulse_LU_us", "pulse_LD_us", "pulse_RD_us",
            "fuzzy_kp_roll_x100", "fuzzy_kp_vertical_x100", "fuzzy_kp_horizontal_x100", "control_phase",
        ])
        records = [RECORD.unpack_from(data, start) for start in range(0, len(data), RECORD.size)]
        # t_ms 以第一条发射保护状态 F4 为零点；若缺少 F4 则退回首条记录。
        launch_times = [record[0] for record in records if (record[3] & 7) == 4]
        launch_time_us = launch_times[0] if launch_times else (records[0][0] if records else 0)
        for start in range(0, len(data), RECORD.size):
            row = list(RECORD.unpack_from(data, start))
            row[4] *= 100
            row.insert(0, (row[0] - launch_time_us) // 1000)
            row.insert(0, start // RECORD.size)
            writer.writerow(row)
    (out_dir / "flight_log_info.json").write_text(json.dumps(info, indent=2) + "\n", encoding="utf-8")


def main() -> int:
    """解析命令行参数并完成串口下载和文件写入。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="USART2 serial port (115200 8N1)")
    parser.add_argument("--out", type=Path, default=Path("flight-log"))
    parser.add_argument("--chunk-size", type=int, default=128, help="payload bytes per request (1..128)")
    parser.add_argument("--retries", type=int, default=3)
    args = parser.parse_args()
    if not 1 <= args.chunk_size <= 128:
        parser.error("--chunk-size must be between 1 and 128")
    try:
        import serial  # type: ignore[import-not-found]
    except ImportError:
        print("pyserial is required: python -m pip install pyserial", file=sys.stderr)
        return 2
    with serial.Serial(args.port, 115200, timeout=1.0, write_timeout=2.0) as port:
        data, info = download(port, args.chunk_size, args.retries)
    write_outputs(data, info, args.out)
    print(f"saved {info['bytes']} bytes, CRC32 {info['crc32']:08X} to {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
