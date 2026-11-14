#!/usr/bin/env python3
"""Download and decode a frozen DLG2 flight record stream over USART2."""
from __future__ import annotations

import argparse
import csv
import json
import struct
import sys
import time
import zlib
from pathlib import Path

FRAME = struct.Struct("<4sBBHIIHH")
RECORD = struct.Struct("<IHH8h3h3h4H9hH")


def read_line(port, timeout_s: float = 5.0) -> bytes:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        line = port.readline()
        if line.endswith(b"\n"):
            return line
    raise TimeoutError("timed out waiting for a CRLF response")


def parse_frame(frame: bytes, session: int, offset: int) -> bytes:
    if len(frame) < FRAME.size + 4:
        raise ValueError("short DLG2 frame")
    magic, version, kind, header_len, got_session, got_offset, payload_len, reserved = FRAME.unpack_from(frame)
    if (magic, version, kind, header_len, got_session, got_offset, reserved) != (
        b"DLG2", 1, 1, FRAME.size, session, offset, 0
    ):
        raise ValueError("DLG2 header does not match requested session and offset")
    if payload_len > 128 or len(frame) != FRAME.size + payload_len + 4:
        raise ValueError("invalid DLG2 payload length")
    expected_crc = struct.unpack_from("<I", frame, FRAME.size + payload_len)[0]
    if zlib.crc32(frame[: FRAME.size + payload_len]) & 0xFFFFFFFF != expected_crc:
        raise ValueError("DLG2 frame CRC mismatch")
    return frame[FRAME.size : FRAME.size + payload_len]


def download(port, chunk_size: int, retries: int) -> tuple[bytes, dict[str, int]]:
    port.reset_input_buffer()
    port.write(b"log begin\r\n")
    response = read_line(port).decode("ascii", errors="strict").strip()
    fields = response.split()
    if len(fields) != 5 or fields[:2] != ["OK", "LOG"]:
        raise RuntimeError(f"device refused log export: {response}")
    session, total_bytes, package_crc = int(fields[2]), int(fields[3]), int(fields[4], 16)
    if total_bytes % RECORD.size:
        raise ValueError(f"record stream size {total_bytes} is not a multiple of {RECORD.size}")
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
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "flight_log.bin").write_bytes(data)
    with (out_dir / "flight_log.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow([
            "time_us", "imu_sequence_low", "control_dt_us",
            "q_measured_w_q14", "q_measured_x_q14", "q_measured_y_q14", "q_measured_z_q14",
            "q_reference_w_q14", "q_reference_x_q14", "q_reference_y_q14", "q_reference_z_q14",
            "gyro_x_dps", "gyro_y_dps", "gyro_z_dps", "accel_x_mg", "accel_y_mg", "accel_z_mg",
            "pulse_1_us", "pulse_2_us", "pulse_3_us", "pulse_4_us",
            "omega_sp_x_dps", "omega_sp_y_dps", "omega_sp_z_dps",
            "nu_request_x_rad_s2", "nu_request_y_rad_s2", "nu_request_z_rad_s2",
            "nu_applied_model_x_rad_s2", "nu_applied_model_y_rad_s2", "nu_applied_model_z_rad_s2",
            "state_flags",
        ])
        for start in range(0, len(data), RECORD.size):
            row = list(RECORD.unpack_from(data, start))
            for i in (11, 12, 13, 21, 22, 23, 24, 25, 26, 27, 28, 29):
                row[i] /= 10.0
            writer.writerow(row)
    (out_dir / "flight_log_info.json").write_text(json.dumps(info, indent=2) + "\n", encoding="utf-8")


def main() -> int:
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
