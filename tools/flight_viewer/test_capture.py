"""使用假串口覆盖文本协议、旧列名映射、损坏数据和失败重试边界。"""
from __future__ import annotations

import sys
import types
import unittest
from unittest.mock import patch

from flight_data import HEADER, normalized_csv, parse_csv
from serial_capture import capture


def sample_csv(end_count: int = 2) -> str:
    """生成两条记录的最小合法 CSV，包含 F4 起点及缩放字段样例。"""
    row = [0] * len(HEADER)
    row[HEADER.index("time_us")] = 123456
    row[HEADER.index("F_flags")] = 4 | 0x88
    row[HEADER.index("kp_roll100")] = 123
    row[HEADER.index("fin_RU_10")] = -125
    row[HEADER.index("gx10")] = 105
    first = ",".join(map(str, row))
    row[0] = 1
    row[HEADER.index("t_ms")] = 5
    row[HEADER.index("time_us")] = 128456
    row[HEADER.index("F_flags")] = 5 | 0x88
    second = ",".join(map(str, row))
    return "\r\n".join(["CSV_BEGIN,2,123456", ",".join(HEADER), first, second,
                        f"CSV_END,{end_count}", ""])


class FakeSerial:
    """只响应 log info 与 CSV 导出命令的确定性串口替身。"""
    last = None

    def __init__(self, *args, **kwargs):
        self.response = bytearray()
        self.commands = []
        FakeSerial.last = self

    def __enter__(self):
        return self

    def __exit__(self, *_):
        pass

    def reset_input_buffer(self):
        self.response.clear()

    def write(self, data):
        self.commands.append(data)
        if data == b"log info\r\n":
            self.response.extend(b"ms:1 F:6\r\nOK LOG count:2 frozen:1 clips:0\r\n")
        elif data == b"0\r\n":
            self.response.extend(sample_csv().encode("ascii"))
        else:
            raise AssertionError(data)

    def flush(self):
        pass

    def read(self, size):
        if not self.response:
            return b""
        part = self.response[:size]
        del self.response[:size]
        return bytes(part)


class CaptureTests(unittest.TestCase):
    """验证解析结果、位置映射及各种协议错误都不会触发清日志命令。"""
    def test_valid_csv_and_safe_commands(self):
        with patch.dict(sys.modules, {"serial": types.SimpleNamespace(Serial=FakeSerial)}):
            data, clips = capture("COM_TEST")
        self.assertEqual(len(data.rows), 2)
        self.assertEqual(clips, 0)
        self.assertEqual(len(HEADER), 37)
        self.assertEqual(data.state(data.rows[0]), 4)
        self.assertEqual(data.value(data.rows[0], "kp_roll100"), 1.23)
        self.assertEqual(data.value(data.rows[0], "fin_RU_10"), -12.5)
        self.assertEqual(data.value(data.rows[0], "gx10"), 10.5)
        self.assertEqual(FakeSerial.last.commands, [b"log info\r\n", b"0\r\n"])

    def test_legacy_servo_positions_and_original_bytes(self):
        lines = sample_csv().split("\r\n")
        old = "fin1_10,fin2_10,fin3_10,fin4_10,p1_us,p2_us,p3_us,p4_us"
        lines[1] = lines[1].replace("fin_RU_10,fin_LU_10,fin_LD_10,fin_RD_10,p_RU_us,p_LU_us,p_LD_us,p_RD_us", old)
        self.assertIn(old, lines[1])
        row = lines[2].split(",")
        row[25:33] = "10,20,30,40,1611,1622,1633,1644".split(",")
        lines[2] = ",".join(row)
        raw = "\r\n".join(lines)
        data = parse_csv(raw)
        self.assertEqual(data.raw_csv, raw)
        for pos, angle, pulse in [("LU", 2, 1622), ("RU", 1, 1611), ("LD", 3, 1633), ("RD", 4, 1644)]:
            self.assertEqual(data.value(data.rows[0], f"fin_{pos}_10"), angle)
            self.assertEqual(data.rows[0][f"p_{pos}_us"], pulse)
        self.assertIn("p_RU_us,p_LU_us,p_LD_us,p_RD_us", normalized_csv(data))
        with self.assertRaises(ValueError):
            parse_csv(raw.replace("p2_us", "p_LU_us"))

    def test_overload_without_intermediate_flight_row(self):
        lines = sample_csv().split("\r\n")
        last = lines[3].split(",")
        last[HEADER.index("t_ms")] = "80"
        last[HEADER.index("time_us")] = "203456"
        last[HEADER.index("F_flags")] = str(6 | 0xC0)
        last[HEADER.index("error")] = "7"
        lines[3] = ",".join(last)
        data = parse_csv("\r\n".join(lines))
        self.assertEqual([data.state(row) for row in data.rows], [4, 6])
        self.assertEqual(data.rows[-1]["error"], 7)

    def test_rejects_damaged_csv(self):
        with self.assertRaisesRegex(ValueError, "首尾不一致"):
            parse_csv(sample_csv(end_count=1))
        with self.assertRaisesRegex(ValueError, "完整结束"):
            parse_csv(sample_csv()[:-2])

    def test_rejects_invalid_packed_state_flags(self):
        damaged = sample_csv().replace(",140,", ",256,", 1)
        with self.assertRaisesRegex(ValueError, "状态标志"):
            parse_csv(damaged)

    def test_missing_origin_and_duplicate(self):
        with self.assertRaisesRegex(ValueError, 'F4'):
            parse_csv(sample_csv().replace(',140,', ',141,', 1))
        lines = sample_csv().split('\r\n')
        lines[3] = lines[2]
        with self.assertRaisesRegex(ValueError, '序号'):
            parse_csv('\r\n'.join(lines))

    def test_inconsistent_origin(self):
        with self.assertRaisesRegex(ValueError, '起点'):
            parse_csv(sample_csv().replace('CSV_BEGIN,2,123456', 'CSV_BEGIN,2,123457'))

    def test_failure_stages_and_safe_commands(self):
        info = b'OK LOG count:2 frozen:1 clips:0\r\n'
        raw = sample_csv().encode()
        for first, body, reason in [
            (b'', None, '查询.*超时'),
            (info.replace(b'frozen:1', b'frozen:0'), None, '尚未冻结'),
            (info.replace(b'count:2', b'count:0'), None, '空日志'),
            (info, b'ERR NO_FLIGHT\r\n', 'NO_FLIGHT'),
            (info, b'', '起始.*超时'),
            (info, raw[:-4], 'CSV_END.*超时'),
            (info, raw.replace(b'BEGIN,2', b'BEGIN,3'), '记录数发生变化'),
            (info, raw.replace(b'END,2', b'END,1'), '首尾不一致'),
            (info, raw.split(b'CSV_END')[0]+b'CSV_CANCELLED\r\n', 'CSV_CANCELLED'),
        ]:
            class Port(FakeSerial):
                def write(self, cmd):
                    self.commands.append(cmd)
                    self.response.extend({b'log info\r\n': first, b'0\r\n': body}[cmd])
            with self.subTest(reason=reason), patch.dict(sys.modules, {'serial': types.SimpleNamespace(Serial=Port)}), \
                    patch('serial_capture.time.monotonic', side_effect=(i/100 for i in range(5000))):
                with self.assertRaisesRegex((ValueError, RuntimeError, TimeoutError), reason):
                    capture('MOCK')
                self.assertEqual(Port.last.commands, [b'log info\r\n'] + ([] if body is None else [b'0\r\n']))


if __name__ == "__main__":
    unittest.main()
