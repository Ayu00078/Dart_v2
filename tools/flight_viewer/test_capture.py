"""Protocol checks using a simulated serial device."""
from __future__ import annotations

import sys
import types
import unittest
from unittest.mock import patch

from flight_data import HEADER, parse_csv
from serial_capture import capture


def sample_csv(end_count: int = 2) -> str:
    row = [0] * len(HEADER)
    row[HEADER.index("F_flags")] = 4 | 0x88
    row[HEADER.index("kp_roll100")] = 123
    row[HEADER.index("fin1_10")] = -125
    row[HEADER.index("gx10")] = 105
    first = ",".join(map(str, row))
    row[0] = 1
    row[HEADER.index("t_ms")] = 5
    row[HEADER.index("F_flags")] = 5 | 0x88
    second = ",".join(map(str, row))
    return "\r\n".join(["CSV_BEGIN,2,123456", ",".join(HEADER), first, second,
                        f"CSV_END,{end_count}", ""])


class FakeSerial:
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
    def test_valid_csv_and_safe_commands(self):
        with patch.dict(sys.modules, {"serial": types.SimpleNamespace(Serial=FakeSerial)}):
            data, clips = capture("COM_TEST")
        self.assertEqual(len(data.rows), 2)
        self.assertEqual(clips, 0)
        self.assertEqual(len(HEADER), 37)
        self.assertEqual(data.state(data.rows[0]), 4)
        self.assertEqual(data.value(data.rows[0], "kp_roll100"), 1.23)
        self.assertEqual(data.value(data.rows[0], "fin1_10"), -12.5)
        self.assertEqual(data.value(data.rows[0], "gx10"), 10.5)
        self.assertEqual(FakeSerial.last.commands, [b"log info\r\n", b"0\r\n"])

    def test_rejects_damaged_csv(self):
        with self.assertRaisesRegex(ValueError, "首尾不一致"):
            parse_csv(sample_csv(end_count=1))
        with self.assertRaisesRegex(ValueError, "完整结束"):
            parse_csv(sample_csv()[:-2])

    def test_rejects_invalid_packed_state_flags(self):
        damaged = sample_csv().replace(",140,", ",256,", 1)
        with self.assertRaisesRegex(ValueError, "状态标志"):
            parse_csv(damaged)


if __name__ == "__main__":
    unittest.main()
