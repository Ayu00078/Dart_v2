"""在假 HAL 上运行生产启动、回调、命令解析、飞行状态机和 CSV 任务。"""
import csv
import json
import pathlib
import re
import sys
import types
from datetime import datetime
from unittest.mock import patch
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools/flight_viewer'))
from flight_data import parse_csv, STATES, PULSE_FIELDS
from serial_capture import capture
from test_capture import FakeSerial


def debug(line):
    """校验调试遥测的整行字段格式，返回便于断言的键值字典。"""
    if not re.fullmatch(rb'ms:\d+ F:\d+ I:\d+ e:\d+ R:-?\d+ P:-?\d+ Y:-?\d+ '
                        rb'Xdeg:-?\d+\.\d Ydeg:-?\d+\.\d Zdeg:-?\d+\.\d '
                        rb'A:\d+ G:\d+ C:\d+ T:\d+ V:\d+ B:\d+ S:\d+ U:\d+ O:\d+ E:\d+ key[01]\r\n', line):
        raise ValueError('incomplete debug line')
    return dict(token.split(':') for token in line.decode().split()[:-1])


def servo_centers():
    """读取调参头中四路默认中点，避免在测试里再硬编码一份 1620。"""
    text = (ROOT / 'Module/servo_limits.h').read_text(encoding='utf-8')
    centers = []
    for position in ('RU', 'LU', 'LD', 'RD'):
        match = re.search(r'#define\s+SERVO_PWM_%s_CENTER_US\s+(\d+)U' % position, text)
        if not match:
            raise AssertionError('missing center macro for ' + position)
        centers.append(int(match.group(1)))
    return centers


class Integration(unittest.TestCase):
    """构建真实应用模块，并通过虚拟串口/定时器覆盖端到端行为。"""
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory(prefix='dart-integration-')
        cls.addClassCleanup(tmp.cleanup)
        directory = pathlib.Path(tmp.name)
        cls.exe = directory / 'runtime.exe'
        subprocess.run(['gcc', '-std=c99', '-I'+tmp.name, '-Itests/flight/runtime_mock',
                        '-ICore/Inc', '-IApp', '-IService', '-IModule', '-IAlgorithm', 'tests/flight/runtime_mock/scenarios.c',
                        'App/flight_config.c', 'Algorithm/flight_math.c', 'Module/servo_control.c',
                        'Service/flight_log.c', 'Service/flight_log_csv.c', '-lm', '-o', str(cls.exe)],
                       cwd=ROOT, check=True)

    def run_case(self, mode):
        """运行单个 C 场景，失败时附带 stderr 供定位断言现场。"""
        result = subprocess.run([str(self.exe), mode], capture_output=True, timeout=5)
        self.assertEqual(result.returncode, 0, result.stderr.decode(errors='replace'))
        return result.stdout

    def test_boot_and_stop(self):
        """覆盖启动成功/各阶段失败、自动布防、故障、关机与安全停止。"""
        for mode in ('status manual bench_pulses uncalibrated auto cancel fault shutdown '
                     'p1 p2 p3 p4 p5 p6 p7 p8 p9 overload history').split():
            with self.subTest(mode=mode):
                self.run_case(mode)

    def test_commands_and_recovery(self):
        """覆盖命令行错误恢复、日志清除边界、UART 错误和 tick 回绕。"""
        for mode in '40 41 50 51 bench clear0 clear1 rx tx overflow wrap'.split():
            with self.subTest(mode=mode):
                self.run_case(mode)

    def test_position_commands_preserve_named_pin_mapping_in_log(self):
        """确认 LU/RU/LD/RD 命令最终写入对应日志槽位而非旧数字序号。"""
        data = parse_csv(self.run_case('map').decode('ascii'))
        ru, lu, ld, rd = servo_centers()
        self.assertEqual([data.rows[0][key] for key in PULSE_FIELDS], [ru+22, lu+11, ld+33, rd+44])

    def test_display_and_faults(self):
        """核对状态遥测字段、角度显示、故障结束记录和舵机中位/零输出。"""
        status, *lines, body = self.run_case('display').split(b'\r\n', 4)
        self.assertIn(b'state:6 error:7', status)
        expected = [(-12.5, 37.5, -9.5), (0, 0, 0), (12.5, -37.5, 9.5)]
        for line, angles in zip(lines, expected, strict=True):
            fields = debug(line+b'\r\n')
            # Y 是偏航的十分之一度整数，Ydeg 是俯仰的十进制度，两者不能按首字母配对。
            self.assertEqual(tuple(int(fields[k])/10 for k in ('R', 'P', 'Y')), angles)
            self.assertEqual(tuple(float(fields[k]) for k in ('Xdeg', 'Ydeg', 'Zdeg')), angles)
            self.assertEqual((fields['F'], fields['e']), ('6', '1'))
            with self.assertRaises(ValueError):
                debug(line[:-6]+b'\r\n')
        for stream, pulse in [(body, [0, 0, 0, 0]), (self.run_case('overload'), servo_centers())]:
            data = parse_csv(stream.decode())
            for row in data.rows[-2:]:
                self.assertEqual((data.state(row), row['error']), (6, 7))
                self.assertEqual([row[key] for key in PULSE_FIELDS], pulse)

    def test_firmware_to_disk(self):
        """把固件导出的 CSV 经过串口采集器和 GUI 保存流程写入临时目录核验。"""
        import app
        for mode, times, clip in [('direct', [-25, 0, 0, 499], 0),
                                  ('missing', [-25, 0, 25, *range(80, 581, 25)], 1)]:
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as tmp:
                info, raw = self.run_case(mode).split(b'\r\n', 1)
                self.assertEqual(info, f'OK LOG count:{len(times)} frozen:1 clips:{clip}'.encode())
                self.assertEqual(raw.count(b'\r\n'), len(times)+3)
                data = parse_csv(raw.decode('ascii'))
                self.assertEqual(len(data.rows), len(times))
                for i, (row, ms) in enumerate(zip(data.rows, times)):
                    state = 3 if not i else 4 if i==1 or (clip and ms==25) else 6
                    pulse = [0, 0, 0, 0] if state==6 else servo_centers()
                    self.assertEqual((row['i'], row['time_us'], row['t_ms']), (i, 1000000+ms*1000, ms))
                    self.assertEqual(row['F_flags'], state | (64 if i else 8))
                    self.assertEqual(row['error'], 7 if clip and state==6 else 0)
                    self.assertEqual([row[key] for key in PULSE_FIELDS], pulse)
                class Port(FakeSerial):
                    def write(self, cmd):
                        self.commands.append(cmd)
                        self.response.extend({b'log info\r\n': info+b'\r\n', b'0\r\n': raw}[cmd])
                with patch.dict(sys.modules, {'serial': types.SimpleNamespace(Serial=Port)}):
                    for _ in range(2):
                        saved, clips = capture('MOCK')
                        self.assertEqual((saved, clips), (data, clip))
                        self.assertEqual(Port.last.commands, [b'log info\r\n', b'0\r\n'])
                root = pathlib.Path(tmp)
                with patch.object(app, 'SAVE_ROOT', root), patch.object(app, 'datetime') as clock:
                    clock.now.return_value = datetime(2026,12,18)
                    first = app.save_flight(saved, clips, 'MOCK')
                    second = app.save_flight(saved, clips, 'MOCK')
                    self.assertNotEqual(first, second)
                    with patch.object(pathlib.Path, 'write_text', side_effect=OSError('disk full')):
                        with self.assertRaises(OSError):
                            app.save_flight(saved, clips, 'MOCK')
                    self.assertEqual(set(root.iterdir()), {first, second})
                    for folder in (first, second):
                        self.assertEqual((folder/'flight_raw.csv').read_bytes(), raw)
                        meta = json.loads((folder/'metadata.json').read_text(encoding='utf8'))
                        self.assertEqual((meta['count'],meta['clips'],meta['launch_guard_first_time_us']),
                                         (len(times), clip, 1000000))
                        with (folder/'flight_normalized.csv').open(encoding='utf-8-sig', newline='') as f:
                            rows = list(csv.DictReader(f))
                        self.assertEqual([float(r['time_s']) for r in rows], [ms/1000 for ms in times])
                        self.assertEqual([r['state'] for r in rows], [STATES[data.state(r)] for r in data.rows])
