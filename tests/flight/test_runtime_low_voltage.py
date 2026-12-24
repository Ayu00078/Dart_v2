"""主机侧验证主工程低电压保护状态机（真实 power.c / buzzer.c）。

每个模式在独立进程中运行，覆盖：
- 严格 <7000 mV 阈值、单次触发、单声 150 ms、PB0 锁存；
- 连续低 6 s 四声（150 ms 响/150 ms 停）、打断重计、只成功响一次；
- ADC 读取失败/状态进入 LAUNCH_GUARD/FLIGHT 时清除连续低计时、回来立即重采；
- 低电压提示优先于布防双响。

不烧录、不操作硬件；测试用脚本替身替代电池 ADC。
"""
import pathlib
import shutil
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[2]
MODES = (
    'high', 'single', 'four', 'interrupted', 'read_fail', 'fail_first',
    'state_restart', 'excluded', 'arm_priority',
)


class LowVoltageHost(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory(prefix='dart-lowbat-')
        cls.addClassCleanup(tmp.cleanup)
        cls.tmp = pathlib.Path(tmp.name)
        gcc = shutil.which('gcc')
        if not gcc:
            raise RuntimeError('GCC is required for low-voltage host tests')
        cls.exe = cls.tmp / 'low-voltage.exe'
        built = subprocess.run([
            gcc, '-std=c99', '-Wall', '-Werror', '-Wno-error=parentheses',
            '-include', 'tests/flight/low_voltage_mock_hal.h',
            '-Itests/flight/runtime_mock', '-ICore/Inc', '-IService', '-IModule',
            'tests/flight/test_low_voltage.c', 'Service/power.c', 'Module/buzzer.c',
            '-lm', '-o', str(cls.exe),
        ], cwd=ROOT, capture_output=True, text=True)
        if built.returncode != 0:
            raise AssertionError(f"low-voltage host compile failed:\n{built.stdout}{built.stderr}")
        cls.app_exe = cls.tmp / 'low-voltage-app.exe'
        built = subprocess.run([
            gcc, '-std=c99', '-Wall', '-Werror', '-Wno-error=parentheses',
            '-include', 'tests/flight/low_voltage_mock_hal.h',
            '-Itests/flight/runtime_mock', '-ICore/Inc', '-IApp', '-IService', '-IModule', '-IAlgorithm',
            'tests/flight/test_low_voltage_app.c', 'App/dart_app.c',
            'Service/power.c', 'Module/buzzer.c', '-lm', '-o', str(cls.app_exe),
        ], cwd=ROOT, capture_output=True, text=True)
        if built.returncode != 0:
            raise AssertionError(f"low-voltage app host compile failed:\n{built.stdout}{built.stderr}")

    def test_low_voltage_contract_modes(self):
        for mode in MODES:
            with self.subTest(mode=mode):
                result = subprocess.run([str(self.exe), mode], cwd=ROOT,
                                        capture_output=True, text=True, timeout=20)
                if result.returncode != 0:
                    raise AssertionError(f"low-voltage mode failed: {mode}\n"
                                         f"{result.stdout}{result.stderr}")
                self.assertIn(f'low-voltage PASS: {mode}', result.stdout)

    def test_dart_app_run_once_monitoring_states_and_beep(self):
        result = subprocess.run([str(self.app_exe)], cwd=ROOT, capture_output=True,
                                text=True, timeout=20)
        if result.returncode != 0:
            raise AssertionError(f"low-voltage app test failed:\n{result.stdout}{result.stderr}")
        self.assertIn('low-voltage app PASS', result.stdout)


if __name__ == '__main__':
    unittest.main()
