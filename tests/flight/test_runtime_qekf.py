"""主机侧验证 Dart_v2 的 QEKF 姿态接入与 flight_mode 门控。

编译真实 `Algorithm/attitude.c`、`Algorithm/bit_open/alg_qekf.c` 等与
`Module/imu_task.c`，用假 BMI088/HAL 覆盖：
- QEKF 默认参数/种子/Euler 口径、静态保持、融合/纯预测、IIR 时基、非法输入、
  内部复位拒绝、实例隔离；
- IMU 发射前 flight_mode=0 融合加速度；设置 flight_mode=1（发射触发）后仅陀螺
  预测但保留偏置/协方差；回到 flight_mode=0 后恢复融合。

不烧录、不操作硬件；这些测试只验证主机软件行为。
"""
import pathlib
import shutil
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[2]
QEKF_SOURCES = [
    'Algorithm/attitude.c',
    'Algorithm/bit_open/alg_qekf.c',
    'Algorithm/bit_open/alg_kf.c',
    'Algorithm/bit_open/lib_matrix.c',
    'Algorithm/bit_open/lib_filter.c',
    'Algorithm/bit_open/lib_math.c',
]
COMMON = [
    'gcc', '-std=c99', '-Wall', '-Werror', '-Wno-unused-value',
    '-Wno-error=parentheses', '-include', 'tests/flight/qekf_mock_hal.h',
    '-Itests/flight/runtime_mock', '-ICore/Inc', '-IApp', '-IModule',
    '-IAlgorithm', '-IAlgorithm/bit_open',
]


class QekfHost(unittest.TestCase):
    """编译并运行两个 QEKF 主机测试程序（姿态层与真实 IMU_Task 层）。"""

    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory(prefix='dart-qekf-')
        cls.addClassCleanup(tmp.cleanup)
        cls.tmp = pathlib.Path(tmp.name)
        gcc = shutil.which('gcc')
        if not gcc:
            raise RuntimeError('GCC is required for QEKF host tests')
        cls.attitude_exe = cls._build(
            gcc, 'qekf-attitude.exe',
            ['tests/flight/test_attitude_qekf.c', *QEKF_SOURCES])
        cls.imu_exe = cls._build(
            gcc, 'qekf-imu.exe',
            ['tests/flight/test_imu_flightmode_qekf.c', 'Module/imu_task.c',
             'App/flight_config.c', 'Algorithm/flight_math.c', *QEKF_SOURCES])

    @classmethod
    def _build(cls, gcc, name, sources):
        exe = cls.tmp / name
        built = subprocess.run([gcc, *COMMON[1:], *sources, '-lm', '-o', str(exe)],
                               cwd=ROOT, capture_output=True, text=True)
        if built.returncode != 0:
            raise AssertionError(f"QEKF host compile failed ({name}):\n{built.stdout}{built.stderr}")
        return exe

    def _run(self, exe, *args):
        result = subprocess.run([str(exe), *args], cwd=ROOT, capture_output=True,
                                text=True, timeout=20)
        if result.returncode != 0:
            raise AssertionError(f"QEKF host test failed ({exe.name} {' '.join(args)}):\n"
                                 f"{result.stdout}{result.stderr}")
        return result.stdout

    def test_attitude_qekf_core_and_reset_protection(self):
        """8 组 Attitude/QEKF 主机断言，包含内部复位拒绝与融合/纯预测对照。"""
        output = self._run(self.attitude_exe)
        self.assertIn('QEKF attitude ALL PASS', output)

    def test_imu_prelaunch_fusion_and_flight_mode_gating(self):
        """真实 IMU_Task：发射前融合；flight_mode=1 纯陀螺且保留状态；结束后恢复融合。"""
        prelaunch = self._run(self.imu_exe, 'prelaunch')
        self.assertIn('IMU prelaunch QEKF PASS', prelaunch)
        gated = self._run(self.imu_exe, 'gated')
        self.assertIn('IMU QEKF flight-mode PASS', gated)
        self.assertIn('prelaunch:', gated)
        self.assertIn('gated flight:', gated)
        self.assertIn('recovered:', gated)


if __name__ == '__main__':
    unittest.main()
