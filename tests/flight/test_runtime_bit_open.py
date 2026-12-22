"""主机侧验证当前北理工控制器适配层的输入门控、采样时序与输出稳定性。

Uses the production controller and its imported math sources.
Run with: python -B -m unittest discover -s tests/flight -p 'test_runtime_*.py' -v
"""
import pathlib
import shutil
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[2]

SOURCES = [
    'Algorithm/bit_open_control.c',
    'Algorithm/bit_open/alg_qekf.c',
    'Algorithm/bit_open/alg_kf.c',
    'Algorithm/bit_open/alg_ballistic_solution.c',
    'Algorithm/bit_open/wing.c',
    'Algorithm/bit_open/alg_pid.c',

    'Algorithm/bit_open/lib_matrix.c',
    'Algorithm/bit_open/lib_math.c',
    'Algorithm/bit_open/lib_filter.c',
    'Algorithm/bit_open/bit_open_compat.c',
    'Algorithm/flight_math.c',

]

C_TEST = r'''
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "bit_open_control.h"
#include "wing.h"

static void prepare(BitOpenControl *c,IMU_Sample *s)
{
  /* 初始化控制器并构造启动前稳定样本，使后续更新从有效姿态进入。 */
  int i;
  assert(BitOpenControl_Init(c));
  memset(s,0,sizeof(*s)); s->q_nb.w=1.0f; s->dt_s=0.001f;
  s->flags=IMU_FLAG_VALID|IMU_FLAG_CALIBRATED; s->accel_mps2.z=9.80665f;
  for(i=0;i<3;i++)
  { s->sequence=(uint32_t)i+1U; s->time_us=600000U*(uint32_t)i; BitOpenControl_ObservePrelaunch(c,s); }
  s->sequence=4U; s->time_us=1800000U;
  {
    float out[4];
    assert(BitOpenControl_Update(c,s,150U,1U,out));
  }
  s->sequence=5U; s->time_us=1801000U; s->gyro_rps.y=0.5f;
}

static float serial_roll_after(float roll_deg)
{
  /* 直接给入与 USART2 同源的姿态四元数，验证控制器读取的角度正负。 */
  BitOpenControl c; IMU_Sample s; BitOpenControlLog log;
  float out[4];
  prepare(&c,&s);
  {
    float half=roll_deg*0.0174532925199433f*0.5f;
    s.q_nb.w=cosf(half); s.q_nb.x=sinf(half); s.q_nb.y=0.0f; s.q_nb.z=0.0f;
  }
  assert(BitOpenControl_Update(&c,&s,155U,1U,out)==1U);
  BitOpenControl_GetLogData(&c,&log);
  return log.measured_deg[0];
}

int main(void)
{
  /* 用户已确认的单轴混控符号：正角代表尾翼逆时针偏转。 */
  {
    wing_typedef wing;
    wing_init_decode_function();
    wing_set_alpha(&wing, 0.0f, 1.0f, 0.0f);
    assert(wing.angle[SERVO_RIGHT_UP] < 0.0f && wing.angle[SERVO_LEFT_UP] > 0.0f &&
           wing.angle[SERVO_LEFT_DOWN] > 0.0f && wing.angle[SERVO_RIGHT_DOWN] < 0.0f);
    wing_set_alpha(&wing, 1.0f, 0.0f, 0.0f);
    assert(wing.angle[SERVO_RIGHT_UP] < 0.0f && wing.angle[SERVO_LEFT_UP] < 0.0f &&
           wing.angle[SERVO_LEFT_DOWN] > 0.0f && wing.angle[SERVO_RIGHT_DOWN] > 0.0f);
    wing_set_alpha(&wing, 0.0f, 0.0f, 1.0f);
    assert(wing.angle[SERVO_RIGHT_UP] > 0.0f && wing.angle[SERVO_LEFT_UP] > 0.0f &&
           wing.angle[SERVO_LEFT_DOWN] > 0.0f && wing.angle[SERVO_RIGHT_DOWN] > 0.0f);
  }
  /* 重复序号、异常 dt、无效标志均应拒绝，且不能覆盖调用者已有舵机帧。 */
  BitOpenControl c; IMU_Sample s; float out[4],saved[4];
  prepare(&c,&s);
  assert(BitOpenControl_Update(&c,&s,155U,1U,out)==1U);
  assert(fabsf(out[SERVO_RIGHT_UP])>1.0e-4f);
  memcpy(saved,out,sizeof(saved));
  /* 相同 IMU 序号不是新样本：拒绝更新并原样保留上一帧控制输出。 */
  /* 重复序号不代表新样本：应拒绝更新，并保留调用方上一帧输出，
     不能把输出覆盖成舵机中位帧。 */
  assert(BitOpenControl_Update(&c,&s,160U,1U,out)==0U);
  assert(memcmp(saved,out,sizeof(saved))==0);
  /* 无效采样间隔直接拒绝，不用固定 1 ms 悄悄替代实际时间信息。 */
  /* 无效采样间隔应被拒绝，不能悄悄替换成固定的 1 ms。 */
  s.sequence=6U; s.dt_s=0.0f;
  assert(BitOpenControl_Update(&c,&s,165U,1U,out)==0U);
  s.sequence=7U; s.dt_s=0.020f;
  assert(BitOpenControl_Update(&c,&s,170U,1U,out)==0U);
  s.sequence=8U; s.flags=0U; s.dt_s=0.001f;
  assert(BitOpenControl_Update(&c,&s,175U,1U,out)==0U);
  /* 控制日志应直接采用用户已确认的串口同源 Roll 符号。 */
  {
    float a=serial_roll_after(6.0f),b=serial_roll_after(-6.0f);
    assert(a > 5.9f && a < 6.1f);
    assert(b < -5.9f && b > -6.1f);
  }
  return 0;
}
'''


class BitOpenControlHost(unittest.TestCase):
    """编译生产算法源文件，再运行 C 断言检查控制适配层行为。"""
    def test_duplicate_sample_invalid_dt_and_real_dt(self):
        gcc = shutil.which('gcc')
        self.assertIsNotNone(gcc, 'GCC is required for host controller tests')
        with tempfile.TemporaryDirectory(prefix='dart-bitopen-') as tmp:
            cfile = pathlib.Path(tmp) / 'bitopen.c'
            exe = pathlib.Path(tmp) / 'bitopen.exe'
            cfile.write_text(C_TEST, encoding='utf-8')
            command = [gcc, '-std=c99', '-I' + tmp, '-ICore/Inc', '-IApp', '-IService', '-IModule', '-IAlgorithm', '-IAlgorithm/bit_open',
                       str(cfile), *SOURCES, '-lm', '-o', str(exe)]
            built = subprocess.run(command, cwd=ROOT, capture_output=True, text=True)
            self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
            result = subprocess.run([str(exe)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)


if __name__ == '__main__':
    unittest.main()
