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
    'App/flight_config.c',
    'Module/servo_control.c',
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
#include <stdlib.h>
#include <string.h>
#include "bit_open_control.h"
#include "flight_config.h"
#include "servo_control.h"
#include "wing.h"

TIM_HandleTypeDef htim2,htim3;
void mock_compare(TIM_HandleTypeDef *t,int ch,unsigned v) { t->compare[ch]=v; }
uint32_t HAL_GetTick(void) { return 0U; }
int HAL_TIM_PWM_Start(TIM_HandleTypeDef *t,int ch) { return HAL_OK; }
int HAL_TIM_PWM_Stop(TIM_HandleTypeDef *t,int ch) { return HAL_OK; }
int HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *t) { return HAL_OK; }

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
    assert(BitOpenControl_Update(c,s,150U,0.005f,1U,out));
  }
  s->sequence=5U; s->time_us=1801000U;
}

static void check_axis(int axis,int sign)
{
  /* 正控制分量的期望符号。列按日志槽位，行按串口 R/P/Y。 */
  static const int expected[3][4]={
    /* RU  LU  LD  RD */
    {   1,  1,  1,  1 },
    {   1, -1, -1,  1 },
    {  -1, -1,  1,  1 }
  };
  BitOpenControl c; IMU_Sample s; BitOpenControlLog log;
  FlightConfig cfg; float out[SERVO_COUNT]; int i;
  float half=-sign*6.0f*0.0174532925199433f*0.5f;
  assert(axis>=0 && axis<3 && (sign==1 || sign==-1));
  FlightConfig_LoadExample(&cfg);
  ServoControl_Init(&cfg.servo);
  prepare(&c,&s);
  /* 目标为零，实际角反号，零角速度，排除角速度反馈对纠偏方向的影响。 */
  s.q_nb.w=cosf(half);
  if(axis==0) s.q_nb.x=sinf(half);
  if(axis==1) s.q_nb.y=sinf(half);
  if(axis==2) s.q_nb.z=sinf(half);
  /* 阶段边界由生产宏决定：边界值仍属 Stage1，越过 1 ms 才进入 Stage2。 */
  assert(BitOpenControl_Update(&c,&s,BIT_STAGE1_TO_STAGE2_MS,0.005f,1U,out));
  assert(c.phase==BIT_OPEN_PHASE_STAGE1);
  BitOpenControl_GetLogData(&c,&log);
  assert(fabsf(log.measured_deg[axis]+sign*6.0f)<0.01f);
  assert(fabsf(log.error_deg[axis]-sign*6.0f)<0.01f);
  assert(log.output[axis]*sign>0.0f);
  assert(ServoControl_Publish(out));
  ServoControl_OnFrameStart();
  const unsigned compare[]={htim3.compare[TIM_CHANNEL_1],htim2.compare[TIM_CHANNEL_2],
                            htim2.compare[TIM_CHANNEL_1],htim3.compare[TIM_CHANNEL_2]};
  for(i=0;i<SERVO_COUNT;i++) {
    int direction=expected[axis][i]*sign;
    assert(c.fin_deg[i]*direction>0.0f && out[i]*direction>0.0f);
    assert(((int)compare[i]-(int)(cfg.servo.trim_us[i]+0.5f))*direction>0);
  }

  /* 超过切换边界后仅 Pitch 退出角度环；静态偏差仍记录，但不再驱动尾翼。 */
  s.sequence++;
  assert(BitOpenControl_Update(&c,&s,BIT_STAGE1_TO_STAGE2_MS+1U,0.005f,1U,out));
  assert(c.phase==BIT_OPEN_PHASE_STAGE2);
  BitOpenControl_GetLogData(&c,&log);
  assert(fabsf(log.error_deg[axis]-sign*6.0f)<0.01f);
  for(i=0;i<SERVO_COUNT;i++) {
    if(axis==1) assert(log.output[1]==0.0f && out[i]==0.0f);
    else assert(out[i]*expected[axis][i]*sign>0.0f);
  }
  if(axis==1) {
    s.sequence++; s.gyro_rps.y=sign*0.1f;
    assert(BitOpenControl_Update(&c,&s,BIT_STAGE1_TO_STAGE2_MS+2U,0.005f,1U,out));
    for(i=0;i<SERVO_COUNT;i++) assert(out[i]*expected[axis][i]*sign<0.0f);
  }
}

static void check_configured_chain(void)
{
  BitOpenControl c; IMU_Sample s; BitOpenControlLog log; float out[4];
  const float rate=0.25f/57.295779513f;
  int i;
  /* prepare() 在 150 ms 已捕获零姿态目标并完成一次全零输入更新。 */
  prepare(&c,&s);
  s.gyro_rps.y=rate; s.gyro_rps.z=rate;
  /* 前三步都必须在 Stage1 内取样；以生产切换宏为基准，调参后测试同步生效。 */
  assert(BitOpenControl_Update(&c,&s,BIT_STAGE1_TO_STAGE2_MS,0.005f,0U,out));
  BitOpenControl_GetLogData(&c,&log);
  assert(log.pid_dt_s==0.005f);
  assert(fabsf(log.kp[1]-0.2f)<1e-6f && fabsf(log.kp[2]-0.2f)<1e-6f);
  /* fc=80 at dt=5 ms -> filtered 0.25*2/7 dps; Kp=0.2, Kd table x0.2:
     P=-0.01428571, D=-0.00057143 -> pitch/yaw -0.01485714. */
  assert(fabsf(log.output[1]+0.01485714f)<1e-5f);
  assert(fabsf(log.output[2]+0.01485714f)<1e-5f);
  /* 第二步换 10 ms 步长：PID dt 与 LPF/D 滤波器共用本次 dt。 */
  ++s.sequence;
  assert(BitOpenControl_Update(&c,&s,BIT_STAGE1_TO_STAGE2_MS,0.01f,0U,out));
  BitOpenControl_GetLogData(&c,&log);
  assert(log.pid_dt_s==0.01f);
  /* 跳过门控可使下一次有效间隔超过 20 ms；与已验证实现一致不设上限。 */
  ++s.sequence;
  assert(BitOpenControl_Update(&c,&s,BIT_STAGE1_TO_STAGE2_MS,0.026f,0U,out));
  BitOpenControl_GetLogData(&c,&log);
  assert(log.pid_dt_s==0.026f);
  /* 控制步长本身非法必须拒绝，不静默替换为固定 1 ms。 */
  ++s.sequence;
  assert(!BitOpenControl_Update(&c,&s,BIT_STAGE1_TO_STAGE2_MS+1U,NAN,0U,out));
  ++s.sequence;
  assert(!BitOpenControl_Update(&c,&s,BIT_STAGE1_TO_STAGE2_MS+1U,0.0f,0U,out));
  /* Reset 清空 PID 误差、D 滤波与反馈低通历史：重新零输入时输出严格为 0。 */
  BitOpenControl_Reset(&c);
  memset(&s,0,sizeof(s));
  s.q_nb.w=1.0f; s.dt_s=0.001f; s.flags=IMU_FLAG_VALID|IMU_FLAG_CALIBRATED; s.accel_mps2.z=9.80665f;
  for(i=0;i<3;i++)
  { s.sequence=(uint32_t)i+1U; s.time_us=600000U*(uint32_t)i; BitOpenControl_ObservePrelaunch(&c,&s); }
  s.sequence=4U; s.time_us=1800000U;
  assert(BitOpenControl_Update(&c,&s,150U,0.005f,1U,out));
  BitOpenControl_GetLogData(&c,&log);
  for(i=0;i<3;i++) assert(log.output[i]==0.0f);
}

int main(int argc,char **argv)
{
  if(argc==3) { check_axis(atoi(argv[1]),atoi(argv[2])); return 0; }
  check_configured_chain();
  /* 等量正 Pitch 和正 Yaw 应在 RU/LD 相消，在 LU/RD 叠加。 */
  {
    wing_typedef wing;
    wing_init_decode_function();
    wing_set_alpha(&wing, 1.0f, 1.0f, 0.0f);
    assert(wing.angle[SERVO_RIGHT_UP]==0.0f && wing.angle[SERVO_LEFT_DOWN]==0.0f);
    assert(wing.angle[SERVO_LEFT_UP]<0.0f && wing.angle[SERVO_RIGHT_DOWN]>0.0f);
  }
  /* 重复序号、异常 dt、无效标志均应拒绝，且不能覆盖调用者已有舵机帧。 */
  BitOpenControl c; IMU_Sample s; float out[4],saved[4];
  prepare(&c,&s);
  s.gyro_rps.y=0.5f;
  assert(BitOpenControl_Update(&c,&s,155U,0.005f,1U,out)==1U);
  assert(fabsf(out[SERVO_RIGHT_UP])>1.0e-4f);
  memcpy(saved,out,sizeof(saved));
  /* 相同 IMU 序号不是新样本：拒绝更新并原样保留上一帧控制输出。 */
  /* 重复序号不代表新样本：应拒绝更新，并保留调用方上一帧输出，
     不能把输出覆盖成舵机中位帧。 */
  assert(BitOpenControl_Update(&c,&s,160U,0.005f,1U,out)==0U);
  assert(memcmp(saved,out,sizeof(saved))==0);
  /* 无效采样间隔直接拒绝，不用固定 1 ms 悄悄替代实际时间信息。 */
  /* 无效采样间隔应被拒绝，不能悄悄替换成固定的 1 ms。 */
  s.sequence=6U; s.dt_s=0.0f;
  assert(BitOpenControl_Update(&c,&s,165U,0.005f,1U,out)==0U);
  s.sequence=7U; s.dt_s=0.020f;
  assert(BitOpenControl_Update(&c,&s,170U,0.005f,1U,out)==0U);
  s.sequence=8U; s.flags=0U; s.dt_s=0.001f;
  assert(BitOpenControl_Update(&c,&s,175U,0.005f,1U,out)==0U);
  return 0;
}
'''


class BitOpenControlHost(unittest.TestCase):
    """编译生产算法源文件，再运行 C 断言检查控制适配层行为。"""
    @classmethod
    def setUpClass(cls):
        gcc = shutil.which('gcc')
        if not gcc:
            raise RuntimeError('GCC is required for host controller tests')
        tmp = tempfile.TemporaryDirectory(prefix='dart-bitopen-')
        cls.addClassCleanup(tmp.cleanup)
        cfile = pathlib.Path(tmp.name) / 'bitopen.c'
        cls.exe = pathlib.Path(tmp.name) / 'bitopen.exe'
        cfile.write_text(C_TEST, encoding='utf-8')
        command = [gcc, '-std=c99', '-Itests/flight/runtime_mock', '-ICore/Inc', '-IApp',
                   '-IService', '-IModule', '-IAlgorithm', '-IAlgorithm/bit_open',
                   str(cfile), *SOURCES, '-lm', '-o', str(cls.exe)]
        subprocess.run(command, cwd=ROOT, check=True)

    def run_case(self, *args):
        result = subprocess.run([str(self.exe), *args], capture_output=True, text=True, timeout=5)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_axis_signs_pwm_and_pitch_stage_transition(self):
        # 每个方向在独立进程中从零状态起步，避免静态 PID 历史串扰。
        for axis, name in enumerate(('Roll', 'Pitch', 'Yaw')):
            for sign in (-1, 1):
                with self.subTest(axis=name, sign=sign):
                    self.run_case(str(axis), str(sign))

    def test_mixed_axes_and_sample_validation(self):
        self.run_case()


if __name__ == '__main__':
    unittest.main()
