"""用假外设对生产飞行函数做主机故障注入，验证恢复、停机和日志连续性。

Run: python -m unittest discover -s tests/flight -p 'test_runtime_*.py' -v
"""
import pathlib
import re
import shutil
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[2]


def function(source, name):
    """从 C 源码提取单个函数体，供小型主机测试单独链接。"""
    match = re.search(r'^(?:static )?(?:void|uint8_t|int16_t) ' + name +
                      r'\([^;]*?\)\s*\{', source, re.M)
    if not match:
        raise AssertionError(name)
    start, pos, depth = match.start(), match.end(), 1
    while depth:
        depth += (source[pos] == '{') - (source[pos] == '}')
        pos += 1
    return source[start:pos] + '\n'


PREAMBLE = r'''
#include <assert.h>
#include <math.h>
#include <string.h>
#include "flight_log.h"
#include "flight_math.h"
#include "flight_config.h"
#include "bit_open_control.h"
#include "imu_task.h"
#include "servo_control.h"
#include "buzzer.h"
#include "openmv_task.h"
static IMU_Status status;
static IMU_Sample input;
HostDwt host_dwt;
static uint8_t available=1U, fail_update, fail_publish, fail_stop;
static uint32_t stops,updates,publishes;
static uint32_t preset_publishes, preset_pulses[4];
static uint8_t preset_publish_fail;
static uint8_t imu_flight;
static float published[4];
static float test_dt;
uint32_t HAL_GetTick(void) { return 0; }
void Error_Handler(void) { assert(0); }
void Buzzer_Arm(uint32_t now) {}
void Buzzer_CancelArm(void) {}
uint8_t IMU_SetInstallMatrix(const float m[3][3]) { return 1; }
void ServoControl_Init(const ServoConfig *cfg) {}
uint8_t ServoControl_Start(void) { return 1; }
uint8_t ServoControl_SetPulse(ServoPosition p,uint16_t us) { return 0; }
void BitOpenControl_Reset(BitOpenControl *c) {}
uint8_t BitOpenControl_Init(BitOpenControl *c) { return 1; }
uint8_t Console_Send(const uint8_t *data,uint16_t length) { return 1; }
uint8_t LogExport_Active(void) { return 0; }
const OpenMV_Status *OpenMV_GetStatus(void) { return 0; }
int HAL_GPIO_ReadPin(int port, int pin) { return 0; }
const IMU_Status *IMU_GetStatus(void) { return &status; }
uint8_t IMU_CopyLatest(IMU_Sample *s) { if(!available)return 0; *s=input; return 1; }
void IMU_SetFlightMode(uint8_t enabled) { imu_flight=enabled; }
uint8_t ServoControl_Stop(void) { stops++; return !fail_stop; }
uint8_t ServoControl_Publish(const float f[4])
{ if(fail_publish)return 0; memcpy(published,f,sizeof(published)); publishes++; return 1; }
uint8_t ServoControl_PublishPulseUS(const uint32_t p[4])
{
  unsigned i; if(preset_publish_fail)return 0U;
  for(i=0;i<4;i++) preset_pulses[i]=p[i];
  preset_publishes++; return 1U;
}
void ServoControl_GetApplied(uint16_t p[4],uint32_t *s,uint32_t *t)
{ unsigned i; for(i=0;i<4;i++)p[i]=(stops&&!fail_stop)?0:1700; if(s)*s=1; if(t)*t=0; }
void BitOpenControl_ObservePrelaunch(BitOpenControl *c,const IMU_Sample *s) {(void)c;(void)s;}
uint8_t BitOpenControl_Update(BitOpenControl *c,const IMU_Sample *s,
                             uint32_t elapsed,float dt,uint8_t weightless,float f[4])
{
  unsigned i; (void)s;(void)elapsed;(void)weightless; updates++; test_dt=dt;
  if(fail_update)return 0;
  for(i=0;i<4;i++) { f[i]=0.1f; c->fin_deg[i]=5.729578f; }
  return 1;
}
void BitOpenControl_GetLogData(const BitOpenControl *c,BitOpenControlLog *d)
{ (void)c; memset(d,0,sizeof(*d)); }
'''

SCENARIOS = r'''
static void run_at(uint32_t t) { host_dwt.CYCCNT = t * 100000U; Flight_Run(t); }
#define Flight_Run(t) run_at(t)
static void reset(void)
{
  /* 每个子场景都从一致的飞行状态、IMU 样本和舵机状态开始。 */
  FlightLog_Init(); FlightLog_Trigger();
  pwm_state=PWM_STARTED; tail_active=0;
  memset(&input,0,sizeof(input)); memset(&bit_open_control,0,sizeof(bit_open_control));
  memset(previous_fin,0,sizeof(previous_fin));
  status.state=IMU_STATE_RUNNING; status.error=BMI088_OK; status.accel_overload=0;
  input.flags=IMU_FLAG_VALID|IMU_FLAG_CALIBRATED; input.dt_s=0.001f;
  input.q_nb.w=1.0f; input.sequence=1;
  flight_state=FLIGHT_STATE_FLIGHT; flight_error=FLIGHT_ERROR_NONE;
  launch_tick=1000; launch_time_us=1000000;
  log_tick=1000; last_control_tick=1000; last_sample_tick=1000;
  last_imu_sequence=last_log_sequence=0; control_valid=0;
  control_clock_valid=0; last_control_cycles=0;
  stops=updates=publishes=preset_publishes=0; available=1; fail_update=fail_publish=fail_stop=0;
  preset_publish_fail=0U; imu_flight=1;
}
int main(void)
{
  /* 覆盖发射保护、超载去重、IMU 中断恢复、故障保持、停机和日志尾段。 */
  FlightLogRecord r; uint32_t t; uint16_t n;
  /* F3 初始姿态：提交成功才进入 WAIT_LAUNCH 并整帧传入四个宏值；失败留在 BENCH。 */
  reset(); FlightLog_Init(); FlightConfig_LoadExample(&flight_config);
  flight_state=FLIGHT_STATE_BENCH; flight_error=FLIGHT_ERROR_NONE;
  pwm_state=PWM_STARTED; auto_arm_attempted=0U; preset_publish_fail=1U;
  assert(!Flight_Arm(1000));
  assert(flight_state==FLIGHT_STATE_BENCH && !auto_arm_attempted && preset_publishes==0U);
  assert(flight_error==FLIGHT_ERROR_NONE && pwm_state==PWM_STARTED);
  preset_publish_fail=0U;
  assert(Flight_Arm(1000));
  assert(flight_state==FLIGHT_STATE_WAIT_LAUNCH && auto_arm_attempted && preset_publishes==1U);
  assert(preset_pulses[SERVO_RIGHT_UP]==SERVO_F3_RU_PULSE_US);
  assert(preset_pulses[SERVO_LEFT_UP]==SERVO_F3_LU_PULSE_US);
  assert(preset_pulses[SERVO_LEFT_DOWN]==SERVO_F3_LD_PULSE_US);
  assert(preset_pulses[SERVO_RIGHT_DOWN]==SERVO_F3_RD_PULSE_US);
  /* 还原本测试加载的默认配置，不改变后续自动布防用例的初始条件。 */
  memset(&flight_config,0,sizeof(flight_config)); auto_arm_attempted=0U;
  reset(); flight_state=FLIGHT_STATE_BENCH; imu_ready_tick=1000;
  /* 自动布防计时边界：3999 ms 不触发，达到 4000 ms 才尝试。 */
  Flight_Run(3999); assert(!auto_arm_attempted);
  Flight_Run(4000); assert(auto_arm_attempted);
  /* 发射保护边界只接受新鲜超载事件，不能重复使用先前的旧超载标志。 */
  reset(); flight_state=FLIGHT_STATE_LAUNCH_GUARD;
  status.accel_overload=1; Flight_Run(1079); assert(stops==0);
  status.accel_overload=0; Flight_Run(1080); assert(stops==0);
  status.accel_overload=1; Flight_Run(1085);
  assert(stops==1 && publishes==0 && !imu_flight && !control_valid);
  assert(FlightLog_Get(FlightLog_Count()-1,&r) && r.error_code==7);
  assert((r.state_flags&7)==FLIGHT_STATE_FINISHED && r.applied_pulse_us[SERVO_RIGHT_UP]==0);
  assert(r.reserved==BIT_OPEN_PHASE_FINISHED);
  Flight_Run(1584); assert(!FlightLog_IsFrozen());
  Flight_Run(1585); assert(FlightLog_IsFrozen() && stops==1 && publishes==0);
  /* 保护结束瞬间即使 IMU 无数据也必须保留 F4 起点并记录超载结束状态。 */
  reset(); flight_state=FLIGHT_STATE_LAUNCH_GUARD; available=0;
  status.state=IMU_STATE_ERROR; status.accel_overload=1; Flight_Run(1080);
  assert(stops==1 && flight_error==FLIGHT_ERROR_ACCEL_OVERLOAD);
  assert(FlightLog_Get(0,&r) && !(r.state_flags&8) && (r.state_flags&64));
  /* 发射后立即结束也保留 F4 原点，CSV 时间基准不能因无飞行样本而丢失。 */
  reset(); FlightLog_Init(); flight_state=FLIGHT_STATE_WAIT_LAUNCH;
  candidate=1; candidate_tick=994; candidate_sequence=1;
  input.sequence=6; input.accel_mps2.x=20.0f; input.time_us=1000000;
  Flight_Run(1000); assert(FlightLog_Get(0,&r) && (r.state_flags&7)==FLIGHT_STATE_LAUNCH_GUARD);
  FinishFlight(1001); Flight_Run(1001);
  assert(stops==1 && !FlightLog_IsFrozen() && FlightLog_Get(1,&r));
  assert((r.state_flags&7)==FLIGHT_STATE_FINISHED && r.time_us==1001000);
  Flight_Run(1501); assert(FlightLog_IsFrozen());
  reset(); Flight_Run(1005); assert(publishes==1 && control_valid);
  assert(fabsf(test_dt-0.005f)<1e-6f);
  status.state=IMU_STATE_ERROR; status.error=9;
  for(t=1010;t<=1500;t+=5) Flight_Run(t);
  assert(stops==0 && publishes==1 && flight_state==FLIGHT_STATE_FLIGHT);
  assert(!FlightLog_IsFrozen() && FlightLog_Count()==20);
  assert(FlightLog_Get(19,&r));
  assert(r.time_us==1500000 && r.error_code==FLIGHT_ERROR_IMU_STALE);
  assert(!(r.state_flags&8) && (r.state_flags&64));
  assert(r.control_dt_100us==0 && r.fin_deg_x10[SERVO_RIGHT_UP]==57);
  status.state=IMU_STATE_RUNNING; status.error=BMI088_OK; input.sequence++;
  Flight_Run(1505); assert(publishes==2 && stops==0 && control_valid);
  assert(fabsf(test_dt-0.5f)<1e-6f);
  fail_update=1; input.sequence++; Flight_Run(1510);
  assert(stops==0 && publishes==2 && flight_error==FLIGHT_ERROR_MATH);
  fail_update=0; fail_publish=1; input.sequence++; Flight_Run(1515);
  assert(stops==0 && flight_error==FLIGHT_ERROR_SERVO);
  fail_publish=0; input.sequence++; Flight_Run(1520); assert(publishes==3);
  available=0; status.state=IMU_STATE_ERROR;
  for(t=1525;t<=5500;t+=5) Flight_Run(t);
  assert(stops==1 && flight_state==FLIGHT_STATE_FINISHED && FlightLog_IsFrozen());
  n=FlightLog_Count(); assert(n>=175 && n<=FLIGHT_LOG_CAPACITY);
  assert(FlightLog_Get(n-1,&r) && r.time_us==5500000 && !(r.state_flags&8));
  /* 整段飞行没有新 IMU 数据时仍须按截止时间停机并写完日志尾段。 */
  reset(); available=0;
  for(t=1005;t<=5500;t+=5) Flight_Run(t);
  assert(stops==1 && FlightLog_IsFrozen() && FlightLog_Count()>=175);
  reset(); input.flags=0; status.accel_overload=1; Flight_Run(1100);
  assert(stops==1 && !publishes && flight_error==FLIGHT_ERROR_ACCEL_OVERLOAD);
  Flight_Run(1600); assert(stops==1 && !publishes && FlightLog_IsFrozen());
  /* 调度延迟导致一次控制周期跳过时，新的有效样本仍可恢复正常控制。 */
  reset(); Flight_Run(1025); assert(stops==0 && publishes==0);
  input.sequence++; Flight_Run(1030); assert(publishes==1);
  assert(fabsf(test_dt-0.005f)<1e-6f);
  /* PWM 停止失败时延迟冻结，给诊断日志留下完整的结束尾段。 */
  reset(); fail_stop=1; Flight_Run(5000);
  assert(!FlightLog_IsFrozen() && flight_state==FLIGHT_STATE_FINISHED);
  Flight_Run(5500); assert(FlightLog_IsFrozen() && FlightLog_Count()>0);
  /* 起飞前故障立即锁存并冻结日志，状态进入 FAULT。 */
  reset(); flight_state=FLIGHT_STATE_BENCH; ReportFault(FLIGHT_ERROR_IMU_STALE);
  assert(stops==1 && FlightLog_IsFrozen() && flight_state==FLIGHT_STATE_FAULT);
  /* 本轮先报告 IMU 故障后不能再消费同轮旧样本；故障解除并取得新样本才恢复。 */
  reset(); status.state=IMU_STATE_ERROR; status.error=9;
  Flight_Run(1005);
  assert(stops==0 && publishes==0 && flight_state==FLIGHT_STATE_FLIGHT);
  assert(flight_error==FLIGHT_ERROR_IMU_STALE && !control_valid);
  status.state=IMU_STATE_RUNNING; status.error=BMI088_OK;
  Flight_Run(1010); assert(publishes==1 && control_valid);
  /* 离开发射保护需要新序号的有效样本；发射触发样本或无效新样本都不够。 */
  reset(); flight_state=FLIGHT_STATE_LAUNCH_GUARD; last_imu_sequence=1;
  Flight_Run(1080);
  assert(flight_state==FLIGHT_STATE_LAUNCH_GUARD && stops==0 && publishes==0);
  assert(flight_error==FLIGHT_ERROR_IMU_STALE);
  input.flags=0; input.sequence++;
  Flight_Run(1085); assert(flight_state==FLIGHT_STATE_LAUNCH_GUARD && publishes==0);
  flight_error=FLIGHT_ERROR_NONE;
  input.flags=IMU_FLAG_VALID|IMU_FLAG_CALIBRATED; input.sequence++;
  Flight_Run(1090);
  assert(flight_state==FLIGHT_STATE_FLIGHT && last_sample_tick==1090);
  assert(last_imu_sequence==input.sequence && publishes==0);
  return 0;
}
'''


class RuntimeRecovery(unittest.TestCase):
    """编译选定生产函数与替身依赖，运行细粒度边界和故障恢复断言。"""
    def build_run(self, source, extra_sources=(), mocks=None):
        gcc = shutil.which('gcc')
        self.assertIsNotNone(gcc, 'GCC is required for host fault injection')
        with tempfile.TemporaryDirectory(prefix='dart-recovery-') as tmp:
            cfile = pathlib.Path(tmp) / 'recovery.c'
            exe = pathlib.Path(tmp) / 'recovery.exe'
            cfile.write_text(source, encoding='utf-8')
            for name, content in (mocks or {}).items():
                (pathlib.Path(tmp) / name).write_text(content, encoding='utf-8')
            command = [gcc, '-std=c99', '-I' + tmp, '-Itests/flight/runtime_mock', '-ICore/Inc', '-IApp', '-IService', '-IModule', '-IAlgorithm', '-IAlgorithm/bit_open', str(cfile),
                       *extra_sources, '-lm', '-o', str(exe)]
            built = subprocess.run(command, cwd=ROOT, capture_output=True, text=True)
            self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
            result = subprocess.run([str(exe)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_flight_faults_recovery_deadline_and_continuous_logging(self):
        """运行完整 C 故障场景组，核验 IMU 恢复、控制失败和日志冻结策略。"""
        self.build_run(PREAMBLE + '\n#include "telemetry.c"\n#include "flight_runtime.c"\n' + SCENARIOS,
                       ['Service/flight_log.c', 'Algorithm/flight_math.c', 'App/flight_config.c'])

    def test_battery_request_cancelled_when_flight_window_starts(self):
        """飞行窗口打开后取消待处理电池查询，避免阻塞控制期串口资源。"""
        source = (ROOT / 'App/flight_command.c').read_text(encoding='utf-8-sig')
        preamble = r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "flight_types.h"
static uint8_t battery_report_pending,uart_tx_busy;
static FlightStateCode flight_state;
static unsigned reads,queued;
static char last[64];
static FlightStateCode Flight_State(void) { return flight_state; }
static uint8_t Battery_ReadMillivolts(uint32_t *mv) { reads++; *mv=7400U; return 1U; }
static uint8_t Console_Busy(void) { return uart_tx_busy; }
static uint8_t LogExport_Active(void) { return 0; }
static uint8_t Console_Send(const uint8_t *d,uint16_t n)
{ queued++; memcpy(last,d,n); last[n]=0; return 1U; }
static void Console_Reply(uint8_t ok) { assert(!ok); queued++; strcpy(last,"error\r\n"); }
'''
        scenario = r'''
int main(void)
{
  flight_state=FLIGHT_STATE_FLIGHT;
  FlightCommand_ReportBattery();
  assert(!reads && !queued);
  battery_report_pending=1U; flight_state=FLIGHT_STATE_FLIGHT;
  FlightCommand_ReportBattery();
  assert(reads==0U && battery_report_pending==0U && queued==1U);
  assert(strcmp(last,"error\r\n")==0);
  battery_report_pending=1U; flight_state=FLIGHT_STATE_LAUNCH_GUARD;
  FlightCommand_ReportBattery(); assert(reads==0U && queued==2U);
  battery_report_pending=1U; flight_state=FLIGHT_STATE_BENCH;
  FlightCommand_ReportBattery();
  assert(reads==1U && queued==3U && battery_report_pending==0U);
  battery_report_pending=1U; uart_tx_busy=1U; flight_state=FLIGHT_STATE_BENCH;
  FlightCommand_ReportBattery(); assert(reads==1U && battery_report_pending==1U && queued==3U);
  return 0;
}
'''

        self.build_run(preamble + function(source, 'BatteryBlocked') +
                       function(source, 'FlightCommand_ReportBattery') + scenario)

    def test_log_keeps_measured_rpy_in_degrees(self):
        """只测试遥测取值：保留三轴读数的顺序、单位与符号，不运行控制器。"""
        source = (ROOT / 'Algorithm/bit_open_control.c').read_text(encoding='utf-8-sig')
        preamble = r'''
#include <assert.h>
#include "bit_open_control.h"
static struct { float roll_deg, pitch_deg, yaw_deg; } attitude_now;
static BitOpenControlLog control_log;
'''
        scenario = r'''
int main(void) {
  BitOpenControl c={0}; BitOpenControlLog d;
  attitude_now.roll_deg=-37.0f;
  attitude_now.pitch_deg=12.5f;
  attitude_now.yaw_deg=-9.5f;
  BitOpenControl_GetLogData(&c,&d);
  assert(d.measured_deg[0]==-37.0f && d.measured_deg[1]==12.5f && d.measured_deg[2]==-9.5f);
  /* 再读一次不同的值，防止沿用上一条日志的缓存。 */
  attitude_now.roll_deg=37.0f;
  attitude_now.pitch_deg=-12.5f;
  attitude_now.yaw_deg=0.0f;
  BitOpenControl_GetLogData(&c,&d);
  assert(d.measured_deg[0]==37.0f && d.measured_deg[1]==-12.5f && d.measured_deg[2]==0.0f);
  return 0;
}
'''
        self.build_run(preamble + function(source, 'BitOpenControl_GetLogData') + scenario)

    def test_imu_timeout_and_clipping_retry_without_recalibration(self):
        """注入 SPI 超时和加速度削顶，验证恢复样本序号及标定状态处理。"""
        source = (ROOT / 'Module/imu_task.c').read_text(encoding='utf-8-sig')
        globals_ = source[source.index('#define IMU_ACCEL_SCALE_MPS2'):source.index('static void MapToBody')]
        preamble = r'''
#include <assert.h>
#include <math.h>
#include "imu_task.h"
#include "attitude.h"
static uint32_t tick;
static uint8_t clip,spi_fail;
static BMI088_RawVector accel;
static uint8_t accel_fail;
uint32_t HAL_GetTick(void) { return tick; }
static uint32_t HAL_RCC_GetHCLKFreq(void) { return 96000000U; }
static uint32_t __get_PRIMASK(void) { return 0; }
static void __disable_irq(void) { }
static void __set_PRIMASK(uint32_t p) { (void)p; }
BMI088_Status BMI088_ReadAccel(BMI088_Device *d,BMI088_RawVector *r)
{ (void)d; *r=accel; return accel_fail?BMI088_ERROR_SPI:BMI088_OK; }
BMI088_Status BMI088_ReadGyro(BMI088_Device *d,BMI088_RawVector *r)
{ (void)d; r->x=clip?32767:0; r->y=0; r->z=0; return spi_fail?BMI088_ERROR_SPI:BMI088_OK; }
'''
        scenario = r'''
static void sample(uint32_t ms) {
  tick=ms; gyro_drdy_sequence++; accel_drdy_sequence++;
  gyro_drdy_cycles=ms*96000U; IMU_Task();
}
int main(void) {
  imu_status.state=IMU_STATE_RUNNING; flight_mode=1; accel_valid=1;
  latest_sample_valid=1; latest_sample.flags=IMU_FLAG_CALIBRATED|IMU_FLAG_VALID;
  last_sample_cycles=96000U;
  Attitude_Init(&attitude, (const float[3]){0.0f, 0.0f, 9.80665f});
  accel.x=-32768; accel_drdy_sequence++; IMU_Task(); assert(imu_status.accel_overload);
  IMU_Task(); assert(!imu_status.accel_overload);
  accel.x=24000; accel.y=-24000; accel_drdy_sequence++; IMU_Task();
  assert(imu_status.accel_overload && !latest_accel_clipped);
  accel_fail=1; accel_drdy_sequence++; IMU_Task(); assert(!imu_status.accel_overload);
  accel_fail=0; accel.x=0; accel.y=0; accel.z=5461;
  sample(2); assert(latest_sample.sequence==1 && imu_status.state==IMU_STATE_RUNNING);
  assert(!imu_status.accel_overload);
  tick=30; IMU_Task(); assert(imu_status.state==IMU_STATE_ERROR);
  sample(31); assert(imu_status.state==IMU_STATE_ERROR && latest_sample.sequence==1);
  sample(32); assert(imu_status.state==IMU_STATE_RUNNING && latest_sample.sequence==3);
  assert(imu_status.error==BMI088_OK && calibration_count==0);
  assert(latest_sample.flags&IMU_FLAG_SAMPLE_GAP);
  clip=1; sample(33); assert(imu_status.state==IMU_STATE_ERROR);
  clip=0; sample(34); assert(imu_status.state==IMU_STATE_RUNNING && latest_sample.sequence==5);
  spi_fail=1; sample(35); assert(latest_sample.sequence==5);
  spi_fail=0; sample(36); assert(latest_sample.sequence==7);
  flight_mode=0; imu_status.state=IMU_STATE_ERROR;
  sample(37); assert(imu_status.state==IMU_STATE_ERROR && latest_sample.sequence==7);
  return 0;
}
'''
        names = ['MapToBody', 'IsClipped', 'IsCalibrationSampleStill', 'IMU_Task']
        self.build_run(preamble + globals_ + '\n'.join(function(source, n) for n in names) + scenario,
                       ['Algorithm/attitude.c', 'Algorithm/bit_open/alg_qekf.c',
                        'Algorithm/bit_open/alg_kf.c', 'Algorithm/bit_open/lib_matrix.c',
                        'Algorithm/bit_open/lib_filter.c', 'Algorithm/bit_open/lib_math.c'],
                       {'stm32f4xx_hal.h': '#include <stdint.h>\ntypedef struct { int unused; } SPI_HandleTypeDef;\nuint32_t HAL_GetTick(void);\n'})


if __name__ == '__main__':
    unittest.main()
