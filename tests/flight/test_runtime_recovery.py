"""Host fault injection against production flight functions (mocked hardware).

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
#include "flight_control.h"
#include "flight_reference.h"
#include "bit_open_control.h"
enum { BMI088_OK=0, BMI088_ERROR_GYRO_CLIPPED=1 };
enum { IMU_STATE_UNINITIALIZED, IMU_STATE_CALIBRATING, IMU_STATE_RUNNING, IMU_STATE_ERROR };
typedef struct { int state,error; } IMU_Status;
static IMU_Status status;
static IMU_Sample input;
static uint8_t available=1U, fail_update, fail_publish, fail_stop;
static uint32_t stops,updates,publishes;
static uint8_t imu_flight;
static float published[4];
static FlightConfig flight_config;
static FlightReferenceState reference_state;
static FlightControlState control_state;
static FlightStateCode flight_v2_state;
static FlightError flight_v2_error;
static BitOpenControl bit_open_control;
static uint32_t v2_launch_tick,v2_launch_time_us,v2_log_tick,v2_finish_tick;
static uint32_t v2_last_control_tick,v2_last_imu_sequence,v2_last_sample_tick;
static uint32_t v2_last_log_sequence,v2_imu_ready_tick,v2_candidate_tick,v2_candidate_sequence;
static uint32_t v2_servo_frame;
static uint8_t v2_control_valid,v2_auto_arm_attempted,v2_candidate,servo_output_active;
static float v2_previous_fin[4];
#define FLIGHT_AUTO_ARM_DELAY_MS 0xFFFFFFFFUL
#define FLIGHT_LAUNCH_ACCEL_MPS2 15.0f
#define FLIGHT_LAUNCH_CONFIRM_MS 6U
#define FLIGHT_LAUNCH_MIN_SEQUENCE_DELTA 5U
static void V2FlightControlTask(uint32_t now);
static void V2EnterFault(FlightError error);
static void V2FinishFlight(uint32_t now);
static uint8_t ArmFlight(uint32_t now) { (void)now; return 0; }
static const IMU_Status *IMU_GetStatus(void) { return &status; }
static uint8_t IMU_CopyLatest(IMU_Sample *s) { if(!available)return 0; *s=input; return 1; }
static void IMU_SetFlightMode(uint8_t enabled) { imu_flight=enabled; }
static uint8_t ServoControl_Stop(void) { stops++; return !fail_stop; }
static uint8_t ServoControl_Publish(const float f[4])
{ if(fail_publish)return 0; memcpy(published,f,sizeof(published)); publishes++; return 1; }
static void ServoControl_GetApplied(uint16_t p[4],uint32_t *s,uint32_t *t)
{ unsigned i; for(i=0;i<4;i++)p[i]=stops?0:1700; if(s)*s=1; if(t)*t=0; }
void FlightControl_Reset(FlightControlState *s) { (void)s; }
void FlightReference_Reset(FlightReferenceState *s,FlightQuat q) { (void)s;(void)q; }
uint8_t FlightReference_SetAnchor(FlightReferenceState *s,FlightQuat q)
{ (void)s;(void)q; return 1; }
void BitOpenControl_ObservePrelaunch(BitOpenControl *c,const IMU_Sample *s) {(void)c;(void)s;}
uint8_t BitOpenControl_Update(BitOpenControl *c,const IMU_Sample *s,const FlightConfig *cfg,
                             uint32_t elapsed,uint8_t weightless,float f[4])
{
  unsigned i; (void)s;(void)cfg;(void)elapsed;(void)weightless; updates++;
  if(fail_update)return 0;
  for(i=0;i<4;i++) { f[i]=0.1f; c->fin_deg[i]=5.729578f; }
  return 1;
}
void BitOpenControl_GetLogData(const BitOpenControl *c,BitOpenControlLog *d)
{ (void)c; memset(d,0,sizeof(*d)); }
'''

SCENARIOS = r'''
static void reset(void)
{
  FlightLog_Init(); FlightLog_Trigger();
  memset(&input,0,sizeof(input)); memset(&bit_open_control,0,sizeof(bit_open_control));
  memset(v2_previous_fin,0,sizeof(v2_previous_fin));
  status.state=IMU_STATE_RUNNING; status.error=BMI088_OK;
  input.flags=IMU_FLAG_VALID|IMU_FLAG_CALIBRATED; input.dt_s=0.001f;
  input.q_nb.w=1.0f; input.sequence=1;
  flight_v2_state=FLIGHT_STATE_FLIGHT; flight_v2_error=FLIGHT_ERROR_NONE;
  v2_launch_tick=1000; v2_launch_time_us=1000000;
  v2_log_tick=1000; v2_last_control_tick=1000; v2_last_sample_tick=1000;
  v2_last_imu_sequence=v2_last_log_sequence=0; v2_control_valid=0;
  stops=updates=publishes=0; available=1; fail_update=fail_publish=fail_stop=0; imu_flight=1;
}
int main(void)
{
  FlightLogRecord r; uint32_t t; uint16_t n;
  reset(); V2FlightTask(1005); assert(publishes==1 && v2_control_valid);
  status.state=IMU_STATE_ERROR; status.error=9;
  for(t=1010;t<=1500;t+=5) V2FlightTask(t);
  assert(stops==0 && publishes==1 && flight_v2_state==FLIGHT_STATE_FLIGHT);
  assert(!FlightLog_IsFrozen() && FlightLog_Count()==20);
  assert(FlightLog_Get(19,&r));
  assert(r.time_us==1500000 && r.error_code==FLIGHT_ERROR_IMU_STALE);
  assert(!(r.state_flags&8) && (r.state_flags&64));
  assert(r.control_dt_100us==0 && r.fin_deg_x10[0]==57);
  status.state=IMU_STATE_RUNNING; status.error=BMI088_OK; input.sequence++;
  V2FlightTask(1505); assert(publishes==2 && stops==0 && v2_control_valid);
  fail_update=1; input.sequence++; V2FlightTask(1510);
  assert(stops==0 && publishes==2 && flight_v2_error==FLIGHT_ERROR_MATH);
  fail_update=0; fail_publish=1; input.sequence++; V2FlightTask(1515);
  assert(stops==0 && flight_v2_error==FLIGHT_ERROR_ALLOCATOR);
  fail_publish=0; input.sequence++; V2FlightTask(1520); assert(publishes==3);
  available=0; status.state=IMU_STATE_ERROR;
  for(t=1525;t<=5500;t+=5) V2FlightTask(t);
  assert(stops==1 && flight_v2_state==FLIGHT_STATE_FINISHED && FlightLog_IsFrozen());
  n=FlightLog_Count(); assert(n>=175 && n<=FLIGHT_LOG_CAPACITY);
  assert(FlightLog_Get(n-1,&r) && r.time_us==5500000 && !(r.state_flags&8));
  /* Entire flight without IMU data still reaches the deadline and records the tail. */
  reset(); available=0;
  for(t=1005;t<=5500;t+=5) V2FlightTask(t);
  assert(stops==1 && FlightLog_IsFrozen() && FlightLog_Count()>=175);
  /* A task delay skips one update; fresh data resumes control. */
  reset(); V2FlightTask(1025); assert(stops==0 && publishes==0);
  input.sequence++; V2FlightTask(1030); assert(publishes==1);
  /* PWM stop failure does not discard diagnostic records. */
  reset(); fail_stop=1; V2FlightTask(5000);
  assert(!FlightLog_IsFrozen() && flight_v2_state==FLIGHT_STATE_FINISHED);
  V2FlightTask(5500); assert(FlightLog_IsFrozen() && FlightLog_Count()>0);
  /* Preflight faults retain the existing latch. */
  reset(); flight_v2_state=FLIGHT_STATE_BENCH; V2EnterFault(FLIGHT_ERROR_IMU_STALE);
  assert(stops==1 && FlightLog_IsFrozen() && flight_v2_state==FLIGHT_STATE_FAULT);
  return 0;
}
'''


class RuntimeRecovery(unittest.TestCase):
    def build_run(self, source, extra_sources=(), mocks=None):
        gcc = shutil.which('gcc')
        self.assertIsNotNone(gcc, 'GCC is required for host fault injection')
        with tempfile.TemporaryDirectory(prefix='dart-recovery-') as tmp:
            cfile = pathlib.Path(tmp) / 'recovery.c'
            exe = pathlib.Path(tmp) / 'recovery.exe'
            cfile.write_text(source, encoding='utf-8')
            for name, content in (mocks or {}).items():
                (pathlib.Path(tmp) / name).write_text(content, encoding='utf-8')
            command = [gcc, '-std=c99', '-I' + tmp, '-ICore/Inc', str(cfile),
                       *extra_sources, '-lm', '-o', str(exe)]
            built = subprocess.run(command, cwd=ROOT, capture_output=True, text=True)
            self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
            result = subprocess.run([str(exe)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_flight_faults_recovery_deadline_and_continuous_logging(self):
        source = (ROOT / 'Core/Src/main.c').read_text(encoding='utf-8-sig')
        source = re.sub(r'#if 0.*?#endif', '', source, flags=re.S)
        names = ['QuantizeLogValue', 'V2AppendLogSample', 'V2EnterFault',
                 'V2FinishFlight', 'V2LogTask', 'V2FlightTask', 'V2FlightControlTask']
        self.build_run(PREAMBLE + '\n'.join(function(source, n) for n in names) + SCENARIOS,
                       ['Core/Src/flight_log.c', 'Core/Src/flight_math.c'])

    def test_roll_log_keeps_qekf_degrees(self):
        source = (ROOT / 'Core/Src/bit_open_control.c').read_text(encoding='utf-8-sig')
        preamble = r'''
#include <assert.h>
#include "bit_open_control.h"
static struct { float roll_consequent; } ins;
static struct { float face_vertical_angle,face_horizontal_angle_cont; } ballistic;
static BitOpenControlLog control_log;
'''
        scenario = r'''
int main(void) {
  BitOpenControl c={0}; BitOpenControlLog d;
  ins.roll_consequent=-37.0f; c.target_roll_deg=0.0f;
  BitOpenControl_GetLogData(&c,&d); assert(d.measured_deg[0]==-37.0f);
  ins.roll_consequent=397.0f;
  BitOpenControl_GetLogData(&c,&d); assert(d.measured_deg[0]==397.0f);
  return 0;
}
'''
        self.build_run(preamble + function(source, 'BitOpenControl_GetLogData') + scenario)

    def test_imu_timeout_and_clipping_retry_without_recalibration(self):
        source = (ROOT / 'Core/Src/imu_task.c').read_text(encoding='utf-8-sig')
        globals_ = source[source.index('#define IMU_ACCEL_SCALE_MPS2'):source.index('static void MapToBody')]
        preamble = r'''
#include <assert.h>
#include <math.h>
#include "imu_task.h"
#include "attitude.h"
static uint32_t tick;
static uint8_t clip,spi_fail;
static uint32_t HAL_GetTick(void) { return tick; }
static uint32_t HAL_RCC_GetHCLKFreq(void) { return 96000000U; }
static uint32_t __get_PRIMASK(void) { return 0; }
static void __disable_irq(void) { }
static void __set_PRIMASK(uint32_t p) { (void)p; }
BMI088_Status BMI088_ReadAccel(BMI088_Device *d,BMI088_RawVector *r)
{ (void)d; r->x=0; r->y=0; r->z=5461; return BMI088_OK; }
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
  last_sample_cycles=96000U; attitude.q0=1.0f;
  sample(2); assert(latest_sample.sequence==1 && imu_status.state==IMU_STATE_RUNNING);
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
                       ['Core/Src/attitude.c'],
                       {'stm32f4xx_hal.h': '#include <stdint.h>\ntypedef struct { int unused; } SPI_HandleTypeDef;\n'})


if __name__ == '__main__':
    unittest.main()
