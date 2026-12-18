#include "imu_task.h"
#include "attitude.h"
#include "flight_math.h"
#include "main.h"
#include <math.h>
#include <string.h>

#define IMU_ACCEL_SCALE_MPS2       (6.0f * 9.80665f / 32768.0f)
#define IMU_GYRO_SCALE_RPS         (2000.0f * 0.01745329252f / 32768.0f)
#define IMU_CALIBRATION_SAMPLES    1000U
#define IMU_STILL_GYRO_LIMIT_RPS   0.15f
#define IMU_STILL_ACCEL_MIN_MPS2   8.3f
#define IMU_STILL_ACCEL_MAX_MPS2   11.3f
#define IMU_GYRO_TIMEOUT_MS         20U

static BMI088_Device bmi088;
static Attitude attitude;
static IMU_Status imu_status;
static volatile uint32_t gyro_drdy_sequence;
static volatile uint32_t accel_drdy_sequence;
static uint32_t processed_gyro_sequence;
static uint32_t processed_accel_sequence;
static uint32_t calibration_count;
static float gyro_bias_sum[3];
static float gyro_bias[3];
static float latest_accel[3];
static uint8_t accel_valid;
static uint32_t last_gyro_drdy_tick;
static volatile uint32_t gyro_drdy_cycles;
static uint32_t last_sample_cycles;
static uint64_t accumulated_cycles;
static float previous_gyro[3];
static IMU_Sample latest_sample;
static uint8_t latest_sample_valid;
static uint8_t flight_mode;
static uint8_t latest_accel_clipped;
static uint8_t latest_gyro_clipped;
static float sensor_to_body[3][3]={{0.0f,1.0f,0.0f},{-1.0f,0.0f,0.0f},{0.0f,0.0f,1.0f}};
static uint8_t install_matrix_valid=1U;

static void MapToBody(const BMI088_RawVector *raw, float scale, float body[3])
{
  float sensor[3]={(float)raw->x*scale,(float)raw->y*scale,(float)raw->z*scale};
  uint8_t i,j;
  for(i=0U;i<3U;i++)
  { body[i]=0.0f; for(j=0U;j<3U;j++) body[i]+=sensor_to_body[i][j]*sensor[j]; }
}

static uint8_t IsCalibrationSampleStill(const float gyro[3], const float accel[3])
{
  float accel_norm = sqrtf(accel[0] * accel[0] + accel[1] * accel[1] +
                           accel[2] * accel[2]);
  return ((fabsf(gyro[0]) < IMU_STILL_GYRO_LIMIT_RPS) &&
          (fabsf(gyro[1]) < IMU_STILL_GYRO_LIMIT_RPS) &&
          (fabsf(gyro[2]) < IMU_STILL_GYRO_LIMIT_RPS) &&
          (accel_norm > IMU_STILL_ACCEL_MIN_MPS2) &&
          (accel_norm < IMU_STILL_ACCEL_MAX_MPS2)) ? 1U : 0U;
}

static uint8_t IsClipped(const BMI088_RawVector *raw)
{
  return (raw->x >= 32700 || raw->x <= -32700 || raw->y >= 32700 ||
          raw->y <= -32700 || raw->z >= 32700 || raw->z <= -32700) ? 1U : 0U;
}

void IMU_Init(SPI_HandleTypeDef *spi)
{
  uint8_t attempt;

  memset(&imu_status, 0, sizeof(imu_status));
  memset(&attitude, 0, sizeof(attitude));
  gyro_drdy_sequence = 0U;
  accel_drdy_sequence = 0U;
  processed_gyro_sequence = 0U;
  processed_accel_sequence = 0U;
  calibration_count = 0U;
  accel_valid = 0U;
  latest_sample_valid = 0U;
  flight_mode = 0U;
  latest_accel_clipped = latest_gyro_clipped = 0U;
  accumulated_cycles = 0ULL;
  last_sample_cycles = DWT->CYCCNT;
  memset(&latest_sample, 0, sizeof(latest_sample));
  imu_status.state = IMU_STATE_UNINITIALIZED;
  if(!install_matrix_valid) { imu_status.error=BMI088_ERROR_ARGUMENT; imu_status.state=IMU_STATE_ERROR; return; }

  for (attempt = 0U; attempt < 3U; attempt++)
  {
    imu_status.error = BMI088_Init(&bmi088, spi);
    if (imu_status.error == BMI088_OK)
    {
      break;
    }
    HAL_Delay(10U);
  }
  imu_status.accel_chip_id = bmi088.accel_chip_id;
  imu_status.gyro_chip_id = bmi088.gyro_chip_id;
  imu_status.verify_device = bmi088.verify_device;
  imu_status.verify_reg = bmi088.verify_reg;
  imu_status.verify_expected = bmi088.verify_expected;
  imu_status.verify_actual = bmi088.verify_actual;
  if (imu_status.error == BMI088_OK)
  {
    {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    gyro_drdy_sequence = 0U;
    accel_drdy_sequence = 0U;
    processed_gyro_sequence = 0U;
    processed_accel_sequence = 0U;
    imu_status.gyro_drdy_count = 0U;
    imu_status.accel_drdy_count = 0U;
    __set_PRIMASK(primask);
    }
    last_gyro_drdy_tick = HAL_GetTick();
    imu_status.state = IMU_STATE_CALIBRATING;
  }
  else
  {
    imu_status.state = IMU_STATE_ERROR;
  }
}

void IMU_OnDataReady(uint16_t gpio_pin)
{
  if (gpio_pin == BMI088_GYRO_INT_Pin)
  {
    gyro_drdy_cycles = DWT->CYCCNT;
    gyro_drdy_sequence++;
    imu_status.gyro_drdy_count++;
  }
  else if (gpio_pin == BMI088_ACCEL_INT_Pin)
  {
    accel_drdy_sequence++;
    imu_status.accel_drdy_count++;
  }
}

void IMU_Task(void)
{
  uint32_t gyro_sequence;
  uint32_t sample_cycles;
  uint32_t accel_sequence;
  BMI088_RawVector raw;
  float gyro[3];
  uint8_t sample_gap = 0U;
  /* Flight faults are retryable; initialization/calibration still latch errors. */
  if(imu_status.state==IMU_STATE_ERROR && flight_mode && latest_sample_valid &&
     (latest_sample.flags&IMU_FLAG_CALIBRATED))
  {
    imu_status.state=IMU_STATE_RUNNING; sample_gap=1U;
  }

  if ((imu_status.state != IMU_STATE_CALIBRATING) &&
      (imu_status.state != IMU_STATE_RUNNING))
  {
    return;
  }

  {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    gyro_sequence = gyro_drdy_sequence;
    sample_cycles = gyro_drdy_cycles;
    __set_PRIMASK(primask);
  }
  if (gyro_sequence == processed_gyro_sequence)
  {
    if ((uint32_t)(HAL_GetTick() - last_gyro_drdy_tick) > IMU_GYRO_TIMEOUT_MS)
    {
      imu_status.error=BMI088_ERROR_DRDY_TIMEOUT; imu_status.state=IMU_STATE_ERROR;
    }
    return;
  }
  if ((uint32_t)(gyro_sequence - processed_gyro_sequence) > 1U)
  {
    sample_gap = 1U;
    imu_status.gyro_overrun_count +=
      (uint32_t)(gyro_sequence - processed_gyro_sequence - 1U);
  }
  processed_gyro_sequence = gyro_sequence;
  last_gyro_drdy_tick = HAL_GetTick();

  accel_sequence = accel_drdy_sequence;
  if (accel_sequence != processed_accel_sequence)
  {
    if ((uint32_t)(accel_sequence - processed_accel_sequence) > 1U)
    {
      imu_status.accel_overrun_count +=
        (uint32_t)(accel_sequence - processed_accel_sequence - 1U);
    }
    processed_accel_sequence = accel_sequence;
    if (BMI088_ReadAccel(&bmi088, &raw) == BMI088_OK)
    {
      latest_accel_clipped = IsClipped(&raw);
      if (latest_accel_clipped) imu_status.accel_clip_count++;
      MapToBody(&raw, IMU_ACCEL_SCALE_MPS2, latest_accel);
      accel_valid = 1U;
    }
    else
    {
      imu_status.spi_error_count++;
    }
  }

  if (BMI088_ReadGyro(&bmi088, &raw) != BMI088_OK)
  {
    imu_status.spi_error_count++;
    return;
  }
  latest_gyro_clipped = IsClipped(&raw);
  if (latest_gyro_clipped)
  {
    imu_status.gyro_clip_count++;
    imu_status.error = BMI088_ERROR_GYRO_CLIPPED;
    imu_status.state = IMU_STATE_ERROR;
    return;
  }
  MapToBody(&raw, IMU_GYRO_SCALE_RPS, gyro);
  {
    uint32_t after_sequence;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    after_sequence = gyro_drdy_sequence;
    if (after_sequence != gyro_sequence) sample_cycles = gyro_drdy_cycles;
    __set_PRIMASK(primask);
    if (after_sequence != gyro_sequence)
    {
      sample_gap = 1U;
      imu_status.gyro_overrun_count += (uint32_t)(after_sequence-gyro_sequence);
      processed_gyro_sequence = after_sequence;
      last_gyro_drdy_tick = HAL_GetTick();
      return;
    }
  }
  if (accel_valid == 0U)
  {
    return;
  }
  imu_status.accel_norm_mps2 = sqrtf(latest_accel[0] * latest_accel[0] +
                                      latest_accel[1] * latest_accel[1] +
                                      latest_accel[2] * latest_accel[2]);
  imu_status.gyro_norm_rps = sqrtf(gyro[0] * gyro[0] + gyro[1] * gyro[1] +
                                   gyro[2] * gyro[2]);

  if (imu_status.state == IMU_STATE_CALIBRATING)
  {
    if (IsCalibrationSampleStill(gyro, latest_accel) == 0U)
    {
      calibration_count = 0U;
      gyro_bias_sum[0] = 0.0f;
      gyro_bias_sum[1] = 0.0f;
      gyro_bias_sum[2] = 0.0f;
      return;
    }
    gyro_bias_sum[0] += gyro[0];
    gyro_bias_sum[1] += gyro[1];
    gyro_bias_sum[2] += gyro[2];
    calibration_count++;
    if (calibration_count >= IMU_CALIBRATION_SAMPLES)
    {
      gyro_bias[0] = gyro_bias_sum[0] / (float)IMU_CALIBRATION_SAMPLES;
      gyro_bias[1] = gyro_bias_sum[1] / (float)IMU_CALIBRATION_SAMPLES;
      gyro_bias[2] = gyro_bias_sum[2] / (float)IMU_CALIBRATION_SAMPLES;
      Attitude_Init(&attitude, latest_accel);
      previous_gyro[0] = 0.0f; previous_gyro[1] = 0.0f; previous_gyro[2] = 0.0f;
      last_sample_cycles = sample_cycles;
      accumulated_cycles = 0ULL;
      latest_sample.q_nb.w = attitude.q0; latest_sample.q_nb.x = attitude.q1;
      latest_sample.q_nb.y = attitude.q2; latest_sample.q_nb.z = attitude.q3;
      latest_sample.gyro_rps.x = latest_sample.gyro_rps.y = latest_sample.gyro_rps.z = 0.0f;
      latest_sample.accel_mps2.x = latest_accel[0];
      latest_sample.accel_mps2.y = latest_accel[1];
      latest_sample.accel_mps2.z = latest_accel[2];
      latest_sample.sequence = gyro_sequence; latest_sample.time_us = 0U;
      latest_sample.dt_s = 0.001f;
      latest_sample.flags = IMU_FLAG_VALID | IMU_FLAG_CALIBRATED;
      if (latest_accel_clipped) latest_sample.flags|=IMU_FLAG_ACCEL_CLIPPED;
      latest_sample_valid = 1U;
      imu_status.state = IMU_STATE_RUNNING;
    }
    return;
  }

  gyro[0] -= gyro_bias[0]; gyro[1] -= gyro_bias[1]; gyro[2] -= gyro_bias[2];
  {
    uint32_t hz = HAL_RCC_GetHCLKFreq();
    uint32_t cycles = (uint32_t)(sample_cycles - last_sample_cycles);
    float dt;
    if (hz == 0U) return;
    dt = (float)cycles / (float)hz;
    accumulated_cycles += cycles;
    last_sample_cycles = sample_cycles;
    if (dt <= 0.0f || dt >= 0.020f)
    {
      /* Rebase timing without integrating the unobserved gap. Next sample retries. */
      previous_gyro[0]=gyro[0]; previous_gyro[1]=gyro[1]; previous_gyro[2]=gyro[2];
      imu_status.error = BMI088_ERROR_DRDY_TIMEOUT;
      imu_status.state = IMU_STATE_ERROR;
      return;
    }
    {
      float mid[3] = {(gyro[0]+previous_gyro[0])*0.5f,
                      (gyro[1]+previous_gyro[1])*0.5f,
                      (gyro[2]+previous_gyro[2])*0.5f};
      if (!Attitude_UpdateMode(&attitude, mid, latest_accel, dt, flight_mode ? 0U : 1U))
      {
        imu_status.error=BMI088_ERROR_ATTITUDE;
        imu_status.state=IMU_STATE_ERROR;
        return;
      }
    }
    previous_gyro[0]=gyro[0]; previous_gyro[1]=gyro[1]; previous_gyro[2]=gyro[2];
    latest_sample.sequence=gyro_sequence;
    latest_sample.time_us=(uint32_t)(accumulated_cycles/((uint64_t)hz/1000000ULL));
    latest_sample.dt_s=dt;
    latest_sample.q_nb.w=attitude.q0; latest_sample.q_nb.x=attitude.q1;
    latest_sample.q_nb.y=attitude.q2; latest_sample.q_nb.z=attitude.q3;
    latest_sample.gyro_rps.x=gyro[0]; latest_sample.gyro_rps.y=gyro[1]; latest_sample.gyro_rps.z=gyro[2];
    latest_sample.accel_mps2.x=latest_accel[0]; latest_sample.accel_mps2.y=latest_accel[1]; latest_sample.accel_mps2.z=latest_accel[2];
    latest_sample.flags=IMU_FLAG_VALID|IMU_FLAG_CALIBRATED;
    if (sample_gap) latest_sample.flags|=IMU_FLAG_SAMPLE_GAP;
    if (latest_accel_clipped) latest_sample.flags|=IMU_FLAG_ACCEL_CLIPPED;
    if (latest_gyro_clipped) latest_sample.flags|=IMU_FLAG_GYRO_CLIPPED;
    latest_sample_valid=1U;
    imu_status.error=BMI088_OK;
  }
  imu_status.roll_deg = attitude.roll_deg;
  imu_status.pitch_deg = attitude.pitch_deg;
  imu_status.yaw_deg = attitude.yaw_deg;
  imu_status.attitude_update_count++;
}

const IMU_Status *IMU_GetStatus(void)
{
  return &imu_status;
}

uint8_t IMU_CopyLatest(IMU_Sample *out)
{
  uint32_t primask;
  if(out==0 || latest_sample_valid==0U) return 0U;
  primask=__get_PRIMASK(); __disable_irq(); *out=latest_sample; __set_PRIMASK(primask);
  return 1U;
}

void IMU_SetFlightMode(uint8_t enabled)
{
  flight_mode=enabled?1U:0U;
  attitude.integral_x=0.0f; attitude.integral_y=0.0f; attitude.integral_z=0.0f;
}

uint8_t IMU_SetInstallMatrix(const float matrix[3][3])
{
  uint8_t i,j;
  if(!FlightMath_IsRotationMatrix(matrix)) { install_matrix_valid=0U; return 0U; }
  for(i=0U;i<3U;i++) for(j=0U;j<3U;j++) sensor_to_body[i][j]=matrix[i][j];
  install_matrix_valid=1U;
  return 1U;
}
