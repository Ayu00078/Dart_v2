/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "imu_task.h"
#include "openmv_task.h" 
#include "flight_config.h"
#include "flight_math.h"
#include "flight_reference.h"
#include "flight_control.h"
#include "control_allocator.h"
#include "servo_control.h"
#include "servo_limits.h"
#include "flight_log.h"
#include "flight_log_csv.h"
#include "bit_open_control.h"
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
  POWER_WAIT_START_RELEASE,
  POWER_WAIT_PRESS,
  POWER_TIMING_HOLD,
  POWER_WAIT_RELEASE,
  POWER_TIMING_RELEASE
} PowerButtonState;
typedef enum
{
  FLIGHT_IDLE, FLIGHT_WAIT_LAUNCH, FLIGHT_ASCENDING, FLIGHT_LANDING,
  FLIGHT_IMU_ERROR
} FlightState;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define RXBUFFERSIZE 98U
/* Existing endpoint commands used these values; verify actual servo and linkage
   before energizing. Never widen this envelope without hardware validation. */
#define SERVO_MIN_PULSE_US SERVO_PWM_MIN_US
#define SERVO_MAX_PULSE_US SERVO_PWM_MAX_US
#define SERVO_DEFAULT_PULSE_US SERVO_PWM_CENTER_US
#define SERVO_1_TAKEOFF_PULSE_US 1620U
#define SERVO_2_TAKEOFF_PULSE_US 1620U
#define SERVO_3_TAKEOFF_PULSE_US 1620U
#define SERVO_4_TAKEOFF_PULSE_US 1620U
#define SERVO_1_LANDING_PULSE_US 1620U
#define SERVO_2_LANDING_PULSE_US 1620U
#define SERVO_3_LANDING_PULSE_US 1620U
#define SERVO_4_LANDING_PULSE_US 1620U
#define SERVO_PWM_PERIOD_US 20000U
#define FLIGHT_AUTO_ARM_DELAY_MS 0xB4UL
#define ARM_BEEP_LENGTH_MS 150U
#define ARM_BEEP_INTERVAL_MS 300U
#define ARM_BEEP_TOTAL_MS (ARM_BEEP_INTERVAL_MS + ARM_BEEP_LENGTH_MS)
#if (SERVO_DEFAULT_PULSE_US < SERVO_MIN_PULSE_US) || (SERVO_DEFAULT_PULSE_US > SERVO_MAX_PULSE_US) || \
    (SERVO_1_TAKEOFF_PULSE_US < SERVO_MIN_PULSE_US) || (SERVO_1_TAKEOFF_PULSE_US > SERVO_MAX_PULSE_US) || \
    (SERVO_2_TAKEOFF_PULSE_US < SERVO_MIN_PULSE_US) || (SERVO_2_TAKEOFF_PULSE_US > SERVO_MAX_PULSE_US) || \
    (SERVO_3_TAKEOFF_PULSE_US < SERVO_MIN_PULSE_US) || (SERVO_3_TAKEOFF_PULSE_US > SERVO_MAX_PULSE_US) || \
    (SERVO_4_TAKEOFF_PULSE_US < SERVO_MIN_PULSE_US) || (SERVO_4_TAKEOFF_PULSE_US > SERVO_MAX_PULSE_US) || \
    (SERVO_1_LANDING_PULSE_US < SERVO_MIN_PULSE_US) || (SERVO_1_LANDING_PULSE_US > SERVO_MAX_PULSE_US) || \
    (SERVO_2_LANDING_PULSE_US < SERVO_MIN_PULSE_US) || (SERVO_2_LANDING_PULSE_US > SERVO_MAX_PULSE_US) || \
    (SERVO_3_LANDING_PULSE_US < SERVO_MIN_PULSE_US) || (SERVO_3_LANDING_PULSE_US > SERVO_MAX_PULSE_US) || \
    (SERVO_4_LANDING_PULSE_US < SERVO_MIN_PULSE_US) || (SERVO_4_LANDING_PULSE_US > SERVO_MAX_PULSE_US)
#error "Servo preset pulse is outside the configured envelope"
#endif
/* Launch gate: tune acceleration magnitude, duration, and gyro sample span. */
#define FLIGHT_LAUNCH_ACCEL_MPS2 15.0f
#define FLIGHT_LAUNCH_CONFIRM_MS 6U
#define FLIGHT_LAUNCH_MIN_SEQUENCE_DELTA 5U
/* Consecutive positive roll updates required after a negative-to-positive crossing. */
#define FLIGHT_ROLL_POSITIVE_SAMPLES 5U
#define FLIGHT_BEEP_MS 3000U
#define FLIGHT_LANDING_HOLD_MS 5000U
#define BATTERY_ADC_SAMPLE_COUNT 4U
#define BATTERY_ADC_FULL_SCALE 4095U
#define BATTERY_ADC_REFERENCE_MV 3300U
#define BATTERY_DIVIDER_RATIO 4U
#define BUZZER_LOW_PULSE 10U
#define BUZZER_MEDIUM_PULSE 20U
#define BUZZER_HIGH_PULSE 40U
#define POWER_OFF_HOLD_MS 300U
#define POWER_OFF_RELEASE_MS 1000U
#define POWER_RELEASE_BEEP_MS 100U
#define EFFECT_BEEP_LENGTH_MS 180U
#define EFFECT_BEEP_INTERVAL_MS 300U
#define EFFECT_LENGTH_MS ((2U * EFFECT_BEEP_INTERVAL_MS) + EFFECT_BEEP_LENGTH_MS)
#define UART_TX_BUFFER_SIZE 512U
#define IMU_DEBUG_PERIOD_MS 200U
#define OPENMV_ENABLE 0U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static char RxBuffer[RXBUFFERSIZE];
static char command_buffer[RXBUFFERSIZE];
static uint8_t aRxBuffer;
static uint8_t Uart2_Rx_Cnt;
static volatile uint8_t command_ready;
static volatile uint8_t rx_discard;
static FlightState flight_state;
static uint32_t launch_tick;
static uint32_t launch_candidate_tick;
static uint32_t apex_tick;
static uint32_t flight_last_update;
static uint8_t launch_candidate;
static uint8_t roll_was_negative;
static uint8_t roll_positive_count;
static uint8_t apex_event;
static uint8_t servo_output_active = 1U;
static uint8_t battery_report_pending;
static PowerButtonState power_button_state;
static uint32_t power_button_tick;
static uint32_t power_beep_tick;
static uint32_t startup_effect_tick;
static uint8_t startup_effect_active;
static uint32_t boot_tick;
static uint32_t arm_beep_tick;
static uint8_t arm_beep_active;
static uint8_t uart_tx_buffer[UART_TX_BUFFER_SIZE];
static volatile uint8_t uart_tx_busy;
static volatile uint8_t uart_overflow_pending;
static uint32_t uart_tx_drop_count;
static uint32_t imu_debug_tick;
static uint8_t debug_output_enabled = 1U;
static uint32_t openmv_reported_target_count;
static OpenMV_State openmv_reported_state;
static OpenMV_Error openmv_reported_error;
static FlightConfig flight_config;
static FlightReferenceState reference_state;
static FlightControlState control_state;
static FlightStateCode flight_v2_state = FLIGHT_STATE_BOOT_INIT;
static FlightError flight_v2_error = FLIGHT_ERROR_NONE;
static uint32_t v2_imu_ready_tick;
static uint8_t v2_auto_arm_attempted;
static uint32_t v2_last_control_tick;
static uint32_t v2_last_imu_sequence;
static uint32_t v2_last_sample_tick;
static uint32_t v2_last_log_sequence;
static uint32_t v2_candidate_tick;
static uint32_t v2_candidate_sequence;
static uint32_t v2_launch_tick;
static uint8_t v2_candidate;
static float v2_previous_fin[4];
static float v2_fin_model[4];
static ActuatorFeedback v2_feedback;
static uint32_t v2_servo_frame;
static uint32_t v2_allocation_flags;
static uint32_t v2_history_frame;
static uint16_t v2_pulse_history[4][32];
static uint32_t v2_pulse_history_tick[32];
static uint8_t v2_pulse_history_head;
static uint8_t v2_pulse_history_count;
static uint32_t v2_log_tick;
static uint32_t v2_finish_tick;
static uint32_t v2_launch_time_us;
static uint8_t v2_control_valid;
static ControlRequest v2_last_request;
static BitOpenControl bit_open_control;
static uint8_t log_export_active;
static uint32_t log_session;
static uint32_t log_export_crc;
static uint8_t log_csv_active;
static uint8_t log_csv_stage;
static uint8_t log_csv_pending_result;
static uint16_t log_csv_index;
static uint16_t log_csv_count;
static uint32_t log_csv_launch_us;
static const uint8_t uart_reply[] = "ok\r\n";
static const uint8_t uart_error[] = "error\r\n";
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static uint8_t ReadBatteryVoltage(uint32_t *voltage_mv);
static void BatteryReportTask(void);
static void HandleFlightCommand(void);
static uint8_t ArmFlight(uint32_t now);
static uint32_t GetThreeBeepPulse(uint32_t elapsed, uint8_t increasing);
static void UpdateBuzzer(uint32_t now);
static void HandlePowerButton(void);
static uint8_t QueueUartData(const uint8_t *data, uint16_t length);
static void IMUDebugOutputTask(uint32_t now);
static void OpenMVDebugOutputTask(void);
static void V2FlightTask(uint32_t now);
static void V2FlightControlTask(uint32_t now);
static void V2LogTask(uint32_t now);
static int16_t QuantizeLogValue(float value, float scale);
static uint8_t ParseUnsigned(const char *text, uint8_t length, uint32_t *value);
static uint32_t Crc32Update(uint32_t crc, const uint8_t *data, uint32_t length);
static void V2EnterFault(FlightError error);
static void V2FinishFlight(uint32_t now);
static void V2AppendLogSample(const IMU_Sample *sample,uint8_t state,uint8_t control_valid);
static void LogCsvOutputTask(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static int16_t QuantizeLogValue(float value,float scale)
{
  float scaled=value*scale;
  if (!FlightMath_IsFinite(scaled)) { FlightLog_NoteQuantizationClip(); return 0; }
  if (scaled>32767.0f) { FlightLog_NoteQuantizationClip(); return 32767; }
  if (scaled<-32768.0f) { FlightLog_NoteQuantizationClip(); return -32768; }
  return (int16_t)scaled;
}

static void V2AppendLogSample(const IMU_Sample *sample,uint8_t state,uint8_t control_valid)
{
  FlightLogRecord record;
  BitOpenControlLog control_log;
  uint16_t pulse[4];
  uint8_t i;
  if(sample==0) return;
  memset(&record,0,sizeof(record));
  record.time_us=sample->time_us;
  record.imu_sequence_low=(uint8_t)sample->sequence;
  record.control_dt_100us=(uint8_t)((sample->dt_s*1000000.0f)/100.0f);
  record.state_flags=(uint8_t)(state|((sample->flags&IMU_FLAG_VALID)?1U<<3:0U)|
    ((sample->flags&IMU_FLAG_GYRO_CLIPPED)?1U<<4:0U)|
    ((sample->flags&IMU_FLAG_ACCEL_CLIPPED)?1U<<5:0U)|
    ((sample->flags&IMU_FLAG_SAMPLE_GAP)?1U<<6:0U)|
    ((sample->flags&IMU_FLAG_CALIBRATED)?1U<<7:0U));
  record.error_code=(uint8_t)flight_v2_error;
  {
    float gyro[3]={sample->gyro_rps.x,sample->gyro_rps.y,sample->gyro_rps.z};
    float accel[3]={sample->accel_mps2.x,sample->accel_mps2.y,sample->accel_mps2.z};
    for(i=0U;i<3U;i++)
    {
      record.gyro_dps_x10[i]=QuantizeLogValue(gyro[i],572.9578f);
      record.accel_mg[i]=QuantizeLogValue(accel[i],101.9716f);
    }
  }
  BitOpenControl_GetLogData(&bit_open_control,&control_log);
  for(i=0U;i<3U;i++)
  {
    record.face_measured_deg_x10[i]=QuantizeLogValue(control_log.measured_deg[i],10.0f);
    record.face_target_deg_x10[i]=QuantizeLogValue(control_log.target_deg[i],10.0f);
    record.control_error_x10[i]=QuantizeLogValue(control_log.error_deg[i],10.0f);
    record.control_output_x10[i]=QuantizeLogValue(control_valid?control_log.output[i]:0.0f,10.0f);
    if(control_log.kp[i]>2.55f) record.fuzzy_kp_x100[i]=255U;
    else if(control_log.kp[i]>0.0f) record.fuzzy_kp_x100[i]=(uint8_t)(control_log.kp[i]*100.0f+0.5f);
  }
  ServoControl_GetApplied(pulse,0,0);
  for(i=0U;i<4U;i++)
  {
    record.fin_deg_x10[i]=QuantizeLogValue(state==FLIGHT_STATE_FLIGHT?bit_open_control.fin_deg[i]:0.0f,10.0f);
    record.applied_pulse_us[i]=pulse[i];
  }
  record.reserved=(uint8_t)bit_open_control.phase;
  FlightLog_Append(&record);
}

static uint8_t ParseUnsigned(const char *text,uint8_t length,uint32_t *value)
{
  uint8_t i; uint32_t v=0UL;
  if(!text||!value||length==0U) return 0U;
  for(i=0U;i<length;i++)
  {
    uint32_t digit;
    if(text[i]<'0'||text[i]>'9') return 0U;
    digit=(uint32_t)(text[i]-'0');
    if(v>(0xFFFFFFFFUL-digit)/10UL) return 0U;
    v=v*10UL+digit;
  }
  *value=v; return 1U;
}

static uint32_t Crc32Update(uint32_t crc,const uint8_t *data,uint32_t length)
{
  uint32_t i; uint8_t b;
  for(i=0U;i<length;i++)
  {
    crc^=data[i];
    for(b=0U;b<8U;b++) crc=(crc>>1)^((crc&1U)?0xEDB88320UL:0UL);
  }
  return crc;
}

static void V2EnterFault(FlightError error)
{
  if(flight_v2_state==FLIGHT_STATE_LAUNCH_GUARD || flight_v2_state==FLIGHT_STATE_FLIGHT ||
     flight_v2_state==FLIGHT_STATE_FINISHED)
  {
    uint8_t i;
    /* In flight, reject this update and keep the last published command. */
    flight_v2_error=error; v2_control_valid=0U;
    for(i=0U;i<4U;i++) bit_open_control.fin_deg[i]=v2_previous_fin[i]*57.295779513f;
    return;
  }
  flight_v2_state=FLIGHT_STATE_FAULT;
  flight_v2_error=error;
  FlightLog_SetLastError((uint8_t)error);
  IMU_SetFlightMode(0U);
  (void)ServoControl_Stop();
  FlightLog_Freeze((uint8_t)error);
}

static void V2FinishFlight(uint32_t now)
{
  if(flight_v2_state!=FLIGHT_STATE_FLIGHT) return;
  flight_v2_state=FLIGHT_STATE_FINISHED;
  v2_finish_tick=now; v2_log_tick=now;
  IMU_SetFlightMode(0U);
  if(!ServoControl_Stop()) V2EnterFault(FLIGHT_ERROR_ALLOCATOR);
  else servo_output_active=0U;
}

static uint8_t ReadBatteryVoltage(uint32_t *voltage_mv)
{
  uint32_t sum = 0U;
  uint32_t i;

  if (voltage_mv == NULL) return 0U;
  for (i = 0U; i < BATTERY_ADC_SAMPLE_COUNT; i++)
  {
    if (HAL_ADC_Start(&hadc1) != HAL_OK)
    {
      (void)HAL_ADC_Stop(&hadc1);
      return 0U;
    }
    if (HAL_ADC_PollForConversion(&hadc1, 1U) != HAL_OK)
    {
      (void)HAL_ADC_Stop(&hadc1);
      return 0U;
    }
    sum += HAL_ADC_GetValue(&hadc1);
    if (HAL_ADC_Stop(&hadc1) != HAL_OK) return 0U;
  }
  *voltage_mv = (((sum / BATTERY_ADC_SAMPLE_COUNT) *
                  BATTERY_ADC_REFERENCE_MV * BATTERY_DIVIDER_RATIO) +
                 (BATTERY_ADC_FULL_SCALE / 2U)) / BATTERY_ADC_FULL_SCALE;
  return 1U;
}

static void BatteryReportTask(void)
{
  char message[UART_TX_BUFFER_SIZE];
  uint32_t voltage_mv;
  int length;

  if ((battery_report_pending == 0U) || (uart_tx_busy != 0U) ||
      log_csv_active || log_csv_pending_result) return;
  if (ReadBatteryVoltage(&voltage_mv) != 0U)
  {
    length = snprintf(message, sizeof(message), "Battery:%lu.%02luV\r\n",
                      (unsigned long)(voltage_mv / 1000U),
                      (unsigned long)((voltage_mv % 1000U) / 10U));
  }
  else length = snprintf(message, sizeof(message), "Battery ADC error\r\n");
  if ((length > 0) && ((uint32_t)length < sizeof(message)) &&
      (QueueUartData((const uint8_t *)message, (uint16_t)length) != 0U))
    battery_report_pending = 0U;
}

static uint32_t GetThreeBeepPulse(uint32_t elapsed, uint8_t increasing)
{
  static const uint32_t increasing_pulses[3] =
  {
    BUZZER_LOW_PULSE, BUZZER_MEDIUM_PULSE, BUZZER_HIGH_PULSE
  };
  static const uint32_t decreasing_pulses[3] =
  {
    BUZZER_HIGH_PULSE, BUZZER_MEDIUM_PULSE, BUZZER_LOW_PULSE
  };
  uint32_t beep_index = elapsed / EFFECT_BEEP_INTERVAL_MS;

  if ((beep_index >= 3U) ||
      ((elapsed % EFFECT_BEEP_INTERVAL_MS) >= EFFECT_BEEP_LENGTH_MS))
  {
    return 0U;
  }

  return increasing ? increasing_pulses[beep_index]
                    : decreasing_pulses[beep_index];
}

static void UpdateBuzzer(uint32_t now)
{
  uint32_t pulse;

  if ((apex_event != 0U) && ((uint32_t)(now - apex_tick) < FLIGHT_BEEP_MS))
  {
    pulse = BUZZER_HIGH_PULSE;
  }
  else if (power_button_state == POWER_WAIT_RELEASE)
  {
    pulse = ((uint32_t)(now - power_beep_tick) < POWER_RELEASE_BEEP_MS)
              ? BUZZER_HIGH_PULSE : 0U;
  }
  else if (power_button_state == POWER_TIMING_RELEASE)
  {
    pulse = GetThreeBeepPulse((uint32_t)(now - power_button_tick), 0U);
  }
  else if (arm_beep_active != 0U)
  {
    uint32_t elapsed = (uint32_t)(now - arm_beep_tick);
    if (elapsed < ARM_BEEP_TOTAL_MS)
    {
      pulse = ((elapsed < ARM_BEEP_LENGTH_MS) ||
               ((elapsed >= ARM_BEEP_INTERVAL_MS) &&
                (elapsed < ARM_BEEP_TOTAL_MS))) ? BUZZER_HIGH_PULSE : 0U;
    }
    else
    {
      arm_beep_active = 0U;
      pulse = 0U;
    }
  }
  else if (startup_effect_active != 0U)
  {
    uint32_t elapsed = (uint32_t)(now - startup_effect_tick);

    if (elapsed < EFFECT_LENGTH_MS)
    {
      pulse = GetThreeBeepPulse(elapsed, 1U);
    }
    else
    {
      startup_effect_active = 0U;
      pulse = 0U;
    }
  }
  else
  {
    pulse = 0U;
  }

  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, pulse);
}

static void HandlePowerButton(void)
{
  GPIO_PinState button = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1);
  uint32_t now = HAL_GetTick();

  switch (power_button_state)
  {
    case POWER_WAIT_START_RELEASE:
      if (button == GPIO_PIN_RESET)
      {
        power_button_state = POWER_WAIT_PRESS;
      }
      break;

    case POWER_WAIT_PRESS:
      if (button == GPIO_PIN_SET)
      {
        power_button_tick = now;
        power_button_state = POWER_TIMING_HOLD;
      }
      break;

    case POWER_TIMING_HOLD:
      if (button == GPIO_PIN_RESET)
      {
        power_button_state = POWER_WAIT_PRESS;
      }
      else if ((uint32_t)(now - power_button_tick) >= POWER_OFF_HOLD_MS)
      {
        power_beep_tick = now;
        power_button_state = POWER_WAIT_RELEASE;
      }
      break;

    case POWER_WAIT_RELEASE:
      if (button == GPIO_PIN_RESET)
      {
        power_button_tick = now;
        power_button_state = POWER_TIMING_RELEASE;
      }
      break;

    case POWER_TIMING_RELEASE:
      if (button == GPIO_PIN_SET)
      {
        power_button_state = POWER_WAIT_RELEASE;
      }
      else if ((uint32_t)(now - power_button_tick) >= POWER_OFF_RELEASE_MS)
      {
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 0U);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
        while (1)
        {
          /* Keep the power-off request asserted until the supply is removed. */
        }
      }
      break;

    default:
      power_button_state = POWER_WAIT_START_RELEASE;
      break;
  }
}

static uint8_t QueueUartData(const uint8_t *data, uint16_t length)
{
  HAL_StatusTypeDef result;
  uint32_t primask;

  if ((data == NULL) || (length == 0U) || (length > UART_TX_BUFFER_SIZE))
  {
    return 0U;
  }

  primask=__get_PRIMASK();
  __disable_irq();
  if (uart_tx_busy != 0U)
  {
    __set_PRIMASK(primask);
    uart_tx_drop_count++;
    return 0U;
  }
  memcpy(uart_tx_buffer, data, length);
  uart_tx_busy = 1U;
  result = HAL_UART_Transmit_IT(&huart2, uart_tx_buffer, length);
  if (result != HAL_OK)
  {
    uart_tx_busy = 0U;
  }
  __set_PRIMASK(primask);
  return (result == HAL_OK) ? 1U : 0U;
}

static void LogCsvOutputTask(void)
{
  char message[UART_TX_BUFFER_SIZE];
  uint16_t length;
  int n;
  if (uart_tx_busy) return;
  if (log_csv_pending_result)
  {
    static const uint8_t cancelled[]="CSV_CANCELLED\r\n";
    static const uint8_t error[]="ERR CSV_RECORD\r\n";
    const uint8_t *reply=(log_csv_pending_result==1U)?cancelled:error;
    uint16_t size=(log_csv_pending_result==1U)?(uint16_t)(sizeof(cancelled)-1U):
                                                (uint16_t)(sizeof(error)-1U);
    if (QueueUartData(reply,size)) log_csv_pending_result=0U;
    return;
  }
  if (!log_csv_active) return;
  if (log_csv_stage==0U)
  {
    n=snprintf(message,sizeof(message),"CSV_BEGIN,%u,%lu\r\n",
      (unsigned int)log_csv_count,(unsigned long)log_csv_launch_us);
    if(n>0 && (uint32_t)n<sizeof(message) &&
       QueueUartData((const uint8_t *)message,(uint16_t)n)) log_csv_stage=1U;
  }
  else if (log_csv_stage==1U)
  {
    static const uint8_t header[]=FLIGHT_LOG_CSV_HEADER;
    if (QueueUartData(header,(uint16_t)(sizeof(header)-1U))) log_csv_stage=2U;
  }
  else if (log_csv_stage==2U)
  {
    FlightLogRecord record;
    if(log_csv_index>=log_csv_count) { log_csv_stage=3U; return; }
    if(!FlightLog_Get(log_csv_index,&record) ||
       !FlightLogCsv_FormatRow(&record,log_csv_index,log_csv_launch_us,
                               message,sizeof(message),&length))
    { log_csv_active=0U; log_csv_pending_result=2U; return; }
    if(QueueUartData((const uint8_t *)message,length)) log_csv_index++;
  }
  else if (log_csv_stage==3U)
  {
    n=snprintf(message,sizeof(message),"CSV_END,%u\r\n",(unsigned int)log_csv_count);
    if(n>0 && (uint32_t)n<sizeof(message) &&
       QueueUartData((const uint8_t *)message,(uint16_t)n)) log_csv_stage=4U;
  }
  else log_csv_active=0U;
}

static uint8_t ArmFlight(uint32_t now)
{
  const IMU_Status *status = IMU_GetStatus();

  if ((flight_v2_state != FLIGHT_STATE_BENCH) ||
      !FlightConfig_Validate(&flight_config) ||
      FlightLog_IsFrozen() || (FlightLog_Count()!=0U) ||
      (flight_state == FLIGHT_ASCENDING) ||
      (status->state != IMU_STATE_RUNNING) ||
      ((apex_event != 0U) &&
       ((uint32_t)(now - apex_tick) < FLIGHT_LANDING_HOLD_MS))) return 0U;

  servo_output_active = 1U;
  flight_state = FLIGHT_WAIT_LAUNCH;
  flight_v2_state = FLIGHT_STATE_WAIT_LAUNCH;
  flight_v2_error = FLIGHT_ERROR_NONE;
  v2_control_valid = 0U;
  v2_auto_arm_attempted = 1U;
  arm_beep_tick = now;
  arm_beep_active = 1U;
  v2_candidate = 0U;
  v2_last_imu_sequence = 0UL;
  v2_last_sample_tick = now;
  v2_last_log_sequence = 0UL;
  memset(&v2_feedback, 0, sizeof(v2_feedback));
  memset(v2_previous_fin, 0, sizeof(v2_previous_fin));
  memset(v2_fin_model, 0, sizeof(v2_fin_model));
  v2_pulse_history_head=0U; v2_pulse_history_count=0U;
  v2_allocation_flags=0UL;
  FlightReference_ClearAnchor(&reference_state);
  FlightControl_Reset(&control_state);
  BitOpenControl_Reset(&bit_open_control);
  launch_candidate = 0U;
  roll_was_negative = 0U;
  roll_positive_count = 0U;
  apex_event = 0U;
  flight_last_update = status->attitude_update_count;
  return 1U;
}

static void HandleFlightCommand(void)
{
  char line[RXBUFFERSIZE];
  uint8_t length;
  uint8_t number;
  uint8_t index;
  uint32_t pulse = 0U;
  uint8_t valid = 1U;
  uint8_t i;
  uint8_t digits = 0U;

  if (command_ready == 0U)
  {
    return;
  }
  {
  uint32_t primask=__get_PRIMASK();
  __disable_irq();
  length = command_ready;
  memcpy(line, command_buffer, length);
  command_ready = 0U;
  __set_PRIMASK(primask);
  }
  line[length] = '\0';
  if(log_csv_active || log_csv_pending_result)
  {
    if(strcmp(line,"log cancel")==0)
    { log_csv_active=0U; log_csv_pending_result=1U; }
    return;
  }
  if(log_export_active && strcmp(line,"log cancel")!=0 &&
     !(length>=9U&&memcmp(line,"log read ",9U)==0))
  { static const uint8_t e[]="ERR EXPORT_ACTIVE\r\n"; (void)QueueUartData(e,sizeof(e)-1U); return; }
  if ((length == 1U) && (line[0] == '1'))
  {
    static const uint8_t off[]="DEBUG OFF\r\n";
    static const uint8_t on[]="DEBUG ON\r\n";
    const uint8_t *reply=debug_output_enabled?off:on;
    uint16_t reply_length=debug_output_enabled?(uint16_t)(sizeof(off)-1U):(uint16_t)(sizeof(on)-1U);
    if(QueueUartData(reply,reply_length)) debug_output_enabled=(uint8_t)!debug_output_enabled;
    return;
  }
  if (strcmp(line,"log info")==0)
  {
    char response[96]; int n=snprintf(response,sizeof(response),
      "OK LOG count:%u frozen:%u clips:%lu\r\n",(unsigned int)FlightLog_Count(),
      (unsigned int)FlightLog_IsFrozen(),(unsigned long)FlightLog_QuantizationClips());
    if(n>0&&(uint32_t)n<sizeof(response)) (void)QueueUartData((const uint8_t *)response,(uint16_t)n);
    return;
  }
  if (strcmp(line,"log clear")==0)
  {
    if((flight_v2_state==FLIGHT_STATE_BENCH||flight_v2_state==FLIGHT_STATE_FINISHED)&&
       !log_export_active && FlightLog_IsFrozen()) { FlightLog_Clear(); (void)QueueUartData(uart_reply,sizeof(uart_reply)-1U); }
    else (void)QueueUartData(uart_error,sizeof(uart_error)-1U);
    return;
  }
  if (strcmp(line,"log cancel")==0)
  { log_export_active=0U; (void)QueueUartData(uart_reply,sizeof(uart_reply)-1U); return; }
  if (strcmp(line,"log begin")==0)
  {
    uint8_t bytes[64]; uint16_t r; uint32_t crc=0xFFFFFFFFUL;
    if(!FlightLog_IsFrozen()||FlightLog_Count()==0U)
    { static const uint8_t e[]="ERR LOG_NOT_FROZEN\r\n"; (void)QueueUartData(e,sizeof(e)-1U); return; }
    for(r=0U;r<FlightLog_Count();r++)
    { (void)FlightLog_SerializeRecord(r,bytes); crc=Crc32Update(crc,bytes,64U); }
    log_export_crc=crc^0xFFFFFFFFUL; log_session=HAL_GetTick()^FlightConfig_Fingerprint(&flight_config);
    log_export_active=1U;
    {
      char response[96]; int n=snprintf(response,sizeof(response),"OK LOG %lu %lu %08lX\r\n",
        (unsigned long)log_session,(unsigned long)FlightLog_Count()*64UL,(unsigned long)log_export_crc);
      if(n>0&&(uint32_t)n<sizeof(response)) (void)QueueUartData((const uint8_t *)response,(uint16_t)n);
    }
    return;
  }
  if(length>=10U&&memcmp(line,"log read ",9U)==0)
  {
    uint8_t split=9U; uint32_t offset,requested,crc; uint8_t frame[152]; uint16_t j;
    while(split<length&&line[split]!=' ') split++;
    if(!log_export_active||split==length||
       !ParseUnsigned(&line[9],(uint8_t)(split-9U),&offset)||
       !ParseUnsigned(&line[split+1U],(uint8_t)(length-split-1U),&requested)||
       requested==0U||requested>128U||offset>FlightLog_Count()*64UL||
       requested>FlightLog_Count()*64UL-offset)
    { static const uint8_t e[]="ERR LOG_RANGE\r\n"; (void)QueueUartData(e,sizeof(e)-1U); return; }
    frame[0]='D';frame[1]='L';frame[2]='G';frame[3]='2';frame[4]=2U;frame[5]=1U;
    frame[6]=20U;frame[7]=0U;
    for(j=0U;j<4U;j++) frame[8U+j]=(uint8_t)(log_session>>(8U*j));
    for(j=0U;j<4U;j++) frame[12U+j]=(uint8_t)(offset>>(8U*j));
    frame[16]=(uint8_t)requested;frame[17]=0U;frame[18]=0U;frame[19]=0U;
    for(j=0U;j<requested;j++)
    {
      uint32_t absolute=offset+j; uint8_t record[64];
      (void)FlightLog_SerializeRecord((uint16_t)(absolute/64UL),record);
      frame[20U+j]=record[absolute%64UL];
    }
    crc=Crc32Update(0xFFFFFFFFUL,frame,20UL+requested)^0xFFFFFFFFUL;
    for(j=0U;j<4U;j++) frame[20U+requested+j]=(uint8_t)(crc>>(8U*j));
    if(!QueueUartData(frame,(uint16_t)(24U+requested)))
    { static const uint8_t e[]="ERR BUSY\r\n"; (void)QueueUartData(e,sizeof(e)-1U); }
    return;
  }
  if (strcmp(line, "status") == 0)
  {
    char response[96];
    int n=snprintf(response,sizeof(response),"state:%u error:%u config:%s\r\n",
      (unsigned int)flight_v2_state,(unsigned int)flight_v2_error,
      FlightConfig_Validate(&flight_config)?"CALIBRATED":"CONFIG_UNCALIBRATED");
    if(n>0 && (uint32_t)n<sizeof(response)) (void)QueueUartData((const uint8_t *)response,(uint16_t)n);
    return;
  }
  if (strcmp(line, "arm") == 0) line[0]='5';
  if (strcmp(line, "disarm") == 0)
  {
    /* A disarm before the deadline cancels this boot's automatic arm. */
    v2_auto_arm_attempted=1U;
    if (flight_v2_state==FLIGHT_STATE_WAIT_LAUNCH)
    { flight_v2_state=FLIGHT_STATE_BENCH; FlightLog_Freeze(3U); }
    else if (flight_v2_state==FLIGHT_STATE_FLIGHT) V2FinishFlight(HAL_GetTick());
    valid=(flight_v2_state==FLIGHT_STATE_BOOT_INIT||
           flight_v2_state==FLIGHT_STATE_CALIBRATING||
           flight_v2_state==FLIGHT_STATE_BENCH||
           flight_v2_state==FLIGHT_STATE_FINISHED)?1U:0U;
    (void)QueueUartData(valid?uart_reply:uart_error,valid?(sizeof(uart_reply)-1U):(sizeof(uart_error)-1U));
    return;
  }
  if ((length == 1U) && (line[0] == '0'))
  {
    uint16_t r;
    FlightLogRecord record;
    if(!FlightLog_IsFrozen() || FlightLog_Count()==0U)
    { static const uint8_t e[]="ERR LOG_NOT_FROZEN\r\n"; (void)QueueUartData(e,sizeof(e)-1U); return; }
    for(r=0U;r<FlightLog_Count();r++)
    {
      if(FlightLog_Get(r,&record) &&
         (record.state_flags&7U)==FLIGHT_STATE_LAUNCH_GUARD) break;
    }
    if(r>=FlightLog_Count())
    { static const uint8_t e[]="ERR NO_FLIGHT\r\n"; (void)QueueUartData(e,sizeof(e)-1U); return; }
    log_csv_launch_us=record.time_us;
    log_csv_count=FlightLog_Count();
    log_csv_index=0U; log_csv_stage=0U; log_csv_active=1U;
    return;
  }
  if (strcmp(line,"battery")==0)
  {
    if(flight_v2_state==FLIGHT_STATE_FLIGHT||flight_v2_state==FLIGHT_STATE_LAUNCH_GUARD)
      (void)QueueUartData(uart_error,sizeof(uart_error)-1U);
    else battery_report_pending = 1U;
    return;
  }
  if ((length == 1U) && (line[0] == '5'))
  {
    valid = ArmFlight(HAL_GetTick());
  }
  else if ((length >= 6U) && (line[0] >= '1') && (line[0] <= '9') &&
           (line[1] == ' '))
  {
    number = (uint8_t)(line[0] - '0');
    valid = (number >= 1U && number <= 4U) ? 1U : 0U;
    for (i = 2U; i < length; i++)
    {
      if ((line[i] < '0') || (line[i] > '9') || (pulse > SERVO_PWM_PERIOD_US))
      {
        valid = 0U;
        break;
      }
      pulse = pulse * 10U + (uint32_t)(line[i] - '0');
      digits++;
    }
    if ((digits == 0U) ||
        (pulse < SERVO_MIN_PULSE_US) || (pulse > SERVO_MAX_PULSE_US) ||
        (pulse >= SERVO_PWM_PERIOD_US)) valid = 0U;
    if (valid != 0U)
    {
      index = (uint8_t)(number - 1U);
      if ((flight_v2_state != FLIGHT_STATE_BENCH) ||
          !FlightConfig_Validate(&flight_config)) valid = 0U;
      else
      {
        uint16_t current[4]; uint8_t j; float fin[4]; float delta,k;
        ServoControl_GetApplied(current,0,0);
        for (j=0U;j<4U;j++)
        {
          delta=(float)current[j]-flight_config.servo_trim_us[j];
          k=(delta*flight_config.servo_direction[j]>=0.0f)?flight_config.servo_us_per_rad_pos[j]:flight_config.servo_us_per_rad_neg[j];
          fin[j]=delta/(flight_config.servo_direction[j]*k);
        }
        delta=(float)pulse-flight_config.servo_trim_us[index];
        k=(delta*flight_config.servo_direction[index]>=0.0f)?flight_config.servo_us_per_rad_pos[index]:flight_config.servo_us_per_rad_neg[index];
        fin[index]=delta/(flight_config.servo_direction[index]*k);
        valid=(fin[index]>=flight_config.fin_min_rad[index]&&fin[index]<=flight_config.fin_max_rad[index])?1U:0U;
        if(valid) valid=ServoControl_Publish(fin);
      }
    }
  }
  else valid = 0U;
  (void)QueueUartData(valid ? uart_reply : uart_error,
                      valid ? (sizeof(uart_reply) - 1U) : (sizeof(uart_error) - 1U));
}

/* Logging has its own cadence, including failed control iterations. */
static void V2LogTask(uint32_t now)
{
  IMU_Sample sample;
  uint8_t fresh;
  if(flight_v2_state!=FLIGHT_STATE_LAUNCH_GUARD &&
     flight_v2_state!=FLIGHT_STATE_FLIGHT && flight_v2_state!=FLIGHT_STATE_FINISHED) return;
  if(FlightLog_IsFrozen() || (uint32_t)(now-v2_log_tick)<FLIGHT_LOG_PERIOD_MS) return;
  memset(&sample,0,sizeof(sample));
  fresh=IMU_CopyLatest(&sample);
  fresh=(uint8_t)(fresh && sample.sequence!=v2_last_log_sequence &&
                 IMU_GetStatus()->state==IMU_STATE_RUNNING &&
                 IMU_GetStatus()->error==BMI088_OK);
  v2_last_log_sequence=sample.sequence;
  if(!fresh)
  {
    sample.flags&=~IMU_FLAG_VALID; sample.flags|=IMU_FLAG_SAMPLE_GAP; sample.dt_s=0.0f;
  }
  /* Scheduler time keeps advancing even if the cached IMU timestamp stops. */
  sample.time_us=v2_launch_time_us+(uint32_t)(now-v2_launch_tick)*1000UL;
  V2AppendLogSample(&sample,(uint8_t)flight_v2_state,(uint8_t)(fresh && v2_control_valid));
  v2_log_tick=now;
}

static void V2FlightTask(uint32_t now)
{
  /* The flight deadline must not depend on receiving another IMU sample. */
  if((flight_v2_state==FLIGHT_STATE_LAUNCH_GUARD || flight_v2_state==FLIGHT_STATE_FLIGHT) &&
     (uint32_t)(now-v2_launch_tick)>=4000U)
  {
    flight_v2_state=FLIGHT_STATE_FLIGHT;
    bit_open_control.phase=BIT_OPEN_PHASE_FINISHED;
    v2_control_valid=0U; V2FinishFlight(now);
  }
  V2FlightControlTask(now);
  V2LogTask(now);
  if(flight_v2_state==FLIGHT_STATE_FINISHED &&
     (uint32_t)(now-v2_finish_tick)>=500U) FlightLog_Freeze(2U);
}

static void V2FlightControlTask(uint32_t now)
{
  IMU_Sample sample;
  if((flight_v2_state==FLIGHT_STATE_WAIT_LAUNCH||
      flight_v2_state==FLIGHT_STATE_LAUNCH_GUARD||
      flight_v2_state==FLIGHT_STATE_FLIGHT) &&
     (IMU_GetStatus()->state!=IMU_STATE_RUNNING || IMU_GetStatus()->error!=BMI088_OK))
  {
    v2_last_control_tick=now;
    V2EnterFault(IMU_GetStatus()->error==BMI088_ERROR_GYRO_CLIPPED?
                 FLIGHT_ERROR_IMU_CLIPPED:FLIGHT_ERROR_IMU_STALE); return;
  }
  if (flight_v2_state==FLIGHT_STATE_FINISHED)
  {
    return;
  }
  if (flight_v2_state==FLIGHT_STATE_BOOT_INIT||
      flight_v2_state==FLIGHT_STATE_CALIBRATING)
  {
    if (IMU_GetStatus()->state==IMU_STATE_RUNNING)
    { flight_v2_state=FLIGHT_STATE_BENCH; v2_imu_ready_tick=now; }
    else if (IMU_GetStatus()->state==IMU_STATE_CALIBRATING) flight_v2_state=FLIGHT_STATE_CALIBRATING;
    else if (IMU_GetStatus()->state==IMU_STATE_ERROR)
    { V2EnterFault(FLIGHT_ERROR_IMU_STALE); }
    return;
  }
  if (flight_v2_state==FLIGHT_STATE_BENCH &&
      IMU_GetStatus()->state==IMU_STATE_ERROR)
  { V2EnterFault(FLIGHT_ERROR_IMU_STALE); return; }
  if (flight_v2_state==FLIGHT_STATE_BENCH && !v2_auto_arm_attempted &&
      FLIGHT_AUTO_ARM_DELAY_MS != 0xFFFFFFFFUL &&
      (uint32_t)(now-v2_imu_ready_tick)>=FLIGHT_AUTO_ARM_DELAY_MS)
  {
    v2_auto_arm_attempted=1U;
    (void)ArmFlight(now);
    return;
  }
  if (flight_v2_state==FLIGHT_STATE_WAIT_LAUNCH)
  {
    if ((uint32_t)(now-v2_log_tick)>=FLIGHT_LOG_PERIOD_MS)
    {
      IMU_Sample log_sample;
      if (IMU_CopyLatest(&log_sample) && log_sample.sequence!=v2_last_log_sequence)
      {
        V2AppendLogSample(&log_sample,(uint8_t)flight_v2_state,0U);
        v2_last_log_sequence=log_sample.sequence;
      }
      v2_log_tick=now;
    }
    if (!IMU_CopyLatest(&sample)||sample.sequence==v2_last_imu_sequence) return;
    v2_last_imu_sequence=sample.sequence;
    v2_last_sample_tick=now;
    BitOpenControl_ObservePrelaunch(&bit_open_control,&sample);
    if (FlightMath_VecNorm(sample.accel_mps2)>=FLIGHT_LAUNCH_ACCEL_MPS2)
    {
      if (!v2_candidate)
      {
        /* Freeze the latest valid WAIT_LAUNCH attitude; no static-window gate. */
        if(!(sample.flags&IMU_FLAG_VALID) ||
           (!reference_state.anchor_valid &&
            !FlightReference_SetAnchor(&reference_state,sample.q_nb)))
        { V2EnterFault(FLIGHT_ERROR_MATH); return; }
        v2_candidate=1U; v2_candidate_tick=now; v2_candidate_sequence=sample.sequence;
      }
      else if ((uint32_t)(now-v2_candidate_tick)>=FLIGHT_LAUNCH_CONFIRM_MS &&
               (uint32_t)(sample.sequence-v2_candidate_sequence)>=FLIGHT_LAUNCH_MIN_SEQUENCE_DELTA)
      {
        v2_candidate=0U; v2_launch_tick=now; flight_v2_state=FLIGHT_STATE_LAUNCH_GUARD;
        v2_launch_time_us=sample.time_us;
        FlightLog_Trigger();
        IMU_SetFlightMode(1U); FlightControl_Reset(&control_state);
        bit_open_control.last_sequence=0xFFFFFFFFUL;
        FlightReference_Reset(&reference_state,sample.q_nb);
      }
    }
    else
    {
      v2_candidate=0U;
      if(!(sample.flags&IMU_FLAG_VALID) ||
         !FlightReference_SetAnchor(&reference_state,sample.q_nb))
      { V2EnterFault(FLIGHT_ERROR_MATH); return; }
    }
    return;
  }
  if (flight_v2_state==FLIGHT_STATE_LAUNCH_GUARD)
  {
    if ((uint32_t)(now-v2_launch_tick)>=80U)
    {
      uint16_t pulse[4];
      if (!IMU_CopyLatest(&sample)) { V2EnterFault(FLIGHT_ERROR_IMU_STALE); return; }
      FlightReference_Reset(&reference_state,sample.q_nb);
      ServoControl_GetApplied(pulse,&v2_servo_frame,0);
      v2_last_control_tick=now; flight_v2_state=FLIGHT_STATE_FLIGHT;
    }
    return;
  }
  if (flight_v2_state!=FLIGHT_STATE_FLIGHT) return;
  if ((uint32_t)(now-v2_last_control_tick)<5U) return;
  {
    uint32_t elapsed=(uint32_t)(now-v2_last_control_tick);
    v2_last_control_tick=now;
    if(elapsed>=20U) { V2EnterFault(FLIGHT_ERROR_IMU_STALE); return; }
    if(elapsed>10U) return;
    if(!IMU_CopyLatest(&sample)||sample.sequence==v2_last_imu_sequence)
    {
      if((uint32_t)(now-v2_last_sample_tick)>=20U)
      { V2EnterFault(FLIGHT_ERROR_IMU_STALE); }
      return;
    }
    v2_last_sample_tick=now;
    if(!(sample.flags&IMU_FLAG_VALID))
    { V2EnterFault(FLIGHT_ERROR_IMU_STALE); return; }
    if(sample.flags&IMU_FLAG_GYRO_CLIPPED)
    { V2EnterFault(FLIGHT_ERROR_IMU_CLIPPED); return; }
    v2_last_imu_sequence=sample.sequence;
    {
      float bit_fin[4];
      uint8_t weightless=(sample.accel_mps2.x*sample.accel_mps2.x+
                          sample.accel_mps2.y*sample.accel_mps2.y+
                          sample.accel_mps2.z*sample.accel_mps2.z < 4.0f)?1U:0U;
      if(!BitOpenControl_Update(&bit_open_control,&sample,&flight_config,
             (uint32_t)(now-v2_launch_tick),weightless,bit_fin))
      { V2EnterFault(FLIGHT_ERROR_MATH); return; }
      if(bit_open_control.phase==BIT_OPEN_PHASE_FINISHED)
      { V2FinishFlight(now); return; }
      if(!ServoControl_Publish(bit_fin))
      { V2EnterFault(FLIGHT_ERROR_ALLOCATOR); return; }
      memcpy(v2_previous_fin,bit_fin,sizeof(v2_previous_fin));
      v2_control_valid=1U;
      return;
    }
    /* Legacy reference/control/allocator path is retained for comparison only;
       the open-source controller above owns the PWM frame. */
#if 0
    float dt=(float)elapsed*0.001f;
    AttitudeReference ref; ControlRequest req; AllocationResult allocation;
    uint16_t pulses[4]; uint32_t frame,commit_tick; uint8_t i;
    if (!FlightReference_Update(&flight_config,&reference_state,dt,
          (float)(now-v2_launch_tick)*0.001f,&ref) ||
        !FlightControl_Update(&flight_config,&sample,&ref,&v2_feedback,dt,
          &control_state,&req))
    { V2EnterFault(FLIGHT_ERROR_MATH); return; }
    ServoControl_GetApplied(pulses,&frame,&commit_tick);
    if(frame!=v2_history_frame)
    {
      v2_pulse_history_tick[v2_pulse_history_head]=commit_tick;
      for(i=0U;i<4U;i++) v2_pulse_history[i][v2_pulse_history_head]=pulses[i];
      v2_pulse_history_head=(uint8_t)((v2_pulse_history_head+1U)%32U);
      if(v2_pulse_history_count<32U) v2_pulse_history_count++;
      v2_history_frame=frame;
    }
    {
      uint8_t i,j; float fin[4];
      for(i=0U;i<4U;i++)
      {
        uint8_t h; uint16_t delayed=pulses[i];
        uint32_t delay_ms=(uint32_t)(flight_config.servo_delay_s[i]*1000.0f);
        uint32_t best_age=0xFFFFFFFFUL;
        for(h=0U;h<v2_pulse_history_count;h++)
        {
          uint8_t slot=(uint8_t)((v2_pulse_history_head+31U-h)%32U);
          uint32_t age=(uint32_t)(now-v2_pulse_history_tick[slot]);
          if(age>=delay_ms && age<best_age) { best_age=age; delayed=v2_pulse_history[i][slot]; }
        }
        float delta=(float)delayed-flight_config.servo_trim_us[i];
        float k=(delta*flight_config.servo_direction[i]>=0.0f)?
                flight_config.servo_us_per_rad_pos[i]:flight_config.servo_us_per_rad_neg[i];
        float target=delta/(flight_config.servo_direction[i]*k);
        float tau=flight_config.servo_tau_s[i];
        float step=(tau>0.0f)?((target-v2_fin_model[i])*dt/tau):0.0f;
        float rate=flight_config.fin_rate_max_rps[i];
        if(step>rate*dt) step=rate*dt;
        if(step< -rate*dt) step= -rate*dt;
        v2_fin_model[i]+=step;
        v2_previous_fin[i]=target;
        fin[i]=v2_fin_model[i];
      }
      v2_feedback.accel_applied_model.x=0.0f;
      v2_feedback.accel_applied_model.y=0.0f;
      v2_feedback.accel_applied_model.z=0.0f;
      for(i=0U;i<3U;i++) for(j=0U;j<4U;j++)
      {
        float *component=(i==0U)?&v2_feedback.accel_applied_model.x:
                         ((i==1U)?&v2_feedback.accel_applied_model.y:&v2_feedback.accel_applied_model.z);
        *component+=flight_config.servo_e[i][j]*fin[j];
      }
      for(i=0U;i<4U;i++) v2_feedback.pulse_applied_us[i]=pulses[i];
    }
    if (frame!=v2_servo_frame)
    {
      /* Keep the first target for this PWM frame; a zero-elapsed update would
         otherwise replace it with the previous applied position. */
      if (!ControlAllocator_Update(&flight_config,req.accel_request,dt,v2_previous_fin,
            (float)(frame-v2_servo_frame)*0.020f,&allocation) ||
          !ServoControl_Publish(allocation.fin_rad))
      { V2EnterFault(FLIGHT_ERROR_ALLOCATOR); return; }
      v2_feedback.accel_command_model.x=allocation.achieved.x;
      v2_feedback.accel_command_model.y=allocation.achieved.y;
      v2_feedback.accel_command_model.z=allocation.achieved.z;
      v2_allocation_flags=allocation.flags;
      v2_servo_frame=frame;
    }
    v2_last_request=req;
    {
    if ((uint32_t)(now-v2_launch_tick)>=4000U)
    { V2FinishFlight(now); }
#endif
  }
}

static void IMUDebugOutputTask(uint32_t now)
{
  const IMU_Status *status;
  char message[UART_TX_BUFFER_SIZE];
  int length;
  int32_t roll;
  int32_t pitch;
  int32_t yaw;

  if (!debug_output_enabled || log_export_active || log_csv_active || log_csv_pending_result ||
      (uint32_t)(now - imu_debug_tick) < IMU_DEBUG_PERIOD_MS)
  {
    return;
  }
  imu_debug_tick = now;
  status = IMU_GetStatus();
  roll = (int32_t)(status->roll_deg * 10.0f);
  pitch = (int32_t)(status->pitch_deg * 10.0f);
  yaw = (int32_t)(status->yaw_deg * 10.0f);
  /* R/P/Y remain in tenths of a degree for existing parsers; X/Y/Z are
     the same Euler angles (roll/pitch/yaw) formatted in degrees. */
  length = snprintf(message, sizeof(message),
                     "ms:%lu F:%u I:%u e:%u R:%ld P:%ld Y:%ld Xdeg:%s%ld.%01ld Ydeg:%s%ld.%01ld Zdeg:%s%ld.%01ld A:%lu G:%lu C:%u T:%lu V:%u B:%u S:%u U:%lu O:%lu E:%lu key%d\r\n",
                     (unsigned long)now, (unsigned int)flight_v2_state, (unsigned int)status->state,
                     (unsigned int)status->error, (long)roll, (long)pitch, (long)yaw,
                     (roll < 0) ? "-" : "", (long)((roll < 0) ? -roll : roll) / 10L,
                     (long)((roll < 0) ? -roll : roll) % 10L,
                     (pitch < 0) ? "-" : "", (long)((pitch < 0) ? -pitch : pitch) / 10L,
                     (long)((pitch < 0) ? -pitch : pitch) % 10L,
                     (yaw < 0) ? "-" : "", (long)((yaw < 0) ? -yaw : yaw) / 10L,
                     (long)((yaw < 0) ? -yaw : yaw) % 10L,
                     (unsigned long)(status->accel_norm_mps2 * 100.0f),
                     (unsigned long)(status->gyro_norm_rps * 100.0f),
                     (unsigned int)launch_candidate,
                     (unsigned long)((flight_state == FLIGHT_ASCENDING) ? (now - launch_tick) : 0U),
                     (unsigned int)apex_event,
                     (unsigned int)(apex_event && ((uint32_t)(now - apex_tick) < FLIGHT_BEEP_MS)),
                     (unsigned int)servo_output_active,
                     (unsigned long)status->attitude_update_count,
                     (unsigned long)status->gyro_overrun_count,
                     (unsigned long)status->spi_error_count,
                     HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1));
  if ((length > 0) && ((uint32_t)length < sizeof(message)))
  {
    (void)QueueUartData((const uint8_t *)message, (uint16_t)length);
  }
}

static void OpenMVDebugOutputTask(void)
{
  const OpenMV_Status *status = OpenMV_GetStatus();
  char message[UART_TX_BUFFER_SIZE];
  int length = 0;

  if (!debug_output_enabled || log_export_active || log_csv_active || log_csv_pending_result) return;
  if (status->target_count != openmv_reported_target_count)
  {
    length = snprintf(message, sizeof(message),
                      "OpenMV x:%u y:%u w:%u h:%u cx:%u cy:%u\r\n",
                      (unsigned int)status->target.x,
                      (unsigned int)status->target.y,
                      (unsigned int)status->target.width,
                      (unsigned int)status->target.height,
                      (unsigned int)status->target.center_x,
                      (unsigned int)status->target.center_y);
    if ((length > 0) &&
        (QueueUartData((const uint8_t *)message, (uint16_t)length) != 0U))
    {
      openmv_reported_target_count = status->target_count;
    }
  }
  else if ((status->state == OPENMV_STATE_ERROR) &&
           ((status->state != openmv_reported_state) ||
            (status->error != openmv_reported_error)))
  {
    length = snprintf(message, sizeof(message), "OpenMV error:%u\r\n",
                      (unsigned int)status->error);
    if ((length > 0) &&
        (QueueUartData((const uint8_t *)message, (uint16_t)length) != 0U))
    {
      openmv_reported_state = status->state;
      openmv_reported_error = status->error;
    }
  }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART2_UART_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_SPI1_Init();
  MX_USART6_UART_Init();
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */
  FlightConfig_LoadExample(&flight_config);
  if (!IMU_SetInstallMatrix((const float (*)[3])flight_config.sensor_to_body))
  {
    Error_Handler();
  }
  FlightLog_Init();
  if (!BitOpenControl_Init(&bit_open_control))
  {
    Error_Handler();
  }
  ServoControl_Init(&flight_config);
  HAL_NVIC_SetPriority(TIM2_IRQn, 0U, 0U);
  HAL_NVIC_EnableIRQ(TIM2_IRQn);
  if ((HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK) ||
      (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2) != HAL_OK) ||
      (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) != HAL_OK) ||
      (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2) != HAL_OK) ||
      (HAL_TIM_Base_Start_IT(&htim2) != HAL_OK))
  {
    Error_Handler();
  }
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 0U);
  if (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  boot_tick = HAL_GetTick();
  startup_effect_tick = boot_tick;
  startup_effect_active = 1U;
  if (HAL_UART_Receive_IT(&huart2, &aRxBuffer, 1) != HAL_OK)
  {
    Error_Handler();
  }
  IMU_Init(&hspi1);
  imu_debug_tick = HAL_GetTick();
  if (OPENMV_ENABLE) OpenMV_Init(&huart6);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();
    IMU_Task();
    HandleFlightCommand();
    V2FlightTask(now);
    BatteryReportTask();
    if (OPENMV_ENABLE) OpenMV_Task();
    HandlePowerButton();
    UpdateBuzzer(now);
    LogCsvOutputTask();
    if (uart_overflow_pending != 0U && !log_export_active &&
        !log_csv_active && !log_csv_pending_result)
    {
      static const uint8_t overflow_message[] = "UART RX overflow\r\n";
      if (QueueUartData(overflow_message, sizeof(overflow_message) - 1U))
        uart_overflow_pending = 0U;
    }
    IMUDebugOutputTask(now);
    if (OPENMV_ENABLE) OpenMVDebugOutputTask();
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 12;
  RCC_OscInitStruct.PLL.PLLN = 96;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART6)
  {
    OpenMV_UART_RxCpltCallback();
    return;
  }
  if (huart->Instance != USART2)
  {
    return;
  }

  if (rx_discard != 0U)
  {
    if ((Uart2_Rx_Cnt != 0U) && (RxBuffer[0] == '\r') && (aRxBuffer == '\n'))
    {
      rx_discard = 0U;
      Uart2_Rx_Cnt = 0U;
    }
    else
    {
      RxBuffer[0] = (char)aRxBuffer;
      Uart2_Rx_Cnt = 1U;
    }
  }
  else
  {
    if (Uart2_Rx_Cnt >= (RXBUFFERSIZE - 1U))
    {
      rx_discard = 1U;
      Uart2_Rx_Cnt = 0U;
      uart_overflow_pending = 1U;
    }
    else
    {
      RxBuffer[Uart2_Rx_Cnt++] = (char)aRxBuffer;
      if ((Uart2_Rx_Cnt >= 2U) && (RxBuffer[Uart2_Rx_Cnt - 2U] == '\r') &&
          (RxBuffer[Uart2_Rx_Cnt - 1U] == '\n'))
      {
        if (command_ready == 0U)
        {
          memcpy(command_buffer, RxBuffer, Uart2_Rx_Cnt - 2U);
          command_ready = Uart2_Rx_Cnt - 2U;
          if (command_ready == 0U) uart_overflow_pending = 1U;
        }
        else uart_overflow_pending = 1U;
        Uart2_Rx_Cnt = 0U;
      }
    }
  }

  HAL_UART_Receive_IT(&huart2, &aRxBuffer, 1);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    uart_tx_busy = 0U;
  }
  else if (huart->Instance == USART6)
  {
    OpenMV_UART_TxCpltCallback();
  }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  IMU_OnDataReady(GPIO_Pin);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM2) ServoControl_OnFrameStart();
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    uart_tx_busy = 0U;
    Uart2_Rx_Cnt = 0U;
    rx_discard = 1U;
    HAL_UART_Receive_IT(&huart2, &aRxBuffer, 1);
  }
  else if (huart->Instance == USART6)
  {
    OpenMV_UART_ErrorCallback();
  }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  V2EnterFault(FLIGHT_ERROR_CONFIG);
  while (1)
  {
    HandlePowerButton();
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
