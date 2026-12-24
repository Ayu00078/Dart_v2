#include "dart_app.h"
#include "flight_runtime.h"
#include "flight_command.h"
#include "console.h"
#include "log_export.h"
#include "telemetry.h"
#include "power.h"
#include "buzzer.h"
#include "imu_task.h"
#include "openmv_task.h"
#include "servo_control.h"
#include "spi.h"
#include "usart.h"

/* 应用装配层负责模块生命周期和调用顺序，不直接处理飞行状态细节。 */
/* 保留相机驱动及 USART6 外设，默认不启动握手、任务或回调。 */
#define OPENMV_ENABLE 0U

/* Buzzer 和 ADC 在 DartApp_Init 前已由 CubeMX 初始化；故障循环据此决定能否继续低压巡检/蜂鸣。 */
static uint8_t app_ready;

/* 上电初始化顺序有意义：蜂鸣器先给出启动反馈，再初始化飞行、串口和 IMU。 */
void DartApp_Init(void)
{
  Buzzer_Init();
  app_ready = 1U;
  Flight_Init();
  Console_Init();
  IMU_Init(&hspi1);
  Telemetry_Init();
#if OPENMV_ENABLE
  OpenMV_Init(&huart6);
#endif
}

static void PollPower(void)
{
  /* 先让飞行层停输出，再拉高 PB0 请求外部电源板切断电源。 */
  if (Power_ShutdownRequested())
  {
    Flight_StopOutput();
    Power_CutOff();
  }
}

static uint8_t LowVoltageMonitoringAllowed(void)
{
  FlightStateCode state = Flight_State();
  return (state != FLIGHT_STATE_LAUNCH_GUARD && state != FLIGHT_STATE_FLIGHT) ? 1U : 0U;
}

/* 协作式调度：先采样并处理命令，再更新状态，最后处理低频外设和串口输出。 */
void DartApp_RunOnce(void)
{
  uint32_t now;
  /* 先处理本轮传感器数据，随后命令可改变状态，再由状态机消费最新样本。 */
  IMU_Task();
  FlightCommand_Poll();
  now = HAL_GetTick();
  Flight_Run(now);
  FlightCommand_ReportBattery();
  Power_LowVoltageTask(now, LowVoltageMonitoringAllowed());
#if OPENMV_ENABLE
  OpenMV_Task();
#endif
  PollPower();
  Power_UpdateBuzzer(now);
  /* 日志导出和遥测共用 USART2；随后轮询接收/发送中断状态。 */
  LogExport_Poll();
  Console_Poll(LogExport_Active());
  Telemetry_Debug(now, Flight_State(),
                  Flight_PwmState() == PWM_STARTED || Flight_PwmState() == PWM_STOP_FAILED);
#if OPENMV_ENABLE
  Telemetry_OpenMV();
#endif
}

void DartApp_Fatal(void)
{
  Flight_Fatal();
  /* 致命错误后仍轮询关机键，避免故障循环中失去手动断电途径。 */
  while (1)
  {
    uint32_t now = HAL_GetTick();
    if (app_ready != 0U)
    {
      /* FAULT 也是非飞行状态：继续低电压巡检和蜂鸣，不因启动失败前的未初始化外设冒险。 */
      Power_LowVoltageTask(now, 1U);
      PollPower();
      Power_UpdateBuzzer(now);
    }
    else
    {
      PollPower();
    }
  }
}

/* HAL 回调只分派事件，避免在中断内解析命令或执行阻塞操作。 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  /* 中断回调只通知所属模块；字符串解析留到主循环执行。 */
  if (huart->Instance == USART2) Console_OnRx();
#if OPENMV_ENABLE
  else if (huart->Instance == USART6)
    OpenMV_UART_RxCpltCallback();
#endif
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2) Console_OnTx();
#if OPENMV_ENABLE
  else if (huart->Instance == USART6)
    OpenMV_UART_TxCpltCallback();
#endif
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2) Console_OnError();
#if OPENMV_ENABLE
  else if (huart->Instance == USART6)
    OpenMV_UART_ErrorCallback();
#endif
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  /* IMU 模块根据引脚区分陀螺仪和加速度计数据就绪事件。 */
  IMU_OnDataReady(GPIO_Pin);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* TIM2 是舵机输出帧的同步基准；在帧边界提交整组 CCR。 */
  if (htim->Instance == TIM2) ServoControl_OnFrameStart();
}
