#ifndef OPENMV_TASK_H
#define OPENMV_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

typedef enum
{
  /* OpenMV 握手、配置、采集和发送记录名的协作式状态机阶段。 */
  OPENMV_STATE_IDLE = 0,
  OPENMV_STATE_SENDING_SELECT,
  OPENMV_STATE_WAIT_READY,
  OPENMV_STATE_SENDING_WAKEUP,
  OPENMV_STATE_WAIT_MODE,
  OPENMV_STATE_SENDING_MODE,
  OPENMV_STATE_CAPTURING,
  OPENMV_STATE_SENDING_RECORD_NAME,
  OPENMV_STATE_DONE,
  OPENMV_STATE_ERROR
} OpenMV_State;

typedef enum
{
  /* 通过状态加错误码区分 UART、握手超时和发送超时。 */
  OPENMV_ERROR_NONE = 0,
  OPENMV_ERROR_UART,
  OPENMV_ERROR_READY_TIMEOUT,
  OPENMV_ERROR_TX_TIMEOUT
} OpenMV_Error;

typedef struct
{
  /* 图像坐标中的矩形左上点与宽高；中心点由固件计算。 */
  uint16_t x;
  uint16_t y;
  uint8_t width;
  uint8_t height;
  uint16_t center_x;
  uint16_t center_y;
} OpenMV_Target;

typedef struct
{
  /* 计数器帮助区分没有目标、非法帧、环形接收溢出和重新启动。 */
  OpenMV_State state;
  OpenMV_Error error;
  OpenMV_Target target;
  uint32_t target_count;
  uint32_t invalid_frame_count;
  uint32_t rx_overflow_count;
  uint32_t restart_count;
} OpenMV_Status;

void OpenMV_Init(UART_HandleTypeDef *uart);
/* 开始一次握手流程；默认应用宏关闭时不会调用。 */
void OpenMV_Start(void);
/* 主循环推进状态机并消费环形缓冲区字节。 */
void OpenMV_Task(void);
void OpenMV_UART_RxCpltCallback(void);
void OpenMV_UART_TxCpltCallback(void);
void OpenMV_UART_ErrorCallback(void);
const OpenMV_Status *OpenMV_GetStatus(void);

#ifdef __cplusplus
}
#endif

#endif
