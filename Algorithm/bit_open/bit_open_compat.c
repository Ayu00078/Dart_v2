#include "FSM_Config.h"
#include <stdint.h>

/* 开源矩阵库诊断分支可能调用桌面 shell 的 system("pause")。
 * Keil MicroLIB 没有命令解释器，这里只提供可链接的兼容符号并明确返回“不支持”。 */
FSM_ShootingConfigTypeDef shooting_fsm;
uint8_t shooting_start_state;

/* 移植的矩阵代码在诊断分支中含有桌面环境的 system("pause") 调用。
 * 嵌入式没有命令解释器，MicroLIB 也不提供 system()；此处保留可链接的
 * 兼容符号，并用 -1 表示该桌面操作不受支持。 */
#ifdef __MICROLIB
int system(const char *command)
{
    (void)command;
    return -1;
}
#endif
