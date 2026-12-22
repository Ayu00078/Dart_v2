#ifndef BIT_OPEN_FSM_H
#define BIT_OPEN_FSM_H
/* 开源工程原状态配置结构。当前外层飞行状态机负责实际调度，
 * 这里只保留被开源算法头文件引用的兼容声明。 */
typedef struct { int get_target_state; int shooting_state; int is_weightlessness; } FSM_ShootingConfigTypeDef;
#define GetTarget 1
#define SHOOTING 1
#define STATIC 0
extern FSM_ShootingConfigTypeDef shooting_fsm;
#endif
