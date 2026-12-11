#ifndef BIT_OPEN_FSM_H
#define BIT_OPEN_FSM_H
typedef struct { int get_target_state; int shooting_state; int is_weightlessness; } FSM_ShootingConfigTypeDef;
#define GetTarget 1
#define SHOOTING 1
#define STATIC 0
extern FSM_ShootingConfigTypeDef shooting_fsm;
#endif
