#ifndef BIT_OPEN_WING_H
#define BIT_OPEN_WING_H
#include "flight_types.h"

/* 开源控制量的最大输入角及查表步长；输出舵角单位为度。 */
#define ALPHA_MAX 10.0f
#define ALPHA_RADIATION 0.001f
#define WING_DECODE_SCALE 20001

typedef struct {
    float angle[SERVO_COUNT]; /* RU/LU/LD/RD 槽位；以软件中位为零点，单位为度。 */
} wing_typedef;

void wing_init_decode_function(void);
/* 将 yaw/pitch/roll 控制量变换为四个翼面的相对角度并限幅。 */
void wing_set_alpha(wing_typedef*wing, float alpha_yaw, float alpha_pitch, float alpha_roll);
#endif
