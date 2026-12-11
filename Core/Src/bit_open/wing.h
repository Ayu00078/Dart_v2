#ifndef __WING_H
#define __WING_H 
#include "servo.h"

#define ALPHA_MAX 10.0f
#define ALPHA_RADIATION 0.001f
#define WING_DECODE_SCALE 20001

typedef struct {
    servo_typedef*servo;
    float alpha_yaw;
    float alpha_pitch;
    float alpha_roll;
    float angle[4];
    int dirs[4];
} wing_typedef;

void wing_init(wing_typedef*wing, servo_typedef*servo, int dirs[4]);
void wing_init_decode_function(void);
void wing_set_alpha(wing_typedef*wing, float alpha_yaw, float alpha_pitch, float alpha_roll);
void wing_set_angle(wing_typedef*wing, float *angle);
#endif