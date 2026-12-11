#ifndef BIT_OPEN_SERVO_H
#define BIT_OPEN_SERVO_H
typedef struct { float angle; } servo_typedef;
static inline void servo_set_angle(servo_typedef *s,float a){ if(s) s->angle=a; }
#endif
