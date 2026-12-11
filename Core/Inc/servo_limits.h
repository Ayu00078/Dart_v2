#ifndef SERVO_LIMITS_H
#define SERVO_LIMITS_H

/* Shared four-servo PWM envelope around the common software center. */
#define SERVO_PWM_CENTER_US          1620U
#define SERVO_PWM_MAX_DEVIATION_US   200U
#define SERVO_PWM_MIN_US             (SERVO_PWM_CENTER_US - SERVO_PWM_MAX_DEVIATION_US)
#define SERVO_PWM_MAX_US             (SERVO_PWM_CENTER_US + SERVO_PWM_MAX_DEVIATION_US)
#define SERVO_US_PER_RAD             400.0f
#define SERVO_FIN_MAX_RAD            ((float)SERVO_PWM_MAX_DEVIATION_US / SERVO_US_PER_RAD)
#define SERVO_FIN_MIN_RAD            (-SERVO_FIN_MAX_RAD)

#if (SERVO_PWM_MAX_DEVIATION_US == 0U) || \
    (SERVO_PWM_MAX_DEVIATION_US >= SERVO_PWM_CENTER_US) || \
    (SERVO_PWM_MAX_DEVIATION_US >= (20000U - SERVO_PWM_CENTER_US))
#error "Servo PWM deviation must keep all pulses within one 20 ms frame"
#endif

#endif
