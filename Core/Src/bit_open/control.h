#ifndef CONTROL_H_
#define CONTROL_H_

typedef struct 
{
    float shooting_start_yaw;
    float shooting_start_pitch;
    float shooting_start_roll;
    float shooting_start_target_roll;

    float target_yaw;
    float target_pitch;
    float target_roll;

    float shooting_start_horizontal_angle;
    float shooting_start_vertical_angle;

    float target_horizontal_angle;
    float target_vertical_angle;

    float target_area;
    float update_time;
} target_TypeDef;

extern target_TypeDef shooting_target;

extern void Control_Set_Shooting_Start_Target(float yaw, float pitch, float roll, float horizontal_angle, float vertical_angle);
extern void Control_Set_Shooting_Target(float yaw, float pitch, float roll, float horizontal_angle, float vertical_angle);
extern void Control_Set_Shooting_Target_Area(float area);


























#endif
