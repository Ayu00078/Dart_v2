#include "control.h"
#include "lib_time.h"

#include <math.h>

target_TypeDef shooting_target;

static float Control_NearestMultiple360Deg(float roll_deg)
{
    const float period = 360.0f;

    if (roll_deg >= 0.0f)
    {
        float k = floorf((roll_deg + period / 2.0f) / period);
        return k * period;
    }
    else
    {
        float k = ceilf((roll_deg - period / 2.0f) / period);
        return k * period;
    }
}

void Control_Set_Shooting_Start_Target(float yaw, float pitch, float roll, float horizontal_angle, float vertical_angle)
{
    shooting_target.shooting_start_yaw = yaw;
    shooting_target.shooting_start_pitch = pitch;
    shooting_target.shooting_start_roll = roll;
    shooting_target.shooting_start_target_roll = Control_NearestMultiple360Deg(roll);

    shooting_target.target_yaw = yaw;
    shooting_target.target_pitch = pitch;
    shooting_target.target_roll = shooting_target.shooting_start_target_roll;

    shooting_target.shooting_start_horizontal_angle = horizontal_angle;
    shooting_target.shooting_start_vertical_angle = vertical_angle;

    shooting_target.target_horizontal_angle = horizontal_angle;
    shooting_target.target_vertical_angle = vertical_angle;

    shooting_target.update_time = get_time_ms();
}

void Control_Set_Shooting_Target(float yaw, float pitch, float roll, float horizontal_angle, float vertical_angle)
{
    shooting_target.target_yaw = yaw;
    shooting_target.target_pitch = pitch;
    shooting_target.target_roll = roll;

    shooting_target.target_horizontal_angle = horizontal_angle;
    shooting_target.target_vertical_angle = vertical_angle;

    shooting_target.update_time = get_time_ms();
}

void Control_Set_Shooting_Target_Area(float area)
{
    shooting_target.target_area = area;
    shooting_target.update_time = get_time_ms();
}





