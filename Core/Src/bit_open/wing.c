#include "wing.h"
#include <stdio.h>
#include "lib_math.h"
#include <math.h>
#include "config.h"
#include "FSM_Config.h"
#include "servo_limits.h"

float decode_func[WING_DECODE_SCALE];


void wing_init(wing_typedef*wing, servo_typedef*servo, int dirs[4]){
    wing_init_decode_function();
    wing->servo = servo;
    for(int i = 0; i < 4; i++){
        wing->dirs[i] = dirs[i];
    }
}


void wing_init_decode_function_atan(void){
    float scale = 45.0f / atan(ALPHA_MAX);
    for(int i = 0; i < WING_DECODE_SCALE; i ++){
        float alpha = i * ALPHA_RADIATION - ALPHA_MAX;
        decode_func[i] = atan(alpha) * scale; // 映射到舵机角度范围
    }
}

void wing_init_decode_function_sqrt(void){
    float scale = 45.0f / sqrt(ALPHA_MAX);
    for(int i = 0; i < WING_DECODE_SCALE; i ++){
        float alpha = i * ALPHA_RADIATION - ALPHA_MAX;
        if(alpha >= 0)
            decode_func[i] = sqrt(alpha) * scale; // 映射到舵机角度范围
        else
            decode_func[i] = -sqrt(-alpha) * scale; // 映射到舵机角度范围
    }
}

void wing_init_decode_function_linear(void){
    float scale = 45.0f / ALPHA_MAX;
    for(int i = 0; i < WING_DECODE_SCALE; i ++){
        float alpha = i * ALPHA_RADIATION - ALPHA_MAX;
        decode_func[i] = alpha * scale; // 映射到舵机角度范围
    }
}

void wing_init_decode_function(void){
#ifdef WING_DECODE_FUNC_ATAN
    wing_init_decode_function_atan();
#elif defined WING_DECODE_FUNC_SQRT
    wing_init_decode_function_sqrt();
#elif defined WING_DECODE_FUNC_LINEAR
    wing_init_decode_function_linear();
#else
    #error "Please define a wing decode function in config.h"
#endif
}

float wing_f(float alpha){
    if(alpha > ALPHA_MAX) alpha = ALPHA_MAX;
    if(alpha < -ALPHA_MAX) alpha = -ALPHA_MAX;
    int index = (int)((alpha + ALPHA_MAX) / ALPHA_RADIATION);
    return decode_func[index];
}

void wing_set_alpha(wing_typedef*wing, float alpha_yaw, float alpha_pitch, float alpha_roll){
    float angles[4];

    float alpha_yaw_ = alpha_yaw;
    float alpha_pitch_ = -alpha_pitch;
    float alpha_roll_ = -alpha_roll;

    if(alpha_yaw_ > ALPHA_MAX) alpha_yaw_ = ALPHA_MAX;
    else if(alpha_yaw_ < -ALPHA_MAX) alpha_yaw_ = -ALPHA_MAX;
    if(alpha_pitch_ > ALPHA_MAX) alpha_pitch_ = ALPHA_MAX;
    else if(alpha_pitch_ < -ALPHA_MAX) alpha_pitch_ = -ALPHA_MAX;
    if(alpha_roll_ > ALPHA_MAX) alpha_roll_ = ALPHA_MAX;
    else if(alpha_roll_ < -ALPHA_MAX) alpha_roll_ = -ALPHA_MAX;

    wing->alpha_yaw = alpha_yaw_;
    wing->alpha_pitch = alpha_pitch_;
    wing->alpha_roll = alpha_roll_;

    float angle_yaw = wing_f(alpha_yaw_);
    float angle_pitch = wing_f(alpha_pitch_);
    float angle_roll = wing_f(alpha_roll_);
    /*
     * Calibrated four-fin mixer, indexed as:
     *   0 = servo 1 / TIM2_CH1
     *   1 = servo 2 / TIM2_CH2
     *   2 = servo 3 / TIM3_CH1
     *   3 = servo 4 / TIM3_CH2
     *
     * Measured raw-IMU response with servo_direction[]=+1:
     *   pitch: all four PWM values in the same direction;
     *   yaw:   [+, -, +, -];
     *   roll:  [+, -, -, +].
     *
     * alpha_pitch_ and alpha_roll_ above retain the existing software
     * sign conversion.  Therefore a positive software pitch/roll command
     * produces the corresponding corrected raw-IMU response.
     */
    angles[0] = angle_pitch + angle_yaw + angle_roll;
    angles[1] = angle_pitch - angle_yaw - angle_roll;
    angles[2] = angle_pitch + angle_yaw - angle_roll;
    angles[3] = angle_pitch - angle_yaw + angle_roll;
    wing_set_angle(wing, angles);
        // if(angles[i] > 45.0f) angle = 45.0f;
        // if(angle < -45.0f) angle = -45.0f;
        // Set_Servo_Angle(angles);
}

void wing_set_angle(wing_typedef*wing, float* angle){
    const float max_angle_deg = SERVO_FIN_MAX_RAD * (180.0f / 3.14159265358979323846f);
    for(uint8_t i = 0; i < 4; i++)
    {
        if(angle[i] > max_angle_deg) angle[i] = max_angle_deg;
        if(angle[i] < -max_angle_deg) angle[i] = -max_angle_deg;

        wing->angle[i] = angle[i];

        if(wing->dirs[i] == 1){
            angle[i] = 90.0f + angle[i];
        }else{
            angle[i] = 90.0f - angle[i];
        }
        // angle[i] = 90.0f;
    }
    (void)angle;
}



