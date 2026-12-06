#include "pid.hpp"
#include "encoder.hpp"
#include "imu660rb.hpp"
#include "run.hpp"
#include <math.h>

int32 range_protect(int32 duty, int32 min, int32 max)
{
    if (duty >= max) return max;
    if (duty <= min) return min;
    return duty;
}

static float range_protect_f(float duty, float min, float max)
{
    if (duty >= max) return max;
    if (duty <= min) return min;
    return duty;
}

static float slew_target(float current, float target, float step)
{
    if (target > current + step) return current + step;
    if (target < current - step) return current - step;
    return target;
}

float Target_L, Actual_L, out_L;
float Kp_L = 5.25f, Ki_L = 0.768f, Kd_L = 0;
float Error0_L, Error1_L, delta_Error_L, delta_out_L, prev_delta_Error_L;
float Target_R, Actual_R, out_R;
float Kp_R = 5.25f, Ki_R = 0.768f, Kd_R = 0;
float Error0_R, Error1_R, delta_Error_R, delta_out_R, prev_delta_Error_R;

static float target_cmd_L = 0;
static float target_cmd_R = 0;
static float integral_L = 0;
static float integral_R = 0;

void reset_speed_loop(void)
{
    target_cmd_L = 0;
    target_cmd_R = 0;
    integral_L = 0;
    integral_R = 0;

    Target_L = 0;
    Target_R = 0;
    Actual_L = 0;
    Actual_R = 0;
    out_L = 0;
    out_R = 0;

    Error0_L = 0;
    Error1_L = 0;
    delta_Error_L = 0;
    delta_out_L = 0;
    prev_delta_Error_L = 0;

    Error0_R = 0;
    Error1_R = 0;
    delta_Error_R = 0;
    delta_out_R = 0;
    prev_delta_Error_R = 0;
}

void speed_pid(void)
{
    const float speed_target_step = 6.0f;
    const float speed_integral_limit = 240.0f;
    const float speed_output_limit = 900.0f;
    const float speed_start_duty = 120.0f;
    const float speed_enable_threshold = 4.0f;

    target_cmd_L = slew_target(target_cmd_L, Target_L, speed_target_step);
    target_cmd_R = slew_target(target_cmd_R, Target_R, speed_target_step);

    Actual_L = Measure_Speedl;
    Actual_R = -Measure_Speedr;

    Error0_L = target_cmd_L - Actual_L;
    Error0_R = target_cmd_R - Actual_R;
    delta_Error_L = Error0_L - Error1_L;
    delta_Error_R = Error0_R - Error1_R;

    integral_L += Error0_L;
    integral_R += Error0_R;
    integral_L = range_protect_f(integral_L, -speed_integral_limit, speed_integral_limit);
    integral_R = range_protect_f(integral_R, -speed_integral_limit, speed_integral_limit);

    float last_out_L = out_L;
    float last_out_R = out_R;
    float raw_out_L = Kp_L * Error0_L + Ki_L * integral_L + Kd_L * delta_Error_L;
    float raw_out_R = Kp_R * Error0_R + Ki_R * integral_R + Kd_R * delta_Error_R;

    if (fabsf(target_cmd_L) < 1.0f && fabsf(Actual_L) < 2.0f)
    {
        raw_out_L = 0;
        integral_L = 0;
    }
    else if (fabsf(target_cmd_L) > speed_enable_threshold &&
             fabsf(Actual_L) < fabsf(target_cmd_L) * 0.6f &&
             fabsf(raw_out_L) < speed_start_duty)
    {
        raw_out_L = (target_cmd_L > 0) ? speed_start_duty : -speed_start_duty;
    }

    if (fabsf(target_cmd_R) < 1.0f && fabsf(Actual_R) < 2.0f)
    {
        raw_out_R = 0;
        integral_R = 0;
    }
    else if (fabsf(target_cmd_R) > speed_enable_threshold &&
             fabsf(Actual_R) < fabsf(target_cmd_R) * 0.6f &&
             fabsf(raw_out_R) < speed_start_duty)
    {
        raw_out_R = (target_cmd_R > 0) ? speed_start_duty : -speed_start_duty;
    }

    out_L = range_protect_f(raw_out_L, -speed_output_limit, speed_output_limit);
    out_R = range_protect_f(raw_out_R, -speed_output_limit, speed_output_limit);

    delta_out_L = out_L - last_out_L;
    delta_out_R = out_R - last_out_R;
    prev_delta_Error_L = delta_Error_L;
    prev_delta_Error_R = delta_Error_R;
    Error1_L = Error0_L;
    Error1_R = Error0_R;
}

float Target_g, Actual_g, out_g;
float Kp_g = 2.0f, Ki_g = 0, Kd_g = 0;
float Error0_g, Error1_g;
float Integral_g = 0;

float gyro_pid(void)
{
    Actual_g = Measure_gyro;
    Error0_g = Target_g - Actual_g;
    Integral_g += Error0_g;

    out_g = Kp_g * Error0_g + Ki_g * Integral_g + Kd_g * (Error0_g - Error1_g);
    Error1_g = Error0_g;
    return range_protect_f(out_g, -500.0f, 500.0f);
}

float Target_a = 0, Actual_a, out_a;
float Kp_a = 12.0f, Ki_a = 0, Kd_a = 0;
float Error0_a, Error1_a;
extern float angle;

float angle_pid(void)
{
    Actual_a = angle;
    Error0_a = Target_a - Actual_a;

    out_a += Ki_a * Error0_a;
    out_a = range_protect_f(out_a, -1500.0f, 1500.0f);

    float pid_out = Kp_a * Error0_a + out_a + Kd_a * (Error0_a - Error1_a);
    Error1_a = Error0_a;
    return range_protect_f(pid_out, -2000.0f, 2000.0f);
}

uint16 canshu_flag = 0;
extern int16 car_speed;
extern int qian;

void canshu_init(void)
{
    switch(canshu_flag)
    {
        case 1:
            car_speed = 140;
            qian = 10;
            Kp_L = 8.0f; Ki_L = 2.2f; Kd_L = 0;
            Kp_R = 8.0f; Ki_R = 2.2f; Kd_R = 0;
            Kp_g = 2.0f; Ki_g = 0; Kd_g = 0;
            Kp_a = 24.0f; Ki_a = 0; Kd_a = 0;
            break;

        case 2:
            car_speed = 130;
            qian = 10;
            Kp_L = 8.0f; Ki_L = 2.2f; Kd_L = 0;
            Kp_R = 8.0f; Ki_R = 2.2f; Kd_R = 0;
            Kp_g = 2.0f; Ki_g = 0; Kd_g = 0;
            Kp_a = 22.0f; Ki_a = 0; Kd_a = 0;
            break;

        case 3:
            car_speed = 120;
            qian = 10;
            Kp_L = 7.8f; Ki_L = 1.8f; Kd_L = 0;
            Kp_R = 7.8f; Ki_R = 1.8f; Kd_R = 0;
            Kp_g = 2.0f; Ki_g = 0; Kd_g = 0;
            Kp_a = 15.0f; Ki_a = 0; Kd_a = 0;
            break;

        case 4:
            car_speed = 80;
            qian = 10;
            Kp_L = 5.25f; Ki_L = 0.768f; Kd_L = 0;
            Kp_R = 5.25f; Ki_R = 0.768f; Kd_R = 0;
            Kp_g = 1.0f; Ki_g = 0; Kd_g = 0;
            Kp_a = 12.0f; Ki_a = 0; Kd_a = 0;
            break;
    }

    reset_speed_loop();
}
