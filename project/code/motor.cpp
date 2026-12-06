#include "motor.hpp"

extern zf_driver_pit pit_timer;

struct pwm_info drv8701e_pwm_1_info;
struct pwm_info drv8701e_pwm_2_info;

zf_driver_gpio  drv8701e_dir_1(DIR_1_PATH, O_RDWR);
zf_driver_gpio  drv8701e_dir_2(DIR_2_PATH, O_RDWR);
zf_driver_pwm   drv8701e_pwm_1(PWM_1_PATH);
zf_driver_pwm   drv8701e_pwm_2(PWM_2_PATH);
bool dir = true;
////////////////////////////////////////////////////////////
//无刷
#define ESC_PATH        ZF_PWM_ESC_1
struct pwm_info esc_info;
zf_driver_pwm   esc_pwm(ESC_PATH);
uint16 duty = 0;
///////////////////////////////////////////////////////////

void sigint_handler(int signum) 
{
    printf("收到Ctrl+C，程序即将退出\n");
    exit(0);
}

void cleanup()
{
    // 需要先停止定时器线程，后面才能稳定关闭电机，电调，舵机等
    pit_timer.stop();
    printf("程序异常退出，执行清理操作\n");
    // 关闭电机
    drv8701e_pwm_1.set_duty(0);   
    drv8701e_pwm_2.set_duty(0);    
    // esc_pwm.set_duty(0);
}
void motor_init() 
{
    drv8701e_pwm_1.get_dev_info(&drv8701e_pwm_1_info);
    drv8701e_pwm_2.get_dev_info(&drv8701e_pwm_2_info);

    esc_pwm.get_dev_info(&esc_info);//无刷
    // 打印PWM频率和duty最大值
    printf("esc pwm freq = %d Hz\r\n", esc_info.freq);
    printf("esc pwm duty_max = %d\r\n", esc_info.duty_max);

    // 注册清理函数
    atexit(cleanup);
    // 注册SIGINT信号的处理函数
    signal(SIGINT, sigint_handler);
}

//duty = -1000 to 1000  
void motor(int16 left_duty,int16 right_duty)//轮子
{
    if(left_duty >= 0)                                                           // 正转
    {
        if(left_duty>MAX_DUTY) left_duty=MAX_DUTY;                              //限幅
        drv8701e_dir_1.set_level(1);                                      // DIR输出高电平
        drv8701e_pwm_1.set_duty(left_duty * (MOTOR1_PWM_DUTY_MAX / 1000));       // 计算占空比   
    }
    else
    {      
        if(-left_duty>MAX_DUTY) left_duty=-MAX_DUTY;
        drv8701e_dir_1.set_level(0);                                        // DIR输出低电平                                    
        drv8701e_pwm_1.set_duty(-left_duty * (MOTOR1_PWM_DUTY_MAX / 1000));       
    }
    if(right_duty >= 0)                                                           // 正转
    {      
        if(right_duty>MAX_DUTY) right_duty=MAX_DUTY;
        drv8701e_dir_2.set_level(1);                                     // DIR输出高电平
        drv8701e_pwm_2.set_duty(right_duty * (MOTOR2_PWM_DUTY_MAX / 1000));       // 计算占空比        
    }
    else
    {
        if(-right_duty>MAX_DUTY) right_duty=-MAX_DUTY;
        drv8701e_dir_2.set_level(0);                                      // DIR输出低电平
        drv8701e_pwm_2.set_duty(-right_duty * (MOTOR2_PWM_DUTY_MAX / 1000));            
    }

}

void wushua_init()
{
    // 两个电调接口共用同一个PWM引脚GPIO89
    // 电调PWM频率默认为50HZ
    // 50HZ的周期为20ms
    // 计算无刷电调转速   （1ms - 2ms）/20ms * 10000（10000是PWM的满占空比时候的值）
    // 无刷电调转速 0%   为 500
    // 无刷电调转速 20%  为 600
    // 无刷电调转速 40%  为 700
    // 无刷电调转速 60%  为 800
    // 无刷电调转速 80%  为 900
    // 无刷电调转速 100% 为 1000

    for(duty=0;duty>650;duty++)
    {
        esc_pwm.set_duty(duty);
    }
    system_delay_ms(10);    

}