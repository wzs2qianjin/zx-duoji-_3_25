#include "zf_common_headfile.h"

void FuYa(void)
{
    pwm_init(PWM_3, FREQ, 500);// PWM 通道3 初始化频率50Hz  占空比初始为 0
    pwm_init(PWM_4, FREQ, 0);// PWM 通道4 初始化频率50Hz  占空比初始为 0
    // 此处编写用户代码 例如外设初始化代码等

    // 电调控制是看高电平时间，范围： 1ms-2ms
    // 1ms 为 0%
    // 2ms 为 100%

    // (1ms/20ms * PWM_DUTY_MAX)(PWM_DUTY_MAX是PWM的满占空比时候的值,默认值为10000)

    pwm_set_duty(PWM_3, 500);
    pwm_set_duty(PWM_4, 500);
}

void FYR_Running(uint16 Duty)
{
    // 计算无刷电调转速   （1ms - 2ms）/20ms * PWM_DUTY_MAX (PWM_DUTY_MAX是PWM的满占空比时候的值,默认值为10000)
    // 无刷电调转速 0%   为 500
    // 无刷电调转速 20%  为 600
    // 无刷电调转速 40%  为 700
    // 无刷电调转速 60%  为 800
    // 无刷电调转速 80%  为 900
    // 无刷电调转速 100% 为 1000

    // 修改duty的值，可以修改无刷电调转速
    pwm_set_duty(PWM_3, Duty);
//    pwm_set_duty(PWM_2, Duty);
}

void FYL_Running(uint16 Duty)
{
    // 计算无刷电调转速   （1ms - 2ms）/20ms * PWM_DUTY_MAX (PWM_DUTY_MAX是PWM的满占空比时候的值,默认值为10000)
    // 无刷电调转速 0%   为 500
    // 无刷电调转速 20%  为 600
    // 无刷电调转速 40%  为 700
    // 无刷电调转速 60%  为 800
    // 无刷电调转速 80%  为 900
    // 无刷电调转速 100% 为 1000

    // 修改duty的值，可以修改无刷电调转速
//    pwm_set_duty(PWM_1, Duty);
    pwm_set_duty(PWM_4, Duty);
}
