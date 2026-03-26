#ifndef _FUYA_H_
#define _FUYA_H_

#define FREQ               (50)                                                // 控制频率为50HZ，最高支持300HZ
//#define PWM_1              (PWMF_CH1_PA1)
//#define PWM_2              (PWMF_CH2_PA3)
#define PWM_3              (PWMF_CH3_PA5)
#define PWM_4              (PWMF_CH4_PA7)

void FuYa(void);
void FYL_Running(uint16 Duty);
void FYR_Running(uint16 Duty);

#endif /* CODE_LED_H_ */
