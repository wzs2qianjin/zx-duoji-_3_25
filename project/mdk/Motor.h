#ifndef _MOTOR_H_
#define _MOTOR_H_

void Motor_Init(void);		//电机初始化
void Speed_decision(void);  //电机参数初始化
int16 Control_Speed(void);
void speed_measure(void);
void seepd_dif(void);
void speed_PIDL(void);
void speed_PIDR(void);

#endif