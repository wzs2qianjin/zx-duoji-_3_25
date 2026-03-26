#ifndef _SERVO_H_
#define _SERVO_H_

#define SERVO_PWM               (PWME_CH4P_PA6)                         // 定义主板上舵机对应引脚
#define SERVO_FREQ 200                                          // 定义主板上舵机频率  请务必注意范围 50-300

#define steer_middle 2111       // 舵机中值
#define steer_right  1776        // 舵机右打
#define steer_left   2446       // 舵机左打                                          // 定义主板上舵机活动范围 角度

#define LimitLeft(Left)    (Left = ((Left > steer_left) ? steer_left : Left))
#define LimitRight(Right)  (Right = ((Right < steer_right) ? steer_right : Right))

typedef struct {
    float P;
    float I;
    float D;
	float KP2;          // 新增二次项系数
    int LastError;  // Error[-1]
    int PrevError;  // Error[-2]
    int EC;
    float Kdin;   //入弯D
    float Kdout;  //出弯D
} PID_Datatypedef;

extern PID_Datatypedef SteerPIDdata;
extern K5352_Duty;
	
void Servo_Init(void);				//舵机初始化
void SteerControl(uint32 duty);		//设置占空比
void SteerPID_Realize(float offset);
extern int K5352_Duty;

#endif