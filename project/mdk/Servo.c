#include "zf_common_headfile.h"
// ------------------ 舵机占空比计算方式 ------------------
//
// 舵机对应的 0-180 活动角度对应 控制脉冲的 0.5ms-2.5ms 高电平
//
// 那么不同频率下的占空比计算方式就是
// PWM_DUTY_MAX/(1000/freq)*(1+Angle/180) 在 50hz 时就是 PWM_DUTY_MAX/(1000/50)*(1+Angle/180)
//
// 那么 100hz 下 90度的打角 即高电平时间1.5ms 计算套用为
// PWM_DUTY_MAX/(1000/100)*(1+90/180) = PWM_DUTY_MAX/10*1.5
//


PID_Datatypedef SteerPIDdata;    //舵机的PID参数


float servo_motor_duty = 50.0;                                                  // 舵机动作角度
float servo_motor_dir = 1;  


void Servo_Init(void)
{
	pwm_init(SERVO_PWM, SERVO_FREQ, 0);
}


void SteerControl(uint32 duty)
{
    LimitLeft(duty);
    LimitRight(duty);  //限幅

    pwm_set_duty(SERVO_PWM, duty);
}


float iError = 0.0f,    //当前误差   原来是int类型 5.23更改为float
       SteerErr = 0.0f,
       SteerErr_pre = 0.0f;
int PWM = 0;
int K5352_Duty = 0;

void SteerPID_Realize(float offset)  //位置式
{
//    if (ImageStatus.Road_type == LeftCirque ||ImageStatus.Road_type == RightCirque)//|| ImageStatus.Road_type == RightCirque
//    {
//        SteerPIDdata.P = 22;//18.5
//        SteerPIDdata.D = SteerD - 20;
//    }
//    else
//    {
//        SteerPIDdata.P = SteerP;
//        SteerPIDdata.D = SteerD;
//    }
    //当前误差，定义为寄存器变量，只能用于整型和字符型变量，提高运算速度
    float sP, sD;
    iError = offset;  //计算当前误差   吊扇
	if(iError>22 || iError<-22){
		sP = SteerPIDdata.P * 1.9 * iError;
		sD = SteerPIDdata.D * (iError - SteerPIDdata.LastError);
	}
	
//二次P包括三次P都尝试了，感觉效果没有显著变化，所以还是选择了简简单单的一次，可以加入陀螺仪进行Z轴抑制，会让过弯丝滑很多很多，我们由于板子上没画就没有用了
    else{
		sP = SteerPIDdata.P * iError;
		sD = SteerPIDdata.D * (iError - SteerPIDdata.LastError);
	}
	
    SteerErr = sP + sD;  //位置式PID算式  单PD
    SteerPIDdata.LastError = iError;  //更新上次误差
    SteerErr_pre = SteerErr;
    PWM = steer_middle - SteerErr;  //-+
    SteerControl(PWM);

    LimitLeft(PWM);
    LimitRight(PWM);  //限幅
    K5352_Duty = PWM;
}