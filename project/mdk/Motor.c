#include "zf_common_headfile.h"
//#include "Camera.h"  // 添加Camera.h头文件，包含ImageStatus和ImageFlag结构体定义


#define DIR_L				( IO_P75 )			//左电机方向
#define PWM_L               ( PWMB_CH1_P74 )
                              
#define DIR_R               ( IO_P77 )			//右电机方向
#define PWM_R               ( PWMB_CH3_P76 )

extern int16 speed1;                    // 左轮速度
extern int16 speed2;                    // 右轮速度
extern int K5352_Duty;

int16 nowspeed = 0;           // pulse表示nowspeed

int8 stop_flag = 0;

//电机最大pwm
int16 PWM_MAX = 6000;

//速度决策
int16 Speed_Goal = 0;          //初始速度
int16 Speed_Goal_YS = 0;       //匀速速度
int16 Speed_Goal_Z = 0;        //长直道速度
int16 Speed_Goal_Y1 = 0;       //圆环进程1
int16 Speed_Goal_Y2 = 0;       //圆环进程2
int16 Spedd_Goal_Pd = 0;       //坡道速度
int16 Spedd_Goal_Low = 0;      //最低速度

//左轮
int16 Speed_Goal_l = 0;        //目标速度
int16 Speed_Encoder_l = 0;     //当前速度
float Speed_P_l = 0.0f, Speed_I_l = 0.0f, Speed_D_l = 0.0f;
int16 Speed_Erro_l = 0;        //当前误差
int16 Speed_PID_OUT_l = 0;     //占空比输出
int16 Speed_Lasterro_l = 0;    //上次误差
int16 Speed_Preverro_l = 0;    //上上次误差

//右轮
int16 Speed_Goal_r = 0;        //目标速度
int16 Speed_Encoder_r = 0;     //当前速度
float Speed_P_r = 0.0f, Speed_I_r = 0.0f, Speed_D_r = 0.0f;
int16 Speed_Erro_r = 0;        //当前误差
int16 Speed_PID_OUT_r = 0;     //占空比输出
int16 Speed_Lasterro_r = 0;    //上次误差
int16 Speed_Preverro_r = 0;    //上上次误差

float Wandaoxishu = 0.0f;
float Zhidaoxishu = 0.0f;
float Left_Speed_Co = 0.0f, Right_Speed_Co = 0.0f; //差速

void Motor_Init(void)
{
	gpio_init(DIR_L, GPO, GPIO_HIGH, GPO_PUSH_PULL);   // GPIO 初始化为推挽 默认高电平输出
    pwm_init(PWM_L, 17000, 0);                         // PWM 通道初始化频率 17KHz 占空比初始为 0

    gpio_init(DIR_R, GPO, GPIO_HIGH, GPO_PUSH_PULL);   // GPIO 初始化为推挽 默认高电平输出
    pwm_init(PWM_R, 17000, 0); 
}

void Speed_decision()
{

    Speed_P_l = 60.0;
    Speed_I_l = 2.2;
    Speed_D_l = 4.0;
    Speed_P_r = 60.0;
    Speed_I_r = 2.2;
    Speed_D_r = 4.0;

    //差速系数，需要对差速进行更改的话改这个系数就可以
    //差速部分是比较核心的，自己可以自己去写一个，我感觉我们用的这个有些问题，但是效果还算可以，所以我懒得改了，反正能上4m
    Left_Speed_Co = 0.18;
    Right_Speed_Co = 0.18;

    Speed_Goal_YS = 150;//匀速速度 
    Speed_Goal_Z = 240;//直道速度
    Speed_Goal_Y1 = 135;//圆环处目标速度
    Speed_Goal_Y2 = 135;//入环后目标速度
//    Spedd_Goal_Pd = 85;//坡道速度
    Spedd_Goal_Low = 135;//最低速度

    Zhidaoxishu = 0.09;//直道降速系数 20 * 1 = 20
    Wandaoxishu = 0.28;//弯道降速系数 400 * 0.1 = 40 ，算一下就知道大概的了，然后再细调，换了个简单的速度决策方法反而直接4.15m了，只能说大道至简
}

int16 speed = 0;
//速度控制，也就是速度决策
int16 Control_Speed(void)
{
    //可以通过白列或者偏差得到的系数来进行速度决策，分场地选择
    uint8 speedhigh = 55  - whitehigh;//白列

    //避免报错，需要加上就行
//    uint8 speeddev = abs(ImageStatus.Det_True - MiddleLine);//偏差
    if(ImageStatus.Road_type == LeftCirque || ImageStatus.Road_type == RightCirque)//进圆环
    {
		speed = Speed_Goal_Y1;
        if(ImageFlag.image_element_rings_flag <= 2)//1、2进入圆环
        {
            speed = Speed_Goal_Y1;
        }
        else if(ImageFlag.image_element_rings_flag <= 4)//3、4入环
        {
            speed = Speed_Goal_Y2;
        }
        else if(ImageFlag.image_element_rings_flag <= 5)//5环内
        {
            speed = Speed_Goal_Y2;
        }
        else//6、7、8出环
        {
            speed = Speed_Goal_Y2;
        }
    }
//    //坡道
//    else if(ImageStatus.Road_type == Ramp)
//    {
//        speed = Spedd_Goal_Pd;
//    }
    //弯道
    else
    {
        speed = Speed_Goal_Z - (speedhigh * speedhigh * Wandaoxishu) - (speedhigh * Zhidaoxishu);//速度决策，最长白列判断加顶点，耦合二次
        if(speed <= Spedd_Goal_Low) speed = Spedd_Goal_Low;
    }

    return speed;
}

void speed_measure()
{
    nowspeed = (speed1+speed2)/2;               // 当前速度

    Speed_Goal = Control_Speed();           //变速控制

    seepd_dif();
    speed_PIDL();
    speed_PIDR();
}

void seepd_dif()
{
    float y,x;
    //直道匀速
    if(whitehigh >= 50
    && ImageStatus.Road_type != LeftCirque
    && ImageStatus.Road_type != RightCirque)
    {
        Speed_Goal_r = Speed_Goal;
        Speed_Goal_l = Speed_Goal;
    }

    else//变速控制（也就是差速控制）
    {
        if(K5352_Duty >= steer_middle)//左转
        {
            x = (K5352_Duty - steer_middle) * Right_Speed_Co;
            if(x > 60)
            {
                x = 60;
            }

            y = -0.014344 + 0.0078637*x - 0.000014484*x*x;

            Speed_Goal_l = Speed_Goal * (1 - 0.3875 * 0.8 * y);
            Speed_Goal_r = Speed_Goal * (1 + 0.3875 * 0.2 * y);
            
            // 限制最大速度不超过 Speed_Goal_Z
            if(Speed_Goal_r > Speed_Goal_Z) Speed_Goal_r = Speed_Goal_Z;
            if(Speed_Goal_l > Speed_Goal_Z) Speed_Goal_l = Speed_Goal_Z;
        }
       else if(K5352_Duty < steer_middle)//右转
       {
           x = (steer_middle - K5352_Duty) * Left_Speed_Co;
           if(x > 60)
           {
               x = 60;
           }
           y = -0.014344 + 0.0078637*x - 0.000014484*x*x;

           Speed_Goal_r = Speed_Goal * (1 - 0.3875 * 0.8 * y);
           Speed_Goal_l = Speed_Goal * (1 + 0.3875 * 0.2 * y);
           
           // 限制最大速度不超过 Speed_Goal_Z
           if(Speed_Goal_r > Speed_Goal_Z) Speed_Goal_r = Speed_Goal_Z;
           if(Speed_Goal_l > Speed_Goal_Z) Speed_Goal_l = Speed_Goal_Z;
       }
    }
}

void speed_PIDL(void)
{
    Speed_Encoder_l  =  speed1;//编码器采集当前速度
    Speed_Erro_l     =  Speed_Goal_l - Speed_Encoder_l;   //编码器反馈目标值与当前的差值
    Speed_PID_OUT_l += (Speed_P_l * (Speed_Erro_l - Speed_Lasterro_l)  +
                        Speed_I_l *  Speed_Erro_l  +
                        Speed_D_l * (Speed_Erro_l - 2 * Speed_Lasterro_l + Speed_Preverro_l));
    //输出限幅
    if(Speed_PID_OUT_l < -PWM_MAX) {
        Speed_PID_OUT_l = -PWM_MAX;

    }
    if(Speed_PID_OUT_l > PWM_MAX ) {
        Speed_PID_OUT_l = PWM_MAX;
    }
    Speed_Preverro_l =  Speed_Lasterro_l;
    Speed_Lasterro_l =  Speed_Erro_l;
    if(Speed_PID_OUT_l >= 0)
    {
        gpio_set_level(DIR_L, GPIO_LOW);// DIR输出低电平
        pwm_set_duty(PWM_L, Speed_PID_OUT_l);// 计算占空比
    }
    else
    {
        gpio_set_level(DIR_L, GPIO_HIGH);// DIR输出低电平
        pwm_set_duty(PWM_L, -Speed_PID_OUT_l);// 计算占空比
    }
}


void speed_PIDR()
{
    Speed_Encoder_r  =  speed2;//编码器采集当前速度
    Speed_Erro_r     =  Speed_Goal_r - Speed_Encoder_r;   //编码器反馈目标值与当前的差值
    Speed_PID_OUT_r += (Speed_P_r * (Speed_Erro_r - Speed_Lasterro_r)  +
                        Speed_I_r *  Speed_Erro_r  +
                        Speed_D_r * (Speed_Erro_r - 2 * Speed_Lasterro_r + Speed_Preverro_r));
    if(Speed_PID_OUT_r < -PWM_MAX) {
        Speed_PID_OUT_r = -PWM_MAX;
    }
    if(Speed_PID_OUT_r > PWM_MAX){
        Speed_PID_OUT_r = PWM_MAX;
    }
    Speed_Preverro_r =  Speed_Lasterro_r;
    Speed_Lasterro_r =  Speed_Erro_r;
    if(Speed_PID_OUT_r >= 0)
    {
        gpio_set_level(DIR_R, GPIO_LOW);// DIR输出低电平
        pwm_set_duty(PWM_R, Speed_PID_OUT_r);// 计算占空比
    }
    else
    {
        gpio_set_level(DIR_R, GPIO_HIGH);// DIR输出高电平
        pwm_set_duty(PWM_R, -Speed_PID_OUT_r);// 计算占空比
    }
}