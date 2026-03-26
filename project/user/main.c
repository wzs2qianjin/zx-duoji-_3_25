#include "zf_common_headfile.h"

//故障报警灯
#define LED1                    (IO_P52 )
#define KEY_PIN        IO_PB3

#define DIR_L				( IO_P75 )			//左电机方向
#define PWM_L               ( PWMB_CH1_P74 )
                              
#define DIR_R               ( IO_P77 )			//右电机方向
#define PWM_R               ( PWMB_CH3_P76 )

// 定义按键引脚
#define KEY1_PIN        IO_PB2
#define KEY2_PIN        IO_PB3

// 开关状态变量
uint8 key1_status = 1;
uint8 key2_status = 1;

// 上一次开关状态变量
uint8 key1_last_status;
uint8 key2_last_status;

// 开关标志位
int8 key1_flag;
int8 key2_flag;


// *************************** 宏定义 ***************************
#define PIT_CH_STEER      (TIM3_PIT)

// 全局标志位（中断置位，主循环清零）
volatile uint8 flag_5ms_motor = 0;  // 5ms电机任务标志
volatile uint8 flag_3ms_steer = 0;  // 3ms舵机任务标志

// *************************** 函数声明 ***************************
void pit_handler_motor(void);    // TIM0 5ms中断回调（电机）
void pit_handler_steer(void);    // TIM1 3ms中断回调（舵机）


int16 speed2 = 0;
int16 speed1 = 0;
			
extern int8 stop_flag; 

void main(void)
{
    clock_init(SYSTEM_CLOCK_96M); 				// 时钟配置及系统初始化<务必保留>
    debug_init();                       		// 调试串口信息初始化

	gpio_init(IO_P14, GPO, 0, GPO_PUSH_PULL);	//测时间用的
	
    // 此处编写用户代码 例如外设初始化代码等
	All_Init();

    //初始化1ms中断
    pit_ms_init(PIT_CH_STEER, 1, pit_handler_steer);

    //上电延时2秒，等待系统稳定后启动
    system_delay_ms(2000);
	
	gpio_set_level(IO_P14,0);
	
    while(1)
    {		
        //system_delay_ms(100);		//测时用的
		pwm_set_duty(PWM_3, 500);
		pwm_set_duty(PWM_4, 500);
		
		
		// 读取按键（用来控制图像显示）
        key1_last_status = key1_status;
        key1_status = gpio_get_level(KEY1_PIN);
        if(key1_status && !key1_last_status){
			key1_flag ++;
		}	
		//---------------------------开启负压----------------------
		key2_last_status = key2_status;
        key2_status = gpio_get_level(KEY2_PIN);
        if(key2_status && !key2_last_status){
			key2_flag ++;
		}	
		if(key2_flag % 2 == 1)   
		{
			FYL_Running(550);
			FYR_Running(550);
		}else{
			FYL_Running(500);
			FYR_Running(500);
		}
		
		
//		//--------------------------- 开环控制，直接给电机pwm赋值 ----------------------------
//		  gpio_set_level(DIR_L, GPIO_LOW);// DIR设置低电平
////        gpio_set_level(DIR_L, GPIO_HIGH);// DIR设置高电平
//		  pwm_set_duty(PWM_L, 2500);// 设置占空比			速度是90
//		
//		  gpio_set_level(DIR_R, GPIO_LOW);// DIR设置低电平
////        gpio_set_level(DIR_R, GPIO_HIGH);// DIR设置高电平
//		  pwm_set_duty(PWM_R, 2500);// 设置占空比
		
		
		// -------------------------- 第二步：处理5ms舵机任务 --------------------------
        if(flag_3ms_steer >= 3)		//主循环太慢，==3的话很可能会因为来不及处理然后错过，错过的话后面就不可能会进来了
        {
            flag_3ms_steer -= 3;  // 清零标志  
            SteerPID_Realize((float)ImageStatus.Det_True - MiddleLine);  // 舵机PID控制（传入视觉中线差值）
        }
		
		// -------------------------- 第三步：编码器读取 --------------------------
        if(flag_5ms_motor >= 5)
        {
			flag_5ms_motor -= 5;  // 清零标志
            speed2 = -encoder_get_count(ENCODER_DIR_R);                  // 获取编码器计数
            speed1 = encoder_get_count(ENCODER_DIR_L);                  // 获取编码器计数
            encoder_clear_count(ENCODER_DIR_R);                                 		// 清空编码器计数
            encoder_clear_count(ENCODER_DIR_L);                                 		// 清空编码器计数
			
			if(stop_flag != 1){
				speed_measure();
			}else{
				pwm_set_duty(PWM_L, 0);
				pwm_set_duty(PWM_R, 0);
			}
        }
		
		// -------------------------- 第四步：视觉总处理 --------------------------
		
		show_data();		
		
		pc_command();
		
		//gpio_set_level(IO_P14,1);
		Image_Solve();		//5.58ms
		//gpio_set_level(IO_P14,0);
		
		Vofa_show();
		
    } 
}

// *************************** 中断回调函数（仅置位标志，不执行复杂逻辑） ***************************
void pit_handler_steer(void)
{
	flag_3ms_steer ++;
	flag_5ms_motor ++;
}
