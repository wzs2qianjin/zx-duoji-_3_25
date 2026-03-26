#include "zf_common_headfile.h"
#include "Encoder.h"

int16 encoder_data_L = 0;
int16 encoder_data_R = 0;

void Encoder_Init(void) {
    encoder_dir_init(ENCODER_DIR_R, ENCODER_DIR_PULSE_R, ENCODER_DIR_DIR_R); 
    encoder_dir_init(ENCODER_DIR_L, ENCODER_DIR_PULSE_L, ENCODER_DIR_DIR_L);
}

void Get_Speed(int16 data_L, int16 data_R, float *Left_Speed, float *Right_Speed)
{
    uint8 Len = 120;//120cm
    float C_L = 0,C_R = 0;
    double L_pulse = 0,R_pulse = 0;

    L_pulse = (double)Len / 14175;//单位脉冲运动的长度
    R_pulse = (double)Len / 14050;//单位脉冲运动的长度

    C_L = (float)L_pulse * data_L;//总长度
    C_R = (float)R_pulse * data_R;//总长度

    //单位cm/s;
    *Left_Speed = C_L * 200;//速度 = 长度 / 时间
    *Right_Speed = C_R * 200;//速度 = 长度 / 时间
}

//void get_sped(void){
//	speed1 = encoder_get_count(ENCODER_DIR_L);     // 定时器取值
//    speed2 =  -encoder_get_count(ENCODER_DIR_R);     // 定时器取值
//	encoder_clear_count(ENCODER_DIR_L);             // 定时器清零
//    encoder_clear_count(ENCODER_DIR_R);             // 定时器清零
//}