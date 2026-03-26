#ifndef _ENCODER_H_
#define _ENCODER_H_

#define ENCODER_DIR_R                 	(TIM17_ENCODER)             // 带方向编码器对应使用的编码器接口x
#define ENCODER_DIR_PULSE_R       		(TIM17_ENCODER_CH1_P80)     // PULSE 对应的引脚
#define ENCODER_DIR_DIR_R           	(IO_P44)             	    // DIR 对应的引脚

#define ENCODER_DIR_L                 	(TIM18_ENCODER)             // 带方向编码器对应使用的编码器接口
#define ENCODER_DIR_PULSE_L       		(TIM18_ENCODER_CH1_P90)     // PULSE 对应的引脚
#define ENCODER_DIR_DIR_L           	(IO_P46)             	    // DIR 对应的引脚


extern int16 encoder_data_L;
extern int16 encoder_data_R;

extern float Left_Sped;
extern float Right_Sped;

void Encoder_Init(void);
void Get_Speed(int16 data_L, int16 data_R, float *Left_Speed, float *Right_Speed);
//void get_sped(void);

#endif