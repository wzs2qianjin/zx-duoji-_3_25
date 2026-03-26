#ifndef _PARAMETERS_H_
#define _PARAMETERS_H_

#define WHITE 255  //???
#define BLACK 0  //???


void All_Init(void);
void Element_unlocking(void);

// 全局参数声明
extern uint8 OSTU_Low;
extern uint8 OSTU_High;
extern int Gain_High;
extern int Gain_Low;
extern int whitehigh;
extern unsigned char ImageScanInterval;
extern unsigned char ImageScanInterval_Cross;

// 中线宏（图像中点）
#define MiddleLine ImageSensorMid

#endif