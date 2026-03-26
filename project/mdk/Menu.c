#include "zf_common_headfile.h"
#include "Camera.h"  // 添加Camera.h头文件包含
#include "Motor.h"

extern int16 speed1;                    // 左轮速度
extern int16 speed2;                    // 右轮速度

// 声明所有需要的外部变量
extern ImageStatustypedef ImageStatus;  // 正确的结构体声明
extern uint8 Image_Solve_Finish_Flag;

// 添加阈值变量的外部声明
extern uint8 Threshold_OSTU;
extern uint8 Threshold;

// 添加环岛判断相关变量的外部声明
extern int whitehigh;
extern uint8 left_width;
extern uint8 right_width;
extern ImageFlagtypedef ImageFlag;
extern uint8 Ring_Help_Flag;

// 环岛判断调试变量 - 从Camera.c中引入
extern uint8 left_ring_jump_found;     // 左环岛右下角跳变检测
extern uint8 right_ring_jump_found;    // 右环岛左下角跳变检测
extern uint8 left_straight_judge;       // 左边直线度
extern uint8 right_straight_judge;      // 右边直线度
extern uint8 left_corner_found;        // 左环岛左下角拐点检测
extern uint8 right_corner_found;       // 右环岛右下角拐点检测
extern uint8 ring_detect_status;        // 环岛检测状态

//圆环检测
extern uint8 yuan_detected;      // 是否检测到圆环，1表示检测到
extern uint8 yuan_center_x;      // 圆环中心横坐标
extern uint8 yuan_center_y;      // 圆环中心纵坐标

uint8 clean_image_flag = 0;
extern int8 key1_flag;

void show_data(void)
{
    // 所有变量声明必须在函数开头
    int center_diff;
    char road_type_str[20];
	
    if (mt9v03x_finish_flag){
        // 根据按键状态切换图像显示
        if(key1_flag % 2 == 1){
            // 显示图像
            ips200_show_gray_image(0, 0, mt9v03x_image[0], MT9V03X_W, MT9V03X_H, MT9V03X_W, MT9V03X_H, Threshold);
			
			// 图像高度为60，我们在第65行开始显示阈值信息
			ips200_set_color(RGB565_BLACK, RGB565_WHITE);
				
			
			// 显示实际使用的阈值
			ips200_show_string(0, 125, "Threshold:");
			ips200_show_uint8(85, 125, Threshold);
			
			// 显示中线差值（整数）
			ips200_show_string(130, 125, "Err:");
			center_diff = ImageStatus.Det_True - 43;  // 正确的结构体成员访问
			ips200_show_int32(165, 125, center_diff, 6);
			
//			ips200_show_string(0, 145, "RingSt:");
//			ips200_show_uint8(80, 145, ring_detect_status);

//			ips200_show_string(130, 145, "Lock:");
//			ips200_show_uint8(200, 145, Element_lock.LeftCirque | Element_lock.RightCirque);

//			ips200_show_string(0, 145, "L_Speed:");
//			ips200_show_int32(80, 145, speed1, 4);

//			ips200_show_string(130, 145, "R_Speed:");
//			ips200_show_int32(200, 145, speed2, 4);

			ips200_show_string(0, 145, "xo:");
			ips200_show_int32(80, 145, yuan_center_x, 4);

			ips200_show_string(130, 145, "yo:");
			ips200_show_int32(200, 145, yuan_center_y, 4);
			
			
			// 显示道路类型（数字）
			ips200_show_string(0, 165, "R_Type:");
			ips200_show_int32(70, 165, ImageStatus.Road_type, 2);
				
//			ips200_show_string(120, 165, "L-R_diff:");
//			ips200_show_int32(200, 165, left_width - right_width, 4);

			ips200_show_string(120, 165, "yuan:");
			ips200_show_int32(200, 165, yuan_detected, 4);
			
			// 显示环岛判断相关特征变量
			// 左边相关变量
			ips200_show_string(0, 185, "L_Line:");
			ips200_show_uint8(80, 185, ImageStatus.Left_Line);
			
			ips200_show_string(0, 205, "l_wid:");
			ips200_show_int32(60, 205, left_width, 4);
			
			// 右边相关变量
			ips200_show_string(120, 185, "R_Line:");
			ips200_show_uint8(200, 185, ImageStatus.Right_Line);
			
			ips200_show_string(120, 205, "r_wid:");
			ips200_show_int32(180, 205, right_width, 4);
			
			// 其他相关变量
			ips200_show_string(0, 225, "OFFLine:");
			ips200_show_uint8(70, 225, ImageStatus.OFFLine);
			
			ips200_show_string(120, 225, "whitehigh:");
			ips200_show_int32(200, 225, whitehigh, 4);
			
			// 环岛判断关键变量
			ips200_show_string(0, 240, "Ring_Flag:");
			ips200_show_int32(80, 240, ImageFlag.image_element_rings_flag, 2);
			
			ips200_show_string(120, 240, "Ring_Help:");
			ips200_show_uint8(200, 240, Ring_Help_Flag);
			
			// 环岛判断关键变量显示 - 新增调试信息
			ips200_show_string(0, 260, "LJmp:");
			ips200_show_uint8(70, 260, left_ring_jump_found);
			
			ips200_show_string(120, 260, "RJmp:");
			ips200_show_uint8(190, 260, right_ring_jump_found);
			
			ips200_show_string(0, 280, "LStr:");
			ips200_show_int32(70, 280, left_straight_judge, 3);
			
			ips200_show_string(120, 280, "RStr:");
			ips200_show_int32(190, 280, right_straight_judge, 3);
			
			ips200_show_string(0, 300, "LCor:");
			ips200_show_uint8(70, 300, left_corner_found);
			
			ips200_show_string(120, 300, "RCor:");
			ips200_show_uint8(190, 300, right_corner_found);
			
            // 设置标志位，表示下次需要清屏
            clean_image_flag = 1;
        } else {
            // 不显示图像，只在需要时清屏一次
            if(clean_image_flag == 1){
                ips200_clear(RGB565_WHITE);
                clean_image_flag = 0;  // 清屏后重置标志
				
//				// 显示舵机实际PWM
//				ips200_show_string(0, 105, "Servo PWM Real:");
//				ips200_show_int32(130,105, K5352_Duty, 6);
				
//				ips200_show_string(0, 105, "RingSt:");
//				ips200_show_uint8(80, 105, ring_detect_status);
//	
//				ips200_show_string(130, 105, "Lock:");
//				ips200_show_uint8(200, 205, Element_lock.LeftCirque | Element_lock.RightCirque);
            }
        }
	}
}
