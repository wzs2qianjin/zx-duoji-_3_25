#include "zf_common_headfile.h"
#include <string.h>   // 需要包含以使用 memcmp
#include <stdio.h>    // 需要包含以使用sscanf
#include "Motor.h"
 
extern int8 stop_flag; 
extern float Speed_P_l, Speed_I_l, Speed_D_l;
extern float Speed_P_r, Speed_I_r, Speed_D_r; 


extern int16 Speed_Goal;
extern int16 nowspeed;
/**
 * @brief 处理接收到的无线命令
 */
void pc_command(void)
{
	uint8 buffer[32];
	uint8 len;
	float param_value;
	char param_type;
	char confirm_msg[32];

	len = wireless_uart_read_buffer(buffer, 32);
	
	if (len >= 4 && memcmp(buffer, "stop", 4) == 0)
    {
        stop_flag = 1;
 
        // 可选：发送确认信息回电脑端，方便调试
        wireless_uart_send_string("xiaochetingzhi.\r\n");
    }
	else if (len >= 2 && (buffer[0] == 'p' || buffer[0] == 'i' || buffer[0] == 'd'))
	{
		// 解析PID参数设置命令，格式如：p45, i0.2, d8.0
        if (sscanf((char*)buffer, "%c%f", &param_type, &param_value) == 2)
        {
            switch(param_type)
            {
                case 'p':
                case 'P':
                    Speed_P_l = param_value;
                    Speed_P_r = param_value;
                    wireless_uart_send_string("P set to: ");
                    break;
                    
                case 'i':
                case 'I':
                    Speed_I_l = param_value;
                    Speed_I_r = param_value;
                    wireless_uart_send_string("I set to: ");
                    break;
                    
                case 'd':
                case 'D':
                    Speed_D_l = param_value;
                    Speed_D_r = param_value;
                    wireless_uart_send_string("D set to: ");
                    break;
                    
                default:
                    wireless_uart_send_string("Invalid parameter type\r\n");
                    return;
            }
            
            // 发送确认信息
            sprintf(confirm_msg, "%.2f\r\n", param_value);
            wireless_uart_send_string(confirm_msg);
        }
        else
        {
            wireless_uart_send_string("Format error\r\n");
        }
	}
	
}

void Vofa_show(void){
	//打印实际速度和目标速度
	char buffer[32];
	sprintf(buffer, "%d,%d\r\n", nowspeed, Speed_Goal);
	wireless_uart_send_string(buffer);
}