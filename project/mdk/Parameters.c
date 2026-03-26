#include "zf_common_headfile.h"

//故障报警灯
#define LED1                    (IO_P52 )
#define KEY_PIN        IO_PB3

//激光头引脚
#define LASER_HEAD_PIN IO_P67

//WiFi宏定义
#define WIFI_SSID_TEST          "ZUOZUOZUO"
#define WIFI_PASSWORD_TEST      "20060417" // 如果需要连接的WIFI 没有密码则需要将 这里 替换为 NULL

// 全局参数定义
uint8 OSTU_Low=0;
uint8 OSTU_High=0;
int Gain_High=0;
int Gain_Low=0;
int whitehigh;
unsigned char ImageScanInterval;
unsigned char ImageScanInterval_Cross;

uint16 BG = 300;           // 曝光时间

float SteerP = 0.0, SteerD = 0.0,SteerP2 = 0.0;

//// 图像备份数组，在发送前将图像备份再进行发送，这样可以避免图像出现撕裂的问题
//uint8 far image_copy[LCDH][LCDW];

void All_Init(void)
{
	gpio_init(LED1, GPO, 0, GPO_PUSH_PULL);
	gpio_init(KEY_PIN, GPI, 1, GPI_PULL_UP);
	
	
	//屏幕，摄像头初始化
	ips200_init();
    ips200_show_string(0, 0, "mt9v03x init.");
    while(1)
    {
        system_delay_ms(100);   
        if(mt9v03x_init())
            ips200_show_string(0, 16, "mt9v03x reinit.");
        else
            break;
		gpio_toggle_level(LED1);                                 // 短延时快速闪灯表示异常
    }
    ips200_show_string(0, 16, "init success.");
	ips200_clear(RGB565_WHITE);
	
	mt9v03x_set_exposure_time(BG);//曝光时间初始化，需要调节曝光的话需要先进行一次初始化
	
	Motor_Init();
	Servo_Init();
	Encoder_Init();
	Buzzer_Init();
	
	//激光初始化
	gpio_init(LASER_HEAD_PIN, GPO, 0, GPO_PUSH_PULL);
	
	//串口初始化
	if(wireless_uart_init())                                          // 判断是否通过初始化
    {
        while(1)                                                      // 初始化失败就在这进入死循环
        {
            gpio_toggle_level(LED1);                                  // 翻转 LED 引脚输出电平 控制 LED 亮灭
            system_delay_ms(100);                                     // 短延时快速闪灯表示异常
        }
    }
	wireless_uart_send_byte('\r');
    wireless_uart_send_byte('\n');
    wireless_uart_send_string("SEEKFREE wireless uart demo.\r\n");    // 初始化正常 输出测试信息
	
//	//WiFi图传初始化
//	while(wifi_spi_init(WIFI_SSID_TEST, WIFI_PASSWORD_TEST))
//    {
//        printf("\r\n connect wifi failed. \r\n");
//        system_delay_ms(100);                                                   // 初始化失败 等待 100ms
//    }

//    printf("\r\n module version:%s",wifi_spi_version);                          // 模块固件版本
//    printf("\r\n module mac    :%s",wifi_spi_mac_addr);                         // 模块 MAC 信息
//    printf("\r\n module ip     :%s",wifi_spi_ip_addr_port);                     // 模块 IP 地址

//    // zf_device_wifi_spi.h 文件内的宏定义可以更改模块连接(建立) WIFI 之后，是否自动连接 TCP 服务器、创建 UDP 连接、创建 TCP 服务器等操作
//    if(1 != WIFI_SPI_AUTO_CONNECT)                                              // 如果没有开启自动连接 就需要手动连接目标 IP
//    {
//        while(wifi_spi_socket_connect(                                          // 向指定目标 IP 的端口建立 TCP 连接
//            "TCP",                                                              // 指定使用TCP方式通讯
//            WIFI_SPI_TARGET_IP,                                                 // 指定远端的IP地址，填写上位机的IP地址
//            WIFI_SPI_TARGET_PORT,                                               // 指定远端的端口号，填写上位机的端口号，通常上位机默认是8080
//            WIFI_SPI_LOCAL_PORT))                                               // 指定本机的端口号
//        {
//            // 如果一直建立失败 考虑一下是不是没有接硬件复位
//            printf("\r\n Connect TCP Servers error, try again.");
//            system_delay_ms(100);                                               // 建立连接失败 等待 100ms
//        }
//    }
//	
//	// 逐飞助手初始化 数据传输使用高速WIFI SPI
//	seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_WIFI_SPI);
//	
//	seekfree_assistant_camera_information_config(SEEKFREE_ASSISTANT_MT9V03X, image_copy[0], LCDW, LCDH);
	//-------------------------------
	
	FuYa();
	
	Speed_decision();//电机参数初始化
	
	OSTU_Low = 40;//二值化最低阈值
    OSTU_High = 200;//二值化最高阈值
    Gain_High = 9;//白列最高阈值
    Gain_Low = -3;//白列最低阈值

    whitehigh = 0;                       //初始白列
    ImageStatus.TowPoint = 27;           //初始前瞻32 30
    ImageScanInterval = 3;               //扫边范围    上一行的边界+-ImageScanInterval
    ImageScanInterval_Cross = 3;         //十字扫线范围
	
	/**舵机方向环pd参数**/
    SteerP = 11.3;		//13.5;//P 16.5
    SteerD = 3.2;		//16;//D 45
	SteerP2 = 1.0;

    SteerPIDdata.P = SteerP;
    SteerPIDdata.D = SteerD;
	SteerPIDdata.KP2 = SteerP2;
	
	/**元素锁初始化 - 启用所有元素检测**/
	Element_lock.Straight = 1;      // 直道检测
	Element_lock.Cross = 1;         // 十字检测
	Element_lock.LeftCirque = 1;    // 左环岛检测
	Element_lock.RightCirque = 1;   // 右环岛检测
	Element_lock.Ramp = 1;          // 坡道检测
	Element_lock.LeftObstacle = 1;  // 左避障检测
	Element_lock.RightObstacle = 1; // 右避障检测
	Element_lock.Zebracross = 1;    // 斑马线检测
	Element_lock.Running = 1;       // 直道加速检测
}