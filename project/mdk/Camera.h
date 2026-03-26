#ifndef _CAMERA_H_
#define _CAMERA_H_

//-------------------------------------------宏定义声明--------------------------------------------------------------//
#define ImageSensorMid 43                    //图像屏幕中点
#define LimitL(L) (L = ((L < 1) ? 1 : L))    //限制幅度
#define LimitH(H) (H = ((H > 78) ? 78 : H))  //限制幅度
#define LCDH 60                              //用于图像处理图像的高度
#define LCDW 88                              //用于图像处理图像的宽度
//------------------------------------------------------------------------------------------------------------------//
//-------------------------------------------结构体变量声明----------------------------------------------------------//
typedef struct {
  int point;
  uint8 type;
} JumpPointtypedef;

//元素类型
typedef enum {
  Normol,       //无任何特征0
  Straight,     //直道1
  Cross,        //十字2
  LeftCirque,   //左圆环3
  RightCirque,  //右圆环4
  Ramp,         //坡道
  LeftObstacle, //左避障
  RightObstacle,//右避障
  Zebracross,   //斑马线5
  Running,      //直道加速6 ->仅在发车时使用
} RoadType_e;


//元素锁
typedef struct {
  uint8 Straight;     //直道
  uint8 Cross;        //十字
  uint8 LeftCirque;   //左圆环
  uint8 RightCirque;  //右圆环
  uint8 Ramp;         //坡道
  uint8 LeftObstacle; //左避障
  uint8 RightObstacle;//右避障
  uint8 Zebracross;   //斑马线
  uint8 Running;      //直道加速
} RoadType_lock;//元素锁，进行判断是否识别某元素，调试以及热车的时候使用

//每一行的属性
typedef struct {
    /*左右边边界标志    T为正常跳变边    W为无边   H为大跳变   P为障碍类多跳边的内边*/
    uint8 IsRightFind;      //右边有边标志
    uint8 IsLeftFind;       //左边有边标志
    int Wide;               //边界宽度
    int LeftBorder;         //左边界
    int RightBorder;        //右边界
    int LeftBorder2;         //左边界
    int RightBorder2;        //右边界
    int Center;             //中线

} ImageDealDatatypedef;

typedef struct {
    /*以下关于全局图像正常参数*/
    int TowPoint;             //初始比较点
    int TowPoint_True;        //实际比较点
    int Det_True;             //由GetDet()函数解算出来的平均图像偏差
    int Det_Last;

    uint8 OFFLine;            ///图像顶边
    uint8 Left_Line;          //左边丢边数
    uint8 Right_Line;         //右边丢边数

    RoadType_e Road_type;  //元素类型

} ImageStatustypedef;

typedef struct {
    int16 image_element_rings_flag;             /*圆环进程*/
    uint8 image_element_cross_flag;             /*十字进程*/
	uint8 image_element_Obsta_flag;             /*避障进程*/
    uint8 image_element_zebra_flag;             /*斑马线进程*/
    uint8 image_element_CarGO_flag;             /*直道加速进程*/
} ImageFlagtypedef;//进程判断

extern uint8 OSTU_Low;
extern uint8 OSTU_High;

extern ImageStatustypedef ImageStatus;
extern ImageDealDatatypedef ImageDeal[60];                //记录单行的信息
extern ImageFlagtypedef ImageFlag;
extern RoadType_lock Element_lock;//元素锁
extern int Gain_High;
extern int Gain_Low;

extern uint8 mt9_two_value[LCDH][LCDW];                  

extern uint8 Threshold_OSTU;//锟斤拷蚍?硷拷锟斤拷锟斤拷??
extern uint8 Threshold;//锟斤拷值
//-------------------------------------------------二值化部分--------------------------------------------------------//
void Image_Solve(void);
void Image_Copy_Compress_Half(void);
void Binary_Dajin(void);
//------------------------------------------------------------------------------------------------------------------//

//-------------------------------------------------巡线部分----------------------------------------------------------//
void GetJumpPointFromDet(uint8* p,char type,int L,int H,JumpPointtypedef* JumpPoint);
// 获取真实的赛道边界函数声明
void Get_Actually_L_R_Line(int row, uint8 type, JumpPointtypedef* JumpPoint);

//-------------------------------------------------检测圆环----------------
void Detect_yuan(void);


#endif