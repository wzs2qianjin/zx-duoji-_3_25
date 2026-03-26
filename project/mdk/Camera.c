#include "zf_common_headfile.h"
#include "Camera.h"
#include "Parameters.h"

void ZY_limit(void);
void Element_Handle_Left_Rings(void);
void Element_Handle_Right_Rings(void);
void Get_Deviation(void);


uint8 far mt9_two_value[LCDH][LCDW]={0};                  //专门用来存储二值化信息，用于巡线


uint8 Threshold_OSTU = 0;//大津法计算阈值
uint8 Threshold = 0;//阈值

ImageStatustypedef ImageStatus;						//图像信息
ImageDealDatatypedef ImageDeal[60];                 //记录每行的信息
ImageFlagtypedef ImageFlag;//标志位
RoadType_lock Element_lock;//元素锁

static uint8 BottomBorderRight = 79,                  //59行右边界
             BottomBorderLeft = 0,                    //59行左边界
             BottomCenter = 0;                        //59行中点
static uint8* PicTemp;                             //存储单行图像->指针变量，用于读取像素值，进行黑白判断，1->白;0->黑
extern unsigned char ImageScanInterval;                         //扫描范围    上一行的边界+-ImageScanInterval
extern unsigned char ImageScanInterval_Cross;                   //270度左右的十字的扫描范围
extern unsigned char OSTU_Low;
extern unsigned char OSTU_High;
uint8 ExtenLFlag = 0;                           //是否延长左标志
uint8 ExtenRFlag = 0;                           //是否延长右标志

extern int16 Speed_Goal;          

extern int8 stop_flag; 

static int IntervalLow = 0, IntervalHigh = 0;      //左右边的扫描区间
static uint8 Ysite = 0, Xsite = 0;               //Y坐标=行

static int ytemp = 0;                       //中间量
static float center_slope = 0;                   //中线斜率

// `Gain_High` 和 `Gain_Low` 在 `Parameters.c` 中定义，这里不再重复定义
float whitehigh_float = 0;
// `whitehigh` is defined in Parameters.c; declare extern to avoid redefinition
extern int whitehigh;

uint8 Ring_Help_Flag = 0;                      //环辅助标志
int Repair_Point_Xsite,Repair_Point_Ysite;     //补线的坐标点
int Point_Xsite,Point_Ysite;                   //终点的坐标点

uint8 Image_Solve_Finish_Flag = 0;

// 环岛判断调试变量 - 可以被外部访问
uint8 left_ring_jump_found = 0;                // 左环岛右下角跳变检测
uint8 right_ring_jump_found = 0;               // 右环岛左下角跳变检测
uint8 left_straight_judge = 0;                  // 左边直线度
uint8 right_straight_judge = 0;                 // 右边直线度
uint8 left_corner_found = 0;                   // 左环岛左下角拐点检测
uint8 right_corner_found = 0;                  // 右环岛右下角拐点检测
uint8 ring_detect_status = 0;                  // 环岛检测状态 (0:未检测, 1:左环岛, 2:右环岛)

// 圆环检测相关全局变量
uint8 yuan_detected = 0;      // 是否检测到圆环，1表示检测到
uint8 yuan_center_x = 0;      // 圆环中心横坐标
uint8 yuan_center_y = 0;      // 圆环中心纵坐标

//图像信息
int Err = 0;                           //偏差值，用于计算横向偏移

/*-----------------------------------------------------------------------------------------------------
元素识别的标志位定义；
-----------------------------------------------------------------------------------------------------*/
uint8 Straight_Flag = 0;                                                        //直线标志位

uint8 Half_Road_Wide[60] = {  //直道路宽的一半（所有元素已减1）
    2, 3, 4, 5, 5, 6, 7, 7, 8, 9,
    9,10,11,11,12,12,13,14,14,15,
    16,16,17,17,18,18,19,19,20,21,
    21,22,22,23,23,24,25,26,26,27,
    28,29,29,30,31,31,32,33,33,34,
    34,35,36,36,37,37,38,38,38,39,
};

uint8 Half_Road_Wide_B[60] =                      //避障赛道半宽
{
     2, 3, 3, 4, 4, 4, 5, 5, 6, 6,
     7, 7, 8, 8, 8, 9,10,10,11,11,
    11,12,12,13,13,14,14,15,15,15,
    16,16,17,17,18,18,18,19,19,20,
    21,21,21,22,22,23,23,23,24,24,
    25,26,26,26,27,28,29,29,29,30,
};

float Weighting[10] = {0.96, 0.92, 0.88, 0.83, 0.77,0.71, 0.65, 0.59, 0.53, 0.47};//10个权重参数，越近的权重越大，影响越大，越远呈正态分布减小

//中线权重表
const uint8 Weight[MT9V03X_H]=                  //取10-60行的权重
{
        1, 1, 1, 1, 1, 1, 1, 1, 1, 1,              //图像较远00 到09 行权重
        1, 1, 1, 1, 1, 1, 1, 1, 1, 1,              //图像较远10 到19 行权重
        1, 1, 1, 1, 1, 1, 1, 1, 1, 1,              //图像较远20 到29 行权重
        1, 3, 5, 7, 9,11,13,15,17,19,              //图像较远30 到39 行权重
       19,17,15,13,11, 9, 7, 5, 3, 1,              //图像较远40 到49 行权重
        1, 1, 1, 1, 1, 1, 1, 1, 1, 1,              //图像较远50 到59 行权重
        1, 1, 1, 1, 1, 1, 1, 1, 1, 1,              //图像较远60 到69 行权重
};//权重只选取某一范围作为主要行，并且经过多次测试图像稳定
  //这里没有固定范围，来源于多次实际测试后就可以
  //因为实际使用的时候取权重取平均，所以数据范围的平均值没什么影响


//复制和压缩函数
void Image_Copy_Compress_Half(void)
{
    int i, j;
    int src_row, src_col;
    
    // 高度方向：每2行取1行 (120 -> 60)
    // 宽度方向：每2列取1列 (176 -> 88)
    // 同时去掉左右各6列
    
    for (i = 0; i < LCDH; i++)  // LCDH = 60
    {
        src_row = i << 1;  // i * 2，相当于高度减半
        
        for (j = 0; j < LCDW; j++)  // LCDW = 88
        {
            src_col = (j << 1) + 6;  // j*2 + 6，宽度减半并跳过左边6列
            
            // 直接复制像素值，同时完成压缩
            mt9_two_value[i][j] = mt9v03x_image[src_row][src_col];
        }
    }
    
    mt9v03x_finish_flag = 0;  // 使用完一帧，可以开始传输下一帧
}

//二值化
void Binary_Dajin(void)
{
	int i,j;
    Threshold_OSTU = GetOSTU((uint8 *)mt9_two_value, LCDW, LCDH);//获取大津阈值
    Threshold = Threshold_OSTU;

    //限幅  后续需要修改，根据图像平均灰度来修改阈值范围
    if(Threshold < OSTU_Low) Threshold = OSTU_Low;
    else if(Threshold > OSTU_High) Threshold = OSTU_High;

    for (i = 0; i < LCDH; i++)
    {
        for (j = 0; j < LCDW; j++)
        {
            if (mt9_two_value[i][j] > Threshold)         //阈值越高表示白色越多，浅色图像也会显示白色
                mt9_two_value[i][j] = 1;  //白
            else
                mt9_two_value[i][j] = 0;  //黑
        }
    }
}

//-------------------------------------------------二值化处理--------------------------------------------------------//
//第一个参数是需要查找的数组（88个点）
//第二个参数是扫描左边还是扫描右边
//第三个是开始和结束
void GetJumpPointFromDet(uint8* p,char type,int L,int H,JumpPointtypedef* JumpPoint)
{
    int i = 0;
    if (type == 'L')                              //扫描左边
    {
        for (i = H; i >= L; i--)
        {
            if (*(p + i) == 1 && *(p + i - 1) != 1)   //由白变黑
            {
                JumpPoint->point = i;                           //记录跳变点
                JumpPoint->type = 'T';                          //确定类型
                break;
            }
            else if (i == (L + 1))                  //如果扫描完也没找到
            {
                if (*(p + (L + H) / 2) != 0)            //如果中间点是白点
                {
                    JumpPoint->point = (L + H) / 2;               //认为左边线是中点
                    JumpPoint->type = 'W';                        //非正确跳变且中间为白，认为没有边（都是白的）
                    break;
                }
                else                                  //非正确跳变且中间为黑
                {
                    JumpPoint->point = H;                         //如果中间点是黑点
                    JumpPoint->type = 'H';                        //左边线直接最大值，认为是大跳变
                    break;
                }
            }
        }
    }
    else if (type == 'R')                       //扫描右边
    {
        for (i = L; i <= H; i++)                    //从左到右扫描
        {
            if (*(p + i) == 1 && *(p + i + 1) != 1)   //由白到黑的变化
            {
                JumpPoint->point = i;                           //记录
                JumpPoint->type = 'T';
                break;
            }
            else if (i == (H - 1))                  //如果扫描完也没找到
            {
                if (*(p + (L + H) / 2) != 0)            //如果中间点是白点
                {
                    JumpPoint->point = (L + H) / 2;               //右边认为是中点
                    JumpPoint->type = 'W';
                    break;
                }
                else                                  //如果中间点是黑点
                {
                    JumpPoint->point = L;                         //右边直接取最小值
                    JumpPoint->type = 'H';
                    break;
                }
            }
        }
    }
}


//-------------------------------------------------巡线处理---------------------------------------------------//
//绘制底边，需要准确找到所有底边并进行循环
//对底边要求较高
static uint8 DrawLinesFirst(void)
{
    PicTemp = mt9_two_value[59];    //从底边开始

    if (*(PicTemp + ImageSensorMid) == 0)                 //如果底边图像中点为黑，异常情况
    {
        for (Xsite = 0; Xsite < ImageSensorMid; Xsite++)    //向两边找
        {   //从中点开始往两边找黑白跳变点：中点为黑，那么找到的第一个白点就是黑白跳变
            if (*(PicTemp + ImageSensorMid - Xsite) != 0)       //一旦找到，记录距离，并break
                break;                                          //并记录Xsite
            if (*(PicTemp + ImageSensorMid + Xsite) != 0)
                break;
        }

        //黑白跳变点在哪边的情况：如果左边找到白点，右边没找到白点，那么整个区域为全黑，此时小车位置偏右
        if (*(PicTemp + ImageSensorMid - Xsite) != 0)               //如果左边找到的话
        {
            BottomBorderRight = ImageSensorMid - Xsite + 1;         // 59行右边边界
            for (Xsite = BottomBorderRight; Xsite > 0; Xsite--)     //开始找59行左边
            {
                if (*(PicTemp + Xsite) == 0 &&
                    *(PicTemp + Xsite - 1) == 0)                    //连续两个黑点  //感觉之后可以改为连续三个黑点 稳定一些
                {
                    BottomBorderLeft = Xsite;                       //左边找到点
                    break;
                }
                else if (Xsite == 1)
                {
                    BottomBorderLeft = 0;                           //如果到了最左边，认为左边边界为0
                    break;
                }
            }
        }
        else if (*(PicTemp + ImageSensorMid + Xsite) != 0)          //如果右边找到的话
        {
            BottomBorderLeft = ImageSensorMid + Xsite - 1;          // 59行左边边界
            for (Xsite = BottomBorderLeft; Xsite < 79; Xsite++)     //开始找59行右边
            {
                if (*(PicTemp + Xsite) == 0 &&
                    *(PicTemp + Xsite + 1) == 0)                    //连续两个黑点，认为
                {
                    BottomBorderRight = Xsite;                      //右边找到点
                    break;
                }
                else if (Xsite == 78)
                {
                    BottomBorderRight = 79;                         //如果到了最右边，认为右边边界为79
                    break;
                }
            }
        }
    }
    else                                                            //左边线中点是白的，比较正常的情况
    {   //在中间点是白点的情况下，如果从左到右或者从右到左没找到连续两个白点的话，代表此时左边界或者右边界就是39（中间点），一般在弯道中会这样
        for (Xsite = 79; Xsite >ImageSensorMid; Xsite--)            //一个点一个点地搜索右边线  所以是从右向左搜索
        {   //从黑到白，遇到两个白点即可认为是黑白跳变点
            if (*(PicTemp + Xsite) == 1 &&
                *(PicTemp + Xsite - 1) == 1)                        //找到两个连续白点，认为是边界
            {
                BottomBorderRight = Xsite;                          //找到并记录
                break;
            }
            else if (Xsite == 40)
            {
                BottomBorderRight = 43;                             //没找到右边边界设为39
                break;
            }
        }
        for (Xsite = 0; Xsite < ImageSensorMid; Xsite++)            //一个点一个点地搜索左边线
        {
            if (*(PicTemp + Xsite) == 1 &&
                *(PicTemp + Xsite + 1) == 1)                        //找到两个连续白点，认为是边界
            {
                BottomBorderLeft = Xsite;                           //找到并记录
                break;
            }
            else if (Xsite == 38)
            {
                BottomBorderLeft = 43;                              //没找到左边边界设为39
                break;
            }
        }
    }

    BottomCenter =(BottomBorderLeft + BottomBorderRight) / 2;   // 59行中点直接取平均
    ImageDeal[59].LeftBorder = BottomBorderLeft;                //底边信息记录一下，为下一行找下一行做准备
    ImageDeal[59].RightBorder = BottomBorderRight;
    ImageDeal[59].Center = BottomCenter;                        //确定底边
    ImageDeal[59].Wide = BottomBorderRight - BottomBorderLeft;  //存储宽度信息
    ImageDeal[59].IsLeftFind = 'T';
    ImageDeal[59].IsRightFind = 'T';
    for (Ysite = 58; Ysite > 54; Ysite--)                       //由中间向两边确定底边五行
    {
        PicTemp = mt9_two_value[Ysite];
        for (Xsite = 79; Xsite > ImageDeal[Ysite + 1].Center;Xsite--)                //从右向左搜索      最左到下一行中线          依旧和前面一样的搜索
        {
            if (*(PicTemp + Xsite) == 1 && *(PicTemp + Xsite - 1) == 1)                 //找到两个连续白点，认为是右边边界
            {
                ImageDeal[Ysite].RightBorder = Xsite;
                break;
            }
            else if (Xsite == (ImageDeal[Ysite + 1].Center+1))
            {
                ImageDeal[Ysite].RightBorder = ImageDeal[Ysite + 1].Center;
                break;
            }
        }
        for (Xsite = 0; Xsite < ImageDeal[Ysite + 1].Center;Xsite++)          
        {
            if (*(PicTemp + Xsite) == 1 && *(PicTemp + Xsite + 1) == 1)
            {
                ImageDeal[Ysite].LeftBorder = Xsite;
                break;
            }
            else if (Xsite == (ImageDeal[Ysite + 1].Center-1))
            {
                ImageDeal[Ysite].LeftBorder = ImageDeal[Ysite + 1].Center;
                break;
            }
        }
        ImageDeal[Ysite].IsLeftFind = 'T';                        //这些信息存储到结构体
        ImageDeal[Ysite].IsRightFind = 'T';
        ImageDeal[Ysite].Center = (ImageDeal[Ysite].RightBorder + ImageDeal[Ysite].LeftBorder) /2; //存储中点
        ImageDeal[Ysite].Wide = ImageDeal[Ysite].RightBorder - ImageDeal[Ysite].LeftBorder;      //存储宽度

    }
    return 'T';
}


static void DrawLinesProcess(void)  //绘制过程
{
    uint8 L_Found_T = 'F';   //确定无边斜率的基准有边行是否被找到的标志
    uint8 Get_L_line = 'F';  //找到这一帧图像的基准左斜率
    uint8 R_Found_T = 'F';   //确定无边斜率的基准有边行是否被找到的标志
    uint8 Get_R_line = 'F';  //找到这一帧图像的基准右斜率
    float D_L = 0;           //延长线左边线斜率
    float D_R = 0;           //延长线右边线斜率
    int ytemp_W_L;           //记住首次左丢边行
    int ytemp_W_R;           //记住首次右丢边行
    ExtenRFlag = 0;          //标志位清0
    ExtenLFlag = 0;
    for (Ysite = 54 ; Ysite > ImageStatus.OFFLine; Ysite--)            //前5行处理完了，从55行到设定的不处理行OFFLine
    {                        //太远的图像稳定性差，OFFLine以后的不处理
        JumpPointtypedef JumpPoint[2];                                          // 0,1 -> 左右
        int ysite = 0;
        uint8 L_found_point = 0;
        uint8 R_found_point = 0;
		PicTemp = mt9_two_value[Ysite];

        //全局变量ImageScanInterval已经在All_Init函数中初始化了，表示扫描区间
        //先扫描右边线
        IntervalLow =ImageDeal[Ysite + 1].RightBorder -ImageScanInterval;             //从下一行右边界-Interval的点开始（确定扫描开始点）
        IntervalHigh =ImageDeal[Ysite + 1].RightBorder + ImageScanInterval;           //从下一行右边界+Interval的点结束（确定扫描结束点）

        LimitL(IntervalLow);   //确定扫描区间并限制在0-79之间
        LimitH(IntervalHigh);  //确定扫描区间并限制在0-79之间
        GetJumpPointFromDet(PicTemp, 'R', IntervalLow, IntervalHigh,&JumpPoint[1]);     //扫右边线

        //再扫描左边线
        IntervalLow =ImageDeal[Ysite + 1].LeftBorder -ImageScanInterval;                //从下一行左边界-5的点开始（确定扫描开始点）
        IntervalHigh =ImageDeal[Ysite + 1].LeftBorder +ImageScanInterval;               //从下一行左边界+5的点结束（确定扫描结束点）

        LimitL(IntervalLow);   //确定扫描区间并限制
        LimitH(IntervalHigh);  //确定扫描区间并限制
        GetJumpPointFromDet(PicTemp, 'L', IntervalLow, IntervalHigh,&JumpPoint[0]);

        if (JumpPoint[0].type =='W')                                                    //如果左边线没找到，区间内10个点都是白点
        {
            ImageDeal[Ysite].LeftBorder = ImageDeal[Ysite + 1].LeftBorder;                 //左边线沿用上一行的值
        }
        else                                                                          //左边线找到了
        {
            ImageDeal[Ysite].LeftBorder = JumpPoint[0].point;                             //记录跳变点
        }

        if (JumpPoint[1].type == 'W')                                                   //如果右边线没找到
        {
            ImageDeal[Ysite].RightBorder =ImageDeal[Ysite + 1].RightBorder;               //右边线沿用上一行的值
        } else                                                                          //右边线找到了
        {
            ImageDeal[Ysite].RightBorder = JumpPoint[1].point;                            //记录跳变点
        }

        ImageDeal[Ysite].IsLeftFind =JumpPoint[0].type;                                 //记录是否找到边线，用于后续处理
        ImageDeal[Ysite].IsRightFind = JumpPoint[1].type;

        //重新确定那些大跳变（即按上一行算出的搜线范围的中心点是黑的）的边缘，有边界
        if ( ImageDeal[Ysite].IsLeftFind == 'H' || ImageDeal[Ysite].IsRightFind == 'H')
        {
            //处理跳变点
            if (ImageDeal[Ysite].IsLeftFind == 'H')
            {   //处理左边
                for(Xsite = (ImageDeal[Ysite].LeftBorder + 1); Xsite <= (ImageDeal[Ysite].RightBorder - 1); Xsite++) //在左右边界之间进行扫描
                {
                    if ((*(PicTemp + Xsite) == 0) && (*(PicTemp + Xsite + 1) != 0)) //从黑变白
                    {
                        ImageDeal[Ysite].LeftBorder =Xsite;                                 //将左边线的右边有黑白跳变的点作为左边线直接取用
                        ImageDeal[Ysite].IsLeftFind = 'T';
                        break;
                    }
                    else if (*(PicTemp + Xsite) != 0)                                   //一旦出现白点就停止
                        break;
                    else if (Xsite ==(ImageDeal[Ysite].RightBorder - 1))
                    {
                        ImageDeal[Ysite].IsLeftFind = 'T';
                        break;
                    }
                }
            }
            if (ImageDeal[Ysite].IsRightFind == 'H')
            {   //处理右边
                for (Xsite = (ImageDeal[Ysite].RightBorder - 1); Xsite >= (ImageDeal[Ysite].LeftBorder + 1); Xsite--)
                {
                    if ((*(PicTemp + Xsite) == 0) && (*(PicTemp + Xsite - 1) != 0))
                    {
                        ImageDeal[Ysite].RightBorder = Xsite;                    //将右边线的左边有黑白跳变的点作为右边线直接取用
                        ImageDeal[Ysite].IsRightFind = 'T';
                        break;
                    }
                    else if (*(PicTemp + Xsite) != 0)
                        break;
                    else if (Xsite == (ImageDeal[Ysite].LeftBorder + 1))
                    {
                        ImageDeal[Ysite].RightBorder = Xsite;
                        ImageDeal[Ysite].IsRightFind = 'T';
                        break;
                    }
                }
            }
            //进一步确定左右边界后，对图像宽度进行限制
            if ((ImageDeal[Ysite].RightBorder - ImageDeal[Ysite].LeftBorder) <= 7)                              //图像宽度限制
            {
                ImageStatus.OFFLine = Ysite + 1;  //如果当前行宽度比7小了，后面直接不要
                break;
            }
        }

        /***********进一步确定无边线************/

        //在底边全无线的情况下要重点讨论，补线
        //找到当前位置的第一次出现的无边线，然后往无边线的上方去找右边线，如果找到的线大于8条，认为找到了基准线，然后计算延长线的斜率，在无边线中进行补线，否则不补
        if (ImageDeal[Ysite].IsRightFind == 'W' && Ysite > 10 && Ysite < 50)                     //如果当前位置无边线
        {
            //如果首次丢边行下面的行是多次丢边的，则没必要给无边行做延长线进行二次确定
            if (Get_R_line == 'F')    //这一帧图像没有跑过这个找基准线的代码段才运行
            {
                Get_R_line = 'T';       //找了，一帧图像只跑一次，置为T->找的是首次右丢边行！！！！
                ytemp_W_R = Ysite + 2;
                for (ysite = Ysite + 1; ysite < Ysite + 15; ysite++)
                {
                    if (ImageDeal[ysite].IsRightFind =='T')  //往无边行下面搜索  一般都是有边的
                        R_found_point++;
                }
                if (R_found_point >8)                      //找到基准斜率边  做延长线重新确定无边   当有边的点数大于8
                {
                    D_R = ((float)(ImageDeal[Ysite + R_found_point].RightBorder - ImageDeal[Ysite + 3].RightBorder)) /((float)(R_found_point - 3));
                                                  //求下面这些点连起来的斜率
                                                  //好给无边行做延长线做个基准
                    if (D_R > 0)
                    {
                        R_Found_T ='T';                       //如果斜率大于0  那么找到了这个基准行  因为梯形畸变
                                              //所以一般情况都是斜率大于0  小于0的情况也不用延长 没必要
                    }
                    else
                    {
                        R_Found_T = 'F';                      //没有找到这个基准行
                        if (D_R < 0)
                            ExtenRFlag = 'F';                   //这个标志位用于十字角点补线  防止图像误补用的
                    }
                }
            }
            if (R_Found_T == 'T')
                ImageDeal[Ysite].RightBorder =ImageDeal[ytemp_W_R].RightBorder -D_R * (ytemp_W_R - Ysite);  //如果找到了，那么以基准线进行延长

            LimitL(ImageDeal[Ysite].RightBorder);  //限制
            LimitH(ImageDeal[Ysite].RightBorder);  //限制
        }

        if (ImageDeal[Ysite].IsLeftFind == 'W' && Ysite > 10 && Ysite < 50)    //下面同理  左边界
        {
            if (Get_L_line == 'F')
            {
                Get_L_line = 'T';
                ytemp_W_L = Ysite + 2;
                for (ysite = Ysite + 1; ysite < Ysite + 15; ysite++)
                {
                    if (ImageDeal[ysite].IsLeftFind == 'T')
                    L_found_point++;
                }
                if (L_found_point > 8)              //找到基准斜率边  做延长线重新确定无边
                {
                    D_L = ((float)(ImageDeal[Ysite + 3].LeftBorder -ImageDeal[Ysite + L_found_point].LeftBorder)) /((float)(L_found_point - 3));
                    if (D_L > 0)
                    {
                        L_Found_T = 'T';
                    }
                    else
                    {
                        L_Found_T = 'F';
                        if (D_L < 0)
                            ExtenLFlag = 'F';
                    }
                }
            }

            if (L_Found_T == 'T')
                ImageDeal[Ysite].LeftBorder =ImageDeal[ytemp_W_L].LeftBorder + D_L * (ytemp_W_L - Ysite);
            LimitL(ImageDeal[Ysite].LeftBorder);  //限幅
            LimitH(ImageDeal[Ysite].LeftBorder);  //限幅
        }


        LimitL(ImageDeal[Ysite].LeftBorder);   //限制
        LimitH(ImageDeal[Ysite].LeftBorder);   //限制
        LimitL(ImageDeal[Ysite].RightBorder);  //限制
        LimitH(ImageDeal[Ysite].RightBorder);  //限制

        ImageDeal[Ysite].Wide = ImageDeal[Ysite].RightBorder - ImageDeal[Ysite].LeftBorder;//获取图像宽度
        ImageDeal[Ysite].Center =(ImageDeal[Ysite].RightBorder + ImageDeal[Ysite].LeftBorder) / 2;

        //获取当前行的实际边界
        Get_Actually_L_R_Line(Ysite, 'L', &JumpPoint[0]);
        Get_Actually_L_R_Line(Ysite, 'R', &JumpPoint[1]);

        //进一步确定视觉距离
        if (ImageDeal[Ysite].Wide <= 7)
        {
            ImageStatus.OFFLine = Ysite + 1;
            break;
        }

        //当图像宽度小于7，或者左右边达到一定阈值时，停止巡线
        else if(ImageDeal[Ysite].RightBorder <= 10 ||ImageDeal[Ysite].LeftBorder >= 70)
        {
            ImageStatus.OFFLine = Ysite + 1;
            break;
        }
    }
}


//获取当前行的实际左右边界，主要用于元素的个数判断
void Get_Actually_L_R_Line(int row, uint8 type,JumpPointtypedef* JumpPoint)
{
    if (type == 'L')
    {
        ImageDeal[row].LeftBorder2 = 1; //默认右边边界为最左边
        if (JumpPoint->type == 'H' || JumpPoint->type == 'W')//为跳变点或者无边边界
        {
			int i;
            for (i = LCDW / 2; i > 0; i--)
            {
                if (mt9_two_value[row][i + 1] == 1 && mt9_two_value[row][i] == 0)//从中间往左寻找白黑跳变点
                {
                    ImageDeal[row].LeftBorder2 = i;
                    break;
                }
            }
        }
        else if(JumpPoint->type == 'T')//如果是跳变点
            ImageDeal[row].LeftBorder2 = ImageDeal[row].LeftBorder;
    }

    else if (type == 'R')
    {
        ImageDeal[row].RightBorder2 = 79;
        if (JumpPoint->type == 'H' || JumpPoint->type == 'W')//为跳变点或者无边边界
        {
			int i;
            for (i = LCDW / 2; i < LCDW - 1; i++)
            {
                if (mt9_two_value[row][i] == 1 && mt9_two_value[row][i + 1] == 0)//从中间往右寻找黑白跳变点
                {
                    ImageDeal[row].RightBorder2 = i;
                    break;
                }
            }
        }
        else if(JumpPoint->type == 'T')//如果是跳变点
            ImageDeal[row].RightBorder2 = ImageDeal[row].RightBorder;
    }
}


void Fine_whitepoint(void)//检测中间白线
{
    uint8 white = 0; // 中间线高度，初始化为 0
	int high;
    for (high = 58; high >= ImageStatus.OFFLine; high--) //从底边往上扫描
    {
        if (mt9_two_value[high][LCDW/2-1] == 1 && mt9_two_value[high][LCDW/2] == 1) //中间点判断为白
            white++;
        else
            break;
    }
    if (white > 55) white = 55;
    if (white < 5) white = 5;
    whitehigh = white; //记录中间线高度
    whitehigh_float = (float)(whitehigh - 40) / (60 - 40) + 0.5; //用于计算动态前瞻
}

/*
*****该函数主要用于元素判断的调用，具有重要作用，请勿随意改动*****
函数名称：float Straight_Judge(uint8 dir, uint8 start, uint8 end)
功能说明：直线判断   1:左边  2:右边
参数说明：dir:方向
          start:起始行
          end:终止行
返回值：方差
example：Straight_Judge(1, 5, 55)
 */
float Straight_Judge(uint8 dir, uint8 start, uint8 end)     //返回值小于1，认为是直线
{
    int i;
    float S = 0, Sum = 0, Err = 0, k = 0;
    switch (dir)
    {
    case 1:k = (float)(ImageDeal[start].LeftBorder2 - ImageDeal[end].LeftBorder2) / (start - end);
        for (i = 0; i < end - start; i++)
        {
            Err = (ImageDeal[start].LeftBorder2 + k * i - ImageDeal[i + start].LeftBorder2) * (ImageDeal[start].LeftBorder2 + k * i - ImageDeal[i + start].LeftBorder2);
            Sum += Err;
        }
        S = Sum / (end - start);
        break;
    case 2:k = (float)(ImageDeal[start].RightBorder2 - ImageDeal[end].RightBorder2) / (start - end);
        for (i = 0; i < end - start; i++)
        {
            Err = (ImageDeal[start].RightBorder2 + k * i - ImageDeal[i + start].RightBorder2) * (ImageDeal[start].RightBorder2 + k * i - ImageDeal[i + start].RightBorder2);
            Sum += Err;
        }
        S = Sum / (end - start);
        break;
    }
    return S;
}

//宽度计算
//一个往左找，一个往右找，主要也是进行元素判断
uint8 left_width, right_width, width_all;
void Middle_width(uint8 high)
{
    int letf = 0, ringt = 0,i;
    width_all = 0 , left_width = 0 , right_width = 0;

    for(i = 0; i < LCDW/2; i++)
    {
        if(mt9_two_value[high][LCDW/2-letf] == 1)
        {
            left_width++;
            letf ++;
        }
        if(mt9_two_value[high][LCDW/2+ringt] == 1)
        {
            right_width++;
            ringt++;
        }
        if(mt9_two_value[high][LCDW/2-letf] == 0 && mt9_two_value[high][LCDW/2+ringt] == 0) //防止标志位
            break;
    }
    width_all = left_width + right_width;
}

/*
 * 斑马线检测函数，检测图像的黑白跳变次数，阈值可调，也要注意判断范围，防止车头过远或车头过近
 */
void Zebra_Detect(uint8 startpoint, uint8 endpoint)
{
   //斑马线识别
   uint8 white_black = 0, black_white = 0, region = 0,hang;
   for(hang = startpoint; hang < endpoint; hang++)
   {
       uint8 garage_count= 0 ,lie;  //黑白跳变的次数
       for(lie = 15; lie < 65; lie++)
       {
           if(mt9_two_value[hang][lie] == 1)//白点
           {
               white_black = 1;
           }
           else//黑点
           {
               white_black = 0;
           }

           if(white_black != black_white)//发生跳变时
           {
               black_white = white_black;
               garage_count++;
           }
           if(garage_count > 8)
           {
               region++;
               break;
           }
       }
       if(region > 2)//在一行识别到斑马线
       {
           if(Element_lock.Running == 1)//通过直线加速后可以忽略一次斑马线
           {
               if(ImageFlag.image_element_zebra_flag == 0)
               {
                   ImageStatus.Road_type = Running;//第一次通过斑马线，通过
                   break;
               }
               else if(ImageFlag.image_element_zebra_flag == 1)
               {
                   ImageStatus.Road_type = Zebracross;//第二次通过斑马线，停车
                   break;
               }
           }
           else
           {
               ImageStatus.Road_type = Zebracross;//停车
               break;
}
       }
   }
}

uint8 SY_width_L = 0;
uint8 SY_width_R = 0;
uint8 SY_width_ALL = 0;
uint8 Left_Num = 0;
void Element_Judgment()//元素判断
{
	left_straight_judge = Straight_Judge(1, 15, 45);
	right_straight_judge = Straight_Judge(2, 15, 45);
	
    SY_width_L = 0; SY_width_R = 0; SY_width_ALL = 0;   //十字/圆环相关信息
    ImageStatus.Left_Line = 0;
    ImageStatus.Right_Line = 0;

    for(Ysite = 55; Ysite > ImageStatus.OFFLine; Ysite--)//记录左右边线丢失次数
    {
        if(ImageDeal[Ysite].IsLeftFind == 'W')
            ImageStatus.Left_Line++;
        if(ImageDeal[Ysite].IsRightFind == 'W')
            ImageStatus.Right_Line++;
    }

    //直线
    if(ImageStatus.Right_Line < 8 && ImageStatus.Left_Line < 8
    && Straight_Judge(1, 5, 55) < 5 && Straight_Judge(2, 5, 55) < 5
    && ImageStatus.OFFLine < 7 && whitehigh > 50
    && ImageStatus.Road_type != Zebracross
    && ImageStatus.Road_type != Running
    && Element_lock.Straight == 1//元素锁
    )
    {
        ImageStatus.Road_type = Normol;//重置元素判断
        ImageFlag.image_element_rings_flag = 0;//重置圆环标志
        ImageFlag.image_element_CarGO_flag = 0;//重置直线加速标志
        ImageFlag.image_element_zebra_flag = 0;//重置斑马线标志
    }

    //斑马线判断
    if(ImageStatus.Road_type != Zebracross
    && ImageStatus.Road_type != Running
    && Element_lock.Zebracross == 1//元素锁
	)//运行中
    {
        Zebra_Detect(35, 45);//判断的起始和终止行
    }

    Middle_width(40);//判断近处宽度
    SY_width_L = left_width;
    SY_width_R = right_width;
    SY_width_ALL = width_all;
    //十字判断
    if(left_width > 30 && right_width > 30 && width_all > 50
    && ImageStatus.Right_Line > 21 && ImageStatus.Left_Line > 21
	//&& Straight_Judge(2, 15, 45) > 38 && Straight_Judge(1, 15, 45) > 38
    && ImageStatus.Road_type != LeftCirque
    && ImageStatus.Road_type != RightCirque
    && ImageStatus.Road_type != Zebracross
    && ImageStatus.Road_type != Cross
    && ImageStatus.Road_type != Running
    && Element_lock.Cross == 1//元素锁
//    && Motor_Runing_Flag == 1//运行中
    )
    {
        ImageStatus.Road_type = Cross;
        ImageFlag.image_element_cross_flag = 1;
    }

	Middle_width(25);//判断近处宽度
	
	//左障碍物判断
	if(ImageStatus.Right_Line < 7 && whitehigh > 50
    && right_width > 12 && right_width < 25 && left_width <= 12 && width_all < 28//赛道宽度判断
    && Straight_Judge(2, 15, 50) < 1 && Straight_Judge(1, 40, 50) < 1//右边都为直线，左边障碍物下边为直线
    && ImageStatus.Road_type != LeftCirque
    && ImageStatus.Road_type != RightCirque
    && ImageStatus.Road_type != Zebracross
    && ImageStatus.Road_type != LeftObstacle
    && ImageStatus.Road_type != RightObstacle
    && ImageStatus.Road_type != Running
    && ImageStatus.Road_type != Ramp
    && Element_lock.LeftObstacle == 1//元素锁
    )
    {
        ImageStatus.Road_type = LeftObstacle;
        ImageFlag.image_element_Obsta_flag = 1;
    }
	
	//右障碍物判断
    if(ImageStatus.Left_Line < 7 && whitehigh > 50
    && left_width > 12 && left_width < 25 && right_width <= 12 && width_all < 28//赛道宽度判断
    && Straight_Judge(1, 15, 50) < 1 && Straight_Judge(2, 40, 50) < 1//左边都为直线，右边障碍物下边为直线
    && ImageStatus.Road_type != LeftCirque
    && ImageStatus.Road_type != RightCirque
    && ImageStatus.Road_type != Zebracross
    && ImageStatus.Road_type != LeftObstacle
    && ImageStatus.Road_type != RightObstacle
    && ImageStatus.Road_type != Running
    && ImageStatus.Road_type != Ramp
    && Element_lock.RightObstacle == 1//元素锁
    )
    {
        ImageStatus.Road_type = RightObstacle;
        ImageFlag.image_element_Obsta_flag = 1;
    }
	
    //左圆环判断
    if(ImageStatus.Left_Line > 14//左边丢失
//	&& ImageStatus.Right_Line < 4
    && ImageStatus.OFFLine < 7
    && whitehigh > 43 && left_width > 35    //近处左边丢失
    && ImageStatus.Road_type != LeftCirque//只判断进入一次圆环
    && ImageStatus.Road_type != RightCirque//只判断进入一次圆环
    && ImageStatus.Road_type != Zebracross
    && ImageStatus.Road_type != Cross
	&& ImageStatus.Road_type != LeftObstacle
    && ImageStatus.Road_type != RightObstacle
    && ImageStatus.Road_type != Running
    && Element_lock.LeftCirque == 1//元素锁
    )
    {
        uint8 flag_Ysite_r = 45;
		left_ring_jump_found = 0;  // 重置跳变检测标志
        for(Ysite = 55; Ysite > 40; Ysite--)    //检查右下角是否有跳变
        {
            if(ImageDeal[Ysite].IsRightFind == 'T' && ImageDeal[Ysite+1].IsRightFind == 'T'
            && ImageDeal[Ysite+2].IsRightFind == 'W')
            {
                flag_Ysite_r = Ysite;
				left_ring_jump_found = 1;  // 设置跳变检测标志
                break;
            }
        }
        // 记录直线度判断结果
        right_straight_judge = Straight_Judge(2, ImageStatus.OFFLine + 3, flag_Ysite_r);
        left_straight_judge = Straight_Judge(1, 5, 50);
        
        if(right_straight_judge < 20 && left_straight_judge > 70)//右边为直线，左边不是直线
		{
            int Ysite;
            left_corner_found = 0;  // 重置拐点检测标志;
			
            for (Ysite = 50; Ysite > 5; Ysite--)
            {
                if(ImageDeal[Ysite - 2].LeftBorder2 < ImageDeal[Ysite].LeftBorder2
                && ImageDeal[Ysite - 4].LeftBorder2 < ImageDeal[Ysite].LeftBorder2
                && ImageDeal[Ysite].LeftBorder2 >= ImageDeal[Ysite + 2].LeftBorder2
                && ImageDeal[Ysite].LeftBorder2 >= ImageDeal[Ysite + 4].LeftBorder2
                    )   //找到左下角的点
                {
                    Ring_Help_Flag = 1;
					left_corner_found = 1;  // 设置拐点检测标志
                    break;
                }
            }
            if(Ring_Help_Flag == 1)
            {
                ImageStatus.Road_type = LeftCirque;
                ImageFlag.image_element_rings_flag = 1;
				ring_detect_status = 1;  // 设置左环岛检测状态
            }
            Ring_Help_Flag = 0;
        }
    }

    //右圆环判断
    if(ImageStatus.Right_Line > 14//右边丢失
    && ImageStatus.OFFLine < 4
    && whitehigh > 49 && right_width > 33
    && ImageStatus.Road_type != LeftCirque//只判断进入一次圆环
    && ImageStatus.Road_type != RightCirque//只判断进入一次圆环
    && ImageStatus.Road_type != Zebracross
    && ImageStatus.Road_type != Cross
    && ImageStatus.Road_type != Running
//    && Motor_Runing_Flag == 1//运行中
    && Element_lock.RightCirque == 1//元素锁
    )
    {
        uint8 flag_Ysite_l = 45;
        right_ring_jump_found = 0;  // 重置跳变检测标志
        
        for(Ysite = 55; Ysite > 40; Ysite--)
        {
            if(ImageDeal[Ysite].IsLeftFind == 'T' && ImageDeal[Ysite+1].IsLeftFind == 'T'
            && ImageDeal[Ysite+2].IsLeftFind == 'W')
            {
                flag_Ysite_l = Ysite;
                right_ring_jump_found = 1;  // 设置跳变检测标志
                break;
            }
        }
        
        // 记录直线度判断结果
        left_straight_judge = Straight_Judge(1, ImageStatus.OFFLine + 3, flag_Ysite_l);
        right_straight_judge = Straight_Judge(2, 5, 50);
        
        if(left_straight_judge < 5 && right_straight_judge > 15)//左边为直线，右边不是直线
        //if(Straight_Judge(1, ImageStatus.OFFLine + 6, flag_Ysite_l) < 4 && Straight_Judge(2, 5, 50) > 5)//左线为直线
        {
            int Ysite;
            right_corner_found = 0;  // 重置拐点检测标志
            
            for (Ysite = 50; Ysite > 10; Ysite--)
            {
                if(ImageDeal[Ysite - 2].RightBorder2 > ImageDeal[Ysite].RightBorder2
                && ImageDeal[Ysite - 4].RightBorder2 > ImageDeal[Ysite].RightBorder2
                && ImageDeal[Ysite].RightBorder2 <= ImageDeal[Ysite + 2].RightBorder2
                && ImageDeal[Ysite].RightBorder2 <= ImageDeal[Ysite + 4].RightBorder2
                   )//找到右下角的点
                {
                    Ring_Help_Flag = 1;
                    right_corner_found = 1;  // 设置拐点检测标志
                    break;
                }
            }
            
            if(Ring_Help_Flag == 1)
            {
                ImageStatus.Road_type = RightCirque;
                ImageFlag.image_element_rings_flag = 1;
                ring_detect_status = 2;  // 设置右环岛检测状态
            }
            Ring_Help_Flag = 0;
        }
    }
    
    // 如果没有检测到环岛，重置状态
    if(ImageStatus.Road_type != LeftCirque && ImageStatus.Road_type != RightCirque)
    {
        ring_detect_status = 0;
    }
}
//出现丢边的时候  重新确定无边行的中线
//这个比较核心，能够辅助处理十字
static void RouteFilter(void)
{
    for (Ysite = 58; Ysite >= (ImageStatus.OFFLine + 5); Ysite--)   //从开始位置到停止位置
    {
        if(ImageDeal[Ysite].IsLeftFind == 'W'
        && ImageDeal[Ysite].IsRightFind == 'W'
        && Ysite <= 45
        && ImageDeal[Ysite - 1].IsLeftFind == 'W'
        && ImageDeal[Ysite - 1].IsRightFind =='W')  //当前行左右都无边，并且行数小于45，滤波
        {
            ytemp = Ysite;
            while (ytemp >= (ImageStatus.OFFLine +5))     // 改改试试，-6效果好一些
            {
                ytemp--;
                if(ImageDeal[ytemp].IsLeftFind == 'T' &&
                   ImageDeal[ytemp].IsRightFind == 'T')  //寻找两边都正常的，找到离本行最近的就不找了
                {
                    int CenterTemp;
                    int LineTemp;
                    center_slope = (float)(ImageDeal[ytemp - 1].Center - ImageDeal[Ysite + 2].Center) / (float)(ytemp - 1 - Ysite - 2);          //计算斜率
                    CenterTemp = ImageDeal[Ysite + 2].Center;
                    LineTemp = Ysite + 2;
                    while (Ysite >= ytemp)
                    {
                        ImageDeal[Ysite].Center =(int)(CenterTemp + center_slope * (float)(Ysite - LineTemp));                                     //按斜率补
                        Ysite--;
                    }
                    break;
                }
            }
        }
        ImageDeal[Ysite].Center = (ImageDeal[Ysite - 1].Center + 2 * ImageDeal[Ysite].Center + ImageDeal[Ysite+1].Center) /4;                                  //加权平均应该会比较平滑，防止出现突变
    }
}


void The_Protect(void)//出赛道保护
{
    if(ImageStatus.OFFLine > 50
    && mt9_two_value[50][LCDW/2] == 0
    && mt9_two_value[50][LCDW/3] == 0
    && mt9_two_value[50][LCDW*2/3] == 0)
    {
        stop_flag = 1;
    }
}


//十字处理，从十字开始到其他元素处理，直接调用函数
//这个函数主要是对斜率进行一些处理，需要通过宽度进行比较
void Car_Cross(void)
{
    /* 局部变量声明，避免在C51编译器中产生堆栈溢出错误 */
    uint8 flag_Xsite_L = 0;
    uint8 flag_Ysite_L = 0;
    float Slope_Rings_L = 0;
    uint8 flag_Xsite_R = 0;
    uint8 flag_Ysite_R = 0;
    float Slope_Rings_R = 0;

    Middle_width(40);//判断近处
    if(ImageFlag.image_element_cross_flag == 1)
    {
        if(width_all <= 65)
        {
            ImageStatus.Road_type = Normol;
            ImageFlag.image_element_cross_flag = 0;
        }
    }

    if(ImageFlag.image_element_cross_flag == 1)
    {
        //找左边线
        for(Ysite = ImageStatus.OFFLine + 5; Ysite < 55; Ysite++)//从近处往远处
        {
            for(Xsite = LCDW / 2; Xsite > 5; Xsite--)
            {
                if(mt9_two_value[Ysite][Xsite - 1] == 0 && mt9_two_value[Ysite][Xsite] == 1)//从0到1跳变
                {
                    flag_Ysite_L = Ysite;
                    flag_Xsite_L = Xsite;
                    Slope_Rings_L = (float)(1 - flag_Xsite_L)/(float)(55 - flag_Ysite_L);
                    break;
                }
            }
            if(flag_Ysite_L != 0)
            {
                break;
            }
        }

        //找右边线
        for(Ysite = ImageStatus.OFFLine + 5; Ysite < 55; Ysite++)//从近处往远处
        {
            for(Xsite = LCDW / 2; Xsite < LCDW - 5; Xsite++)
            {
                if(mt9_two_value[Ysite][Xsite] == 1 && mt9_two_value[Ysite][Xsite + 1] == 0//从1到0跳变
                )
                {
                    flag_Ysite_R = Ysite;
                    flag_Xsite_R = Xsite;
                    Slope_Rings_R = (float)(79 - flag_Xsite_R)/(float)(55 - flag_Ysite_R);
                    break;
                }
            }
            if(flag_Ysite_R != 0)
            {
                break;
            }
        }

        //补线
        if(flag_Ysite_L != 0 && flag_Ysite_R != 0)
        {
            ImageStatus.OFFLine=Ysite+2;
            for(Ysite = 10; Ysite < 55; Ysite++)
            {
                ImageDeal[Ysite].LeftBorder = flag_Xsite_L + Slope_Rings_L*(Ysite - flag_Ysite_L);
                ImageDeal[Ysite].RightBorder = flag_Xsite_R + Slope_Rings_R*(Ysite - flag_Ysite_R);
                ImageDeal[Ysite].Center = (ImageDeal[Ysite].RightBorder + ImageDeal[Ysite].LeftBorder)/2;
                ZY_limit();//左右限制
            }
        }
    }


}

void Obstacle_Avoid(void)//避障
{
    Middle_width(58);//判断近端宽度
    if(ImageStatus.Road_type == LeftObstacle)//左避障
    {
		int Ysite = 0;
        for (Ysite = 59; Ysite > ImageStatus.OFFLine; Ysite--)//将中线转换成左右边线平移
        {
            ImageDeal[Ysite].Center = ImageDeal[Ysite].RightBorder - Half_Road_Wide_B[Ysite];
        }
        if(ImageFlag.image_element_Obsta_flag == 1)
        {
            //Buzzer_ON();
            if(left_width < 30)//宽度小于临界值（需要根据自己图像的实际宽度来更改）
            {
                ImageFlag.image_element_Obsta_flag = 2;
            }
        }
        if(ImageFlag.image_element_Obsta_flag == 2)
        {
            if(left_width > 30)//宽度大于临界值（需要根据自己图像的实际宽度来更改）
            {
                ImageStatus.Road_type = Normol;
                ImageFlag.image_element_Obsta_flag = 0;
                //Buzzer_OFF();
            }
        }
    }

    if(ImageStatus.Road_type == RightObstacle)//右避障
    {
        for (Ysite = 59; Ysite > ImageStatus.OFFLine; Ysite--)//将中线转换成左右边线平移
        {
            ImageDeal[Ysite].Center = ImageDeal[Ysite].LeftBorder + Half_Road_Wide[Ysite];
        }
        if(ImageFlag.image_element_Obsta_flag == 1)
        {
            //Buzzer_ON();
            if(right_width < 30)//宽度小于临界值（需要根据自己图像的实际宽度来更改）
            {
                ImageFlag.image_element_Obsta_flag = 2;
            }
        }
        if(ImageFlag.image_element_Obsta_flag == 2)
        {
            if(right_width > 30)//宽度大于临界值（需要根据自己图像的实际宽度来更改）
            {
                ImageStatus.Road_type = Normol;
                ImageFlag.image_element_Obsta_flag = 0;
                //Buzzer_OFF();
            }
        }
    }

}

//元素处理
void Element_Handle(void)
{
    //图像保护
    //The_Protect();

    //直线加速，第一次通过斑马线
    //if(ImageStatus.Road_type == Running)
    //    Car_GO();

    //斑马线处理
    //if(ImageStatus.Road_type == Zebracross)
    //    Zebra_Running();

	//避障处理
    if (ImageStatus.Road_type == LeftObstacle || ImageStatus.Road_type == RightObstacle)
        Obstacle_Avoid();
	
    //十字处理
    if(ImageStatus.Road_type == Cross)
        Car_Cross();

    //圆环处理
    if (ImageStatus.Road_type == LeftCirque && ImageStatus.Road_type != RightCirque)
        Element_Handle_Left_Rings();//左

    if(ImageStatus.Road_type == RightCirque && ImageStatus.Road_type != LeftCirque)
        Element_Handle_Right_Rings();//右

}

//图像的处理函数
void Image_Solve(void)
{
	
    //Image_Copy();   //复制图像后，对复制的图像进行处理，不对原图直接操作，避免一些错误	
	
    //img_compress();//图像压缩->生成压缩图像		
	
	Image_Copy_Compress_Half();		
	
	//gpio_set_level(IO_P14,1);
	
    //图像数据初始化		时间忽略不计
    Image_Solve_Finish_Flag = 0;
    ImageStatus.OFFLine = 2;    //设置初始值，实际使用中需要根据实际情况调整
    for (Ysite = 59; Ysite >= ImageStatus.OFFLine; Ysite--)
     {
        ImageDeal[Ysite].IsLeftFind = 'F';
        ImageDeal[Ysite].IsRightFind = 'F';
        ImageDeal[Ysite].LeftBorder = 0;
        ImageDeal[Ysite].RightBorder = 79;
    }
	 
	//gpio_set_level(IO_P14,1);	
	
    Binary_Dajin();//用大津法对压缩后的图像进行阈值二值化，白色为1，黑色为0			7.7ms	2.31ms(开07优化)
	
	//gpio_set_level(IO_P14,0);
	//串口
	// 发送二值化数组
    //wireless_uart_send_buffer(mt9v03x_image[0], LCDH * LCDW);

    //线条绘制
    DrawLinesFirst();//绘制底边->先把底边的边界信息找出，为后续线条绘制提供基础信息
    DrawLinesProcess(); //得到所有线条
	
	// 新增：检测圆环
    Detect_yuan();

    Fine_whitepoint();  //找最长白线，用于计算前瞻

    Element_Judgment();//元素识别

    RouteFilter();//路径滤波

    Element_Handle();//元素处理

    Get_Deviation();//获取图像偏差
	
    Image_Solve_Finish_Flag = 1;//表示这一帧图像已经处理完成
}

// 以下为缺失函数，暂时实现为stub函数，待后续完善
// 请将以下函数替换为实际实现

//左右边界限制
void ZY_limit(void)
{
    if(ImageDeal[Ysite].Center < 1)
        ImageDeal[Ysite].Center = 1;
    if(ImageDeal[Ysite].Center > 79)
        ImageDeal[Ysite].Center = 79;

    if(ImageDeal[Ysite].RightBorder < 1)
        ImageDeal[Ysite].RightBorder = 1;
    if(ImageDeal[Ysite].RightBorder > 79)
        ImageDeal[Ysite].RightBorder = 79;

    if(ImageDeal[Ysite].LeftBorder < 1)
        ImageDeal[Ysite].LeftBorder = 1;
    if(ImageDeal[Ysite].LeftBorder > 79)
        ImageDeal[Ysite].LeftBorder = 79;
}


/*
函数名称：void Element_Handle_Left_Rings()
功能说明：左圆环处理
参数说明：无
返回值：无
example：Element_Handle_Left_Rings()
 */
void Element_Handle_Left_Rings(void)
{
    /***************************************判断**************************************/
    int num = 0;//左边丢失数
    int num1 = 0;//右边丢失数
	int Ysite;
    for (Ysite = 55; Ysite >= 20; Ysite--)//计算丢失数
    {
        if(ImageDeal[Ysite].IsLeftFind == 'W')
            num++;
        if(ImageDeal[Ysite+3].IsLeftFind == 'W' && ImageDeal[Ysite+2].IsLeftFind == 'W'
        && ImageDeal[Ysite+1].IsLeftFind == 'W' && ImageDeal[Ysite].IsLeftFind == 'T')  //防止底部出现连续丢失，没有线的就结束
            break;
    }

    for (Ysite = 55; Ysite > 35; Ysite--)//计算丢失数
    {
        if(ImageDeal[Ysite].IsRightFind == 'W')
            num1++;
        if(ImageDeal[Ysite+3].IsRightFind == 'W' && ImageDeal[Ysite+2].IsRightFind == 'W'
        && ImageDeal[Ysite+1].IsRightFind == 'W' && ImageDeal[Ysite].IsRightFind == 'T')
            break;
        if(ImageDeal[54].IsRightFind == 'T')
            break;
    }

    Middle_width(40);//判断近处宽度
    //准备进入
    if (ImageFlag.image_element_rings_flag == 1 && num >= 25)
    {
		Buzzer_ON();
        ImageFlag.image_element_rings_flag = 2;
    }

    //进入圆环
    if (ImageFlag.image_element_rings_flag == 2 && num < 24)
    {
        ImageFlag.image_element_rings_flag = 3;
    }

    //转弯
    if(ImageFlag.image_element_rings_flag == 3 && ImageStatus.Right_Line > 25 && right_width > 35)
    {
		Buzzer_OFF();
        ImageFlag.image_element_rings_flag = 4;
    }

    //离开圆环
    if(ImageFlag.image_element_rings_flag == 4 && ImageStatus.Right_Line < 5)
    {
        ImageFlag.image_element_rings_flag = 5;
    }

    //转弯
    if (ImageFlag.image_element_rings_flag == 5)
    {
        Point_Ysite = 0;
        Point_Xsite = 0;
        for (Ysite = 45; Ysite > ImageStatus.OFFLine + 3; Ysite--)//转弯判断
        {
            //右拐点
            if (ImageDeal[Ysite].RightBorder2 < ImageDeal[Ysite + 2].RightBorder2
             && ImageDeal[Ysite].RightBorder2 < ImageDeal[Ysite - 2].RightBorder2
             && ImageDeal[Ysite].RightBorder2 < ImageDeal[Ysite + 1].RightBorder2
             && ImageDeal[Ysite].RightBorder2 < ImageDeal[Ysite - 1].RightBorder2
             && ImageDeal[Ysite].IsRightFind == 'T'
                )
            {
                Point_Xsite = ImageDeal[Ysite].RightBorder;
                Point_Ysite = Ysite;
                break;
            }
        }

        if (Point_Ysite > 22 && ImageStatus.Right_Line > 13)
        {
            ImageFlag.image_element_rings_flag = 6;
        }
        else if(right_width > 35 && left_width > 35)
        {
            ImageFlag.image_element_rings_flag = 6;
        }
    }

    //出环判断
    if (ImageFlag.image_element_rings_flag == 6)
    {
        //if (whitehigh > 47)
		if(right_width >= 43 && whitehigh > 45 && Straight_Judge(2, ImageStatus.OFFLine+15, 40) < 30)    //左边为直线且截止行（前瞻值）很小
//        if(Straight_Judge(2, ImageStatus.OFFLine+15, 45) < 1 &&
//        ImageStatus.Right_Line < 8 && ImageStatus.OFFLine < 15 && right_width <= 35
//           )    //右边为直线且截止行，前瞻值较小
        {
            ImageFlag.image_element_rings_flag = 7;
        }
    }


    if (ImageFlag.image_element_rings_flag == 7)
    {
        Middle_width(35);//判断结束
        if(width_all <= 70 && right_width <= 30 && ImageStatus.OFFLine < 10)
        {
            ImageFlag.image_element_rings_flag = 8;
        }
    }

    //左圆环结束
    if (ImageFlag.image_element_rings_flag == 8)
    {
        int num = 0;
            for (Ysite = 58; Ysite > 10; Ysite--)
        {
            if(ImageDeal[Ysite].IsLeftFind == 'W' )
                num++;
            if(ImageDeal[Ysite+3].IsLeftFind == 'W' && ImageDeal[Ysite+2].IsLeftFind == 'W'
            && ImageDeal[Ysite+1].IsLeftFind == 'W' && ImageDeal[Ysite].IsLeftFind == 'T')
                break;
        }
        if(num < 20)
        {
            ImageStatus.Road_type = 0;   //恢复正常道路类型0
            ImageFlag.image_element_rings_flag = 0;
        }
    }


    /***************************************处理**************************************/
    //准备阶段 中心规划
    if(ImageFlag.image_element_rings_flag == 1 || ImageFlag.image_element_rings_flag == 2)
    {
            for (Ysite = 55; Ysite > ImageStatus.OFFLine; Ysite--)
        {
            ImageDeal[Ysite].Center = ImageDeal[Ysite].RightBorder - Half_Road_Wide[Ysite]*1.2;
        }
    }

    //入环 补线
    if(ImageFlag.image_element_rings_flag == 3 || ImageFlag.image_element_rings_flag == 4)
    {
        uint8 flag_Xsite_1 = 0;
        uint8 flag_Ysite_1 = 0;
        float Slope_Rings = 0;  //斜率
        for(Ysite = 55; Ysite>ImageStatus.OFFLine; Ysite--)//向下扫描
        {
            for(Xsite = ImageDeal[Ysite].LeftBorder + 1;Xsite < ImageDeal[Ysite].RightBorder - 1; Xsite++)  //从左边界加一到右边界减一找黑白跳变点，找到距离环最近的那个拐点（跳点）
            {
                if(mt9_two_value[Ysite][Xsite] == 1 && mt9_two_value[Ysite][Xsite + 1] == 0)//1白<-  ->黑0
                {
                   flag_Ysite_1 = Ysite;
                   flag_Xsite_1 = Xsite;
                   Slope_Rings = (float)(79 - flag_Xsite_1)/(float)(55 - flag_Ysite_1);
                   break;
                }
            }
            if(flag_Ysite_1 != 0)
            {
                break;
            }
        }
        if(flag_Ysite_1 == 0)
        {
            for(Ysite = ImageStatus.OFFLine + 1; Ysite < 55; Ysite++)
            {
                if(ImageDeal[Ysite].IsLeftFind=='T' &&
                   ImageDeal[Ysite+1].IsLeftFind=='T' &&
                   ImageDeal[Ysite+2].IsLeftFind=='W' &&
                   abs(ImageDeal[Ysite].LeftBorder - ImageDeal[Ysite+2].LeftBorder) > 10)
                {
                    flag_Ysite_1 = Ysite;
                    flag_Xsite_1 = (uint8)ImageDeal[flag_Ysite_1].LeftBorder;
                    ImageStatus.OFFLine = Ysite;
                    Slope_Rings = (float)(79 - flag_Xsite_1)/(float)(55 - flag_Ysite_1);
                    break;
                }
            }
        }
        //补线
        if(flag_Ysite_1 != 0)
        {
            for(Ysite = flag_Ysite_1; Ysite < 55; Ysite++)
            {
                ImageDeal[Ysite].RightBorder = flag_Xsite_1 + Slope_Rings*(Ysite - flag_Ysite_1);
                ImageDeal[Ysite].Center = (ImageDeal[Ysite].RightBorder + ImageDeal[Ysite].LeftBorder)/2;
                ZY_limit();//左右边界限制
            }
            ImageDeal[flag_Ysite_1].RightBorder = flag_Xsite_1;
            for(Ysite = flag_Ysite_1 - 1; Ysite > 10; Ysite--) //A点上方向上扫描
            {
                for(Xsite = ImageDeal[Ysite+1].RightBorder - 10; Xsite < ImageDeal[Ysite+1].RightBorder + 2; Xsite++)
                {
                    if(mt9_two_value[Ysite][Xsite]==1 && mt9_two_value[Ysite][Xsite+1]==0)
                    {
                        ImageDeal[Ysite].RightBorder = Xsite;
                        ImageDeal[Ysite].Center = (ImageDeal[Ysite].RightBorder + ImageDeal[Ysite].LeftBorder)/2;
                        ZY_limit();//左右边界限制
                        ImageDeal[Ysite].Wide = ImageDeal[Ysite].RightBorder - ImageDeal[Ysite].LeftBorder;
                        break;
                    }
                }

                if(ImageDeal[Ysite].Wide > 8 && ImageDeal[Ysite].RightBorder < ImageDeal[Ysite+2].RightBorder)
                {
                    continue;
                }
                else
                {
                    ImageStatus.OFFLine = Ysite+2;
                    break;
                }
            }
        }
    }
    //转弯 小环处理 左环处理
    if (ImageFlag.image_element_rings_flag == 5)
    { }

    //左圆环处理 补线
    if (ImageFlag.image_element_rings_flag == 6)    //左圆环
    {
        Repair_Point_Xsite = ImageDeal[ImageStatus.OFFLine+1].LeftBorder;
        Repair_Point_Ysite = ImageStatus.OFFLine+1;
        for (Ysite = 40; Ysite > 5; Ysite--)
        {
            if (mt9_two_value[Ysite][26] == 1 && mt9_two_value[Ysite-1][26] == 0)//28
            {
                Repair_Point_Xsite = 26;
                Repair_Point_Ysite = Ysite - 1;
                ImageStatus.OFFLine = Ysite + 1;  //防止向下重新规划
                break;
            }
        }
//        for (Ysite = 57; Ysite > Repair_Point_Ysite - 3; Ysite--)         //补线
//        {
//            ImageDeal[Ysite].RightBorder = (ImageDeal[58].RightBorder - Repair_Point_Xsite) * (Ysite - 58) / (58 - Repair_Point_Ysite)  + ImageDeal[58].RightBorder;
//            ImageDeal[Ysite].Center = (ImageDeal[Ysite].RightBorder + ImageDeal[Ysite].LeftBorder) / 2;
//
//            ZY_limit();//左右边界限制
//        }
        for (Ysite = 57; Ysite >= Repair_Point_Ysite-1; Ysite--)         //补线
        {
            ImageDeal[Ysite].RightBorder = (ImageDeal[58].RightBorder - Repair_Point_Xsite) * (Ysite - 58) / (58 - Repair_Point_Ysite)  + ImageDeal[58].RightBorder;
            //ImageDeal[Ysite].Center = (ImageDeal[Ysite].RightBorder + ImageDeal[Ysite].LeftBorder) / 2;
			ImageDeal[Ysite].Center = ImageDeal[Ysite].LeftBorder + Half_Road_Wide[Ysite] * 0.5;
			
            ZY_limit();//左右边界限制
        }
    }

    //已出环 中心规划
//    if (ImageFlag.image_element_rings_flag == 7)
    if (ImageFlag.image_element_rings_flag == 7  || ImageFlag.image_element_rings_flag == 8)
    {
        for (Ysite = 55; Ysite > ImageStatus.OFFLine; Ysite--)
        {
            ImageDeal[Ysite].Center = ImageDeal[Ysite].RightBorder - Half_Road_Wide[Ysite] * 1.3;
        }
    }
}

void Element_Handle_Right_Rings(void)
{
    /****************判断*****************/
    int num =0 ;//右边断线数
    int num1 = 0;//左边断线数
    for (Ysite = 55; Ysite >=20; Ysite--)
    {
        if(ImageDeal[Ysite].IsRightFind == 'W')
        {
            num++;
        }
        if(ImageDeal[Ysite+3].IsRightFind == 'W' && ImageDeal[Ysite+2].IsRightFind == 'W'
        && ImageDeal[Ysite+1].IsRightFind == 'W' && ImageDeal[Ysite].IsRightFind == 'T' )
            break;
    }
    for (Ysite = 55; Ysite >35; Ysite--)
    {
        if(ImageDeal[Ysite].IsLeftFind == 'W')
            num1++;
        if(ImageDeal[Ysite+3].IsLeftFind == 'W' && ImageDeal[Ysite+2].IsLeftFind == 'W'
        && ImageDeal[Ysite+1].IsLeftFind == 'W' && ImageDeal[Ysite].IsLeftFind == 'T' )
            break;
        if(ImageDeal[54].IsLeftFind == 'T')
            break;
    }

    Middle_width(40);//判断结束
    //准备阶段
    if (ImageFlag.image_element_rings_flag == 1 && num >= 25)
    {
		Buzzer_ON();
        ImageFlag.image_element_rings_flag = 2;
    }

    //进入圆环
    if (ImageFlag.image_element_rings_flag == 2 && num < 22)
    {
        ImageFlag.image_element_rings_flag = 3;
    }
    //入环
    if(ImageFlag.image_element_rings_flag == 3 && ImageStatus.Left_Line > 25 && left_width > 35)
    {
		Buzzer_OFF();
        ImageFlag.image_element_rings_flag = 4;
    }
    //右圆环
    if(ImageFlag.image_element_rings_flag == 4 && ImageStatus.Left_Line < 5)
    {
        ImageFlag.image_element_rings_flag = 5;
    }
    //转弯
    if (ImageFlag.image_element_rings_flag == 5)
    {
        Point_Xsite = 0;
        Point_Ysite = 0;
        for (Ysite = 45; Ysite > ImageStatus.OFFLine+3; Ysite--)
        {
            if (ImageDeal[Ysite].LeftBorder2 > ImageDeal[Ysite + 2].LeftBorder2
             && ImageDeal[Ysite].LeftBorder2 > ImageDeal[Ysite - 2].LeftBorder2
             && ImageDeal[Ysite].LeftBorder2 > ImageDeal[Ysite + 1].LeftBorder2
             && ImageDeal[Ysite].LeftBorder2 > ImageDeal[Ysite - 1].LeftBorder2
             && ImageDeal[Ysite].IsLeftFind == 'T'
             )

            {
                Point_Xsite = ImageDeal[Ysite].LeftBorder;
                Point_Ysite = Ysite;
                break;
            }
        }
        if (Point_Ysite > 22 && ImageStatus.Left_Line > 13)
        {
            ImageFlag.image_element_rings_flag = 6;
        }
        else if(right_width > 35 && left_width > 35)
        {
            ImageFlag.image_element_rings_flag = 6;
        }
    }

    //出环判断
    if (ImageFlag.image_element_rings_flag == 6)
    {
		 //if(left_width >= 43 && whitehigh > 46)    //左边为直线且截止行（前瞻值）很小
		 if(left_width >= 43 && whitehigh > 49 && Straight_Judge(1, ImageStatus.OFFLine+15, 42) < 3)    //左边为直线且截止行（前瞻值）很小
			//if(whitehigh > 46)    //白列高度大于52)
//         if(Straight_Judge(1, ImageStatus.OFFLine+15, 45) < 1 &&
//         ImageStatus.Left_Line < 8 && ImageStatus.OFFLine < 15 && left_width <= 35
//         )    //左边为直线且截止行，前瞻值较小
         {
			 //Buzzer_ON();
             ImageFlag.image_element_rings_flag = 7;
         }
    }

    if (ImageFlag.image_element_rings_flag == 7)
    {
        Middle_width(35);//判断结束
        if(width_all <= 50 && right_width <= 30 && ImageStatus.OFFLine < 10)
        {
			//Buzzer_OFF();
            ImageFlag.image_element_rings_flag = 8;
        }
    }

    //右圆环结束
    if(ImageFlag.image_element_rings_flag == 8)
    {
        int num = 0;
        for (Ysite = 58; Ysite > 10; Ysite--)
        {
            if(ImageDeal[Ysite].IsRightFind == 'W' )
            {
                num++;
            }
            if(ImageDeal[Ysite+3].IsRightFind == 'W' && ImageDeal[Ysite+2].IsRightFind == 'W'
                && ImageDeal[Ysite+1].IsRightFind == 'W' && ImageDeal[Ysite].IsRightFind == 'T')
                break;
        }
        if(num < 5)
        {
            ImageStatus.Road_type = 0;   //恢复正常道路类型0
            ImageFlag.image_element_rings_flag = 0;
        }
    }
    /***************************************处理**************************************/
     //准备阶段 中心规划
    if (ImageFlag.image_element_rings_flag == 1 || ImageFlag.image_element_rings_flag == 2)
    {
        for (Ysite = 55; Ysite > ImageStatus.OFFLine; Ysite--)
        {
            ImageDeal[Ysite].Center = ImageDeal[Ysite].LeftBorder + Half_Road_Wide[Ysite]*1.2;
        }
    }

    //入环 补线
    if (ImageFlag.image_element_rings_flag == 3 || ImageFlag.image_element_rings_flag == 4 )
    {
        uint8 flag_Xsite_1 = 0;
        uint8 flag_Ysite_1 = 0;
        float Slope_Right_Rings = 0;
        for(Ysite = 55; Ysite > ImageStatus.OFFLine; Ysite--)//向上扫描
        {
            for(Xsite = ImageDeal[Ysite].RightBorder - 1; Xsite > ImageDeal[Ysite].LeftBorder + 1; Xsite--)
            {
                if(mt9_two_value[Ysite][Xsite] == 0 && mt9_two_value[Ysite][Xsite + 1] == 1)//0黑<-  ->白1
                {
                    flag_Ysite_1 = Ysite;
                    flag_Xsite_1 = Xsite;
                    Slope_Right_Rings=(float)(1-flag_Xsite_1)/(float)(55-flag_Ysite_1);
                    break;
                }
            }
            if(flag_Ysite_1 != 0)
            {
              break;
            }
        }
        if(flag_Ysite_1 == 0)
        {
            for(Ysite = ImageStatus.OFFLine + 1; Ysite < 55; Ysite++)
            {
                 if(ImageDeal[Ysite].IsRightFind=='T'
                 && ImageDeal[Ysite+1].IsRightFind=='T'
                 && ImageDeal[Ysite+2].IsRightFind=='W'
                 && abs(ImageDeal[Ysite+2].RightBorder - ImageDeal[Ysite].RightBorder) > 10)
                 {
                     flag_Ysite_1 = Ysite;
                     flag_Xsite_1 = (uint8)ImageDeal[flag_Ysite_1].RightBorder;
                     ImageStatus.OFFLine = Ysite;
                     Slope_Right_Rings=(float)(1-flag_Xsite_1)/(float)(55-flag_Ysite_1);
                     break;
                 }
            }
        }
        //补线
        if(flag_Ysite_1!=0)
        {
            for(Ysite = flag_Ysite_1; Ysite < 55; Ysite++)
            {
                ImageDeal[Ysite].LeftBorder = flag_Xsite_1 + Slope_Right_Rings*(Ysite - flag_Ysite_1);
                ImageDeal[Ysite].Center = (ImageDeal[Ysite].LeftBorder + ImageDeal[Ysite].RightBorder)/2;
                ZY_limit();//左右边界限制
            }
            ImageDeal[flag_Ysite_1].LeftBorder = flag_Xsite_1;

            for(Ysite = flag_Ysite_1 - 1; Ysite > 10; Ysite--) //A点上方向上扫描
            {
                for(Xsite = ImageDeal[Ysite+1].LeftBorder + 8; Xsite > ImageDeal[Ysite+1].LeftBorder - 4; Xsite--)
                {
                    if(mt9_two_value[Ysite][Xsite]==1 && mt9_two_value[Ysite][Xsite-1]==0)
                    {
                         ImageDeal[Ysite].LeftBorder=Xsite;
                         ImageDeal[Ysite].Wide=ImageDeal[Ysite].RightBorder-ImageDeal[Ysite].LeftBorder;
                         ImageDeal[Ysite].Center=(ImageDeal[Ysite].LeftBorder+ImageDeal[Ysite].RightBorder)/2;
                         ZY_limit();//左右边界限制
                         break;
                    }
                }
                if(ImageDeal[Ysite].Wide > 8 && ImageDeal[Ysite].LeftBorder > ImageDeal[Ysite+2].LeftBorder)
                {
                    continue;
                }
                else
                {
                    ImageStatus.OFFLine=Ysite+2;
                    break;
                }
            }
        }
    }
    //转弯处理
    if (ImageFlag.image_element_rings_flag == 5)
    { }

    //圆环处理 补线
    if (ImageFlag.image_element_rings_flag == 6)  //右圆环
    {
        Repair_Point_Xsite = ImageDeal[ImageStatus.OFFLine+1].RightBorder;
        Repair_Point_Ysite = ImageStatus.OFFLine+1;
        for (Ysite = 40; Ysite > 5; Ysite--)
        {
            if (mt9_two_value[Ysite][53] == 1 && mt9_two_value[Ysite-1][53] == 0)
            {
                Repair_Point_Xsite = 53;
                Repair_Point_Ysite = Ysite - 1;
                ImageStatus.OFFLine = Ysite + 1;  //防止向下重新规划
                break;
            }
        }
        for (Ysite = 57; Ysite > Repair_Point_Ysite - 3; Ysite--)         //补线
        {
            ImageDeal[Ysite].LeftBorder = (ImageDeal[58].LeftBorder - Repair_Point_Xsite) * (Ysite - 58) / (58 - Repair_Point_Ysite)  + ImageDeal[58].LeftBorder;
            ImageDeal[Ysite].Center = (ImageDeal[Ysite].RightBorder + ImageDeal[Ysite].LeftBorder + 3) / 2;
			//ImageDeal[Ysite].Center = ImageDeal[Ysite].RightBorder - Half_Road_Wide[Ysite];
            ZY_limit();//左右边界限制
        }
//        for (int Ysite = 57; Ysite >= Repair_Point_Ysite - 1; Ysite--)         //补线
//        {
//             ImageDeal[Ysite].LeftBorder = (ImageDeal[58].LeftBorder - Repair_Point_Xsite) * (Ysite - 58) / (58 - Repair_Point_Ysite)  + ImageDeal[58].LeftBorder;
//             ImageDeal[Ysite].Center = (ImageDeal[Ysite].RightBorder + ImageDeal[Ysite].LeftBorder) / 2;
//             ZY_limit();//左右边界限制
//        }
    }
    //已出环 中心规划
    if (ImageFlag.image_element_rings_flag == 7)
    if (ImageFlag.image_element_rings_flag == 7  || ImageFlag.image_element_rings_flag == 8)
    {
        for (Ysite = 55; Ysite > ImageStatus.OFFLine; Ysite--)
        {
            ImageDeal[Ysite].Center = ImageDeal[Ysite].LeftBorder + Half_Road_Wide[Ysite];
        }
    }
}


int TowPoint = 0;
void Get_Deviation()
{
    float DetTemp = 0;
    float WhiteGain = 0;//通过最长白线判断前瞻
    float UnitAll = 0;
    TowPoint = 0;
//    int YHPoint = 0;

//    int High = 55 - whitehigh;

    /* 计算前瞻 */
//    WhiteGain = (whitehigh - 40) * 0.5 + 0.5;//根据最长白列调整前瞻的因子
    WhiteGain = 9 * whitehigh_float;    //whitehigh_float = (float)(whitehigh - 40)/(55 - 5)
    if (WhiteGain >= Gain_High)
       WhiteGain = Gain_High * 1.0;
    else if (WhiteGain <= Gain_Low)
       WhiteGain = Gain_Low * 1.0;

//    /* 长白列前瞻 */
//    WhiteGain = (whitehigh - 40) * 0.65 + 1.25;//根据最长白线来调整前瞻权重
//    if (WhiteGain >= 10)
//        WhiteGain = 10;
//    else if (WhiteGain <= -1)
//        WhiteGain = -1;

    //元素固定前瞻
    if (ImageStatus.Road_type == RightCirque ||ImageStatus.Road_type == LeftCirque)
        TowPoint = 29;  //圆环前瞻
//    else if(ImageStatus.Road_type == Cross)
//        TowPoint = 25;  //十字前瞻
    else
        TowPoint = ImageStatus.TowPoint - WhiteGain;  //白线越长前瞻越大

    //避免前瞻取到截止行，取截止行以上的行作为偏差行
    if (TowPoint < ImageStatus.OFFLine)
        TowPoint = ImageStatus.OFFLine + 1;

    if (TowPoint >= 49)//限制
        TowPoint = 49;


    if ((TowPoint - 5) >= ImageStatus.OFFLine)  //前瞻取设定前瞻还是可视距离  需要分情况讨论
    {
        for (Ysite = (TowPoint - 5); Ysite < TowPoint; Ysite++)
        {
            DetTemp = DetTemp + Weighting[TowPoint - Ysite - 1] * (ImageDeal[Ysite].Center);
            UnitAll = UnitAll + Weighting[TowPoint - Ysite - 1];
        }
        for (Ysite = (TowPoint + 5); Ysite > TowPoint; Ysite--)
        {
            DetTemp += Weighting[-TowPoint + Ysite - 1] * (ImageDeal[Ysite].Center);
            UnitAll += Weighting[-TowPoint + Ysite - 1];
        }
        DetTemp = (ImageDeal[TowPoint].Center + DetTemp) / (UnitAll + 1);

    }
    else if (TowPoint > ImageStatus.OFFLine)
    {
        for (Ysite = ImageStatus.OFFLine; Ysite < TowPoint; Ysite++)
        {
            DetTemp += Weighting[TowPoint - Ysite - 1] * (ImageDeal[Ysite].Center);
            UnitAll += Weighting[TowPoint - Ysite - 1];
        }
        for (Ysite = (TowPoint + TowPoint - ImageStatus.OFFLine); Ysite > TowPoint; Ysite--)
        {
            DetTemp += Weighting[-TowPoint + Ysite - 1] * (ImageDeal[Ysite].Center);
            UnitAll += Weighting[-TowPoint + Ysite - 1];
        }
        DetTemp = (ImageDeal[Ysite].Center + DetTemp) / (UnitAll + 1);
    }
    else if (ImageStatus.OFFLine < 49)
    {
        for (Ysite = (ImageStatus.OFFLine + 3); Ysite > ImageStatus.OFFLine; Ysite--)
        {
            DetTemp += Weighting[-TowPoint + Ysite - 1] * (ImageDeal[Ysite].Center);
            UnitAll += Weighting[-TowPoint + Ysite - 1];
        }
        DetTemp = (ImageDeal[ImageStatus.OFFLine].Center + DetTemp) / (UnitAll + 1);
    }
    else
        DetTemp =(float)ImageStatus.Det_True;   //如果出现OFFLine>50的情况，就使用上一次的偏差值

    ImageStatus.Det_True = DetTemp; //临时的计算结果平滑图像偏差

	//------------------------加入圆转向---------------
	// 圆检测辅助转向：当检测到圆时，将圆检测误差叠加到总的中线误差中
    if(yuan_detected == 1)
    {
        // 计算圆检测误差：图像中心减去圆心横坐标
        // 如果圆心在图像中心左侧，误差为负，车头需要向左转
        // 如果圆心在图像中心右侧，误差为正，车头需要向右转
        float yuan_error = (float)(ImageSensorMid - yuan_center_x);
        
        // 对圆检测误差进行缩放和限制，避免过大影响
        float yuan_gain = 0.3f;  // 圆检测增益系数，可调节
        yuan_error = yuan_error * yuan_gain;
        
        // 限制圆检测误差的最大影响范围
        if(yuan_error > 10.0f) yuan_error = 10.0f;
        if(yuan_error < -10.0f) yuan_error = -10.0f;
        
        // 将圆检测误差叠加到总的中线误差中
        ImageStatus.Det_True += yuan_error;
    }
	//---------------------------------------
	
    ImageStatus.TowPoint_True = TowPoint;   //临时的前瞻

}


/** 
 * @brief 检测赛道中间的圆环（非环岛） 
 * 遍历区域：行20~59，每行从左边界+3到右边界-3 
 * 从下往上、从左往右扫描，先找水平方向由白变黑的点(x1,y1)， 
 * 再在该列从y1+3开始向上找垂直方向由白变黑的点(x1,y2)， 
 * 计算中心点(yuan_center_x,yuan_center_y) = (x1, (y1+y2)/2) 
 * 如果没有检测到，则所有输出变量清零。 
 */ 
void Detect_yuan(void) 
{ 
    uint8 x1 = 0, y1 = 0; 
    uint8 y2 = 0; 
    uint8 found_h = 0;      // 水平跳变是否找到 
    uint8 found_v = 0;      // 垂直跳变是否找到 
    int row, col; 
    int left, right;
    int startRow;
    
    // 默认清零，确保无残留 
    yuan_detected = 0; 
    yuan_center_x = 0; 
    yuan_center_y = 0; 
 
    // 第一次扫描：寻找水平方向由白变黑的点 
    for (row = 59; row >= 20; row--) 
    { 
        // 获取当前行的左右边界 
        left = ImageDeal[row].LeftBorder; 
        right = ImageDeal[row].RightBorder; 
 
        // 边界有效性检查，扫描范围至少要有5个像素宽度 
        if (left + 3 >= right - 3) 
            continue; 
 
        for (col = left + 3; col <= right - 3; col++) 
        { 
            // 检测水平方向由白变黑：检测圆的底点
            if (mt9_two_value[row][col] == 0 && mt9_two_value[row][col - 1] == 1) 
            { 
                x1 = col; 
                y1 = row; 
                found_h = 1; 
                break; 
            } 
        } 
        if (found_h) 
            break; 
    } 
 
    // 未找到水平跳变点，直接返回（此时所有变量已为0） 
    if (!found_h) 
        return; 
 
    // 第二次扫描：在固定列x1上，从y1+3向上寻找垂直方向由白变黑 
    startRow = y1 + 8; 
    if (startRow > 59) 
        startRow = 59; 
    // 向上扫描，从startRow递减到21（保证row-1>=20） 
    for (row = startRow; row >= 21; row--) 
    { 
        // 检测垂直方向由白变黑：当前行为黑，下一行（下方）为白 
        if (mt9_two_value[row][x1] == 0 && mt9_two_value[row - 1][x1] == 1) 
        { 
            y2 = row; 
            found_v = 1; 
            break; 
        } 
    } 
 
    // 如果未找到垂直跳变点，直接返回（所有变量保持为0） 
    if (!found_v) 
        return; 
 
    // 检测成功，更新输出变量 
    yuan_detected = 1; 
    yuan_center_x = x1; 
    yuan_center_y = (y1 + y2) / 2; 
 
    // 可选：这里可以添加调试输出或控制逻辑 
}