#include "zf_common_headfile.h"

/*************************************************************************
 *  函数名称：uint8 GetOSTU (uint8 *OSTUImage, uint16 width, uint16 height)
 *  功能说明：大津法求阈值大小（C89兼容版，隔2行2列采样，指针优化，整数运算）
 *  参数说明：OSTUImage ：图像数据指针
 *            width     ：图像宽度
 *            height    ：图像高度
 *  函数返回：计算得到的最佳阈值
 *  修改时间：2025年3月4日
 *  备    注：所有变量在函数开头声明，使用指针遍历图像，步长3，缩放因子100
 *************************************************************************/
uint8 GetOSTU(uint8 *OSTUImage, uint16 width, uint16 height)
{
    /* 所有变量声明必须在函数开头（C89标准） */
    uint16 X, Y;
    uint32 Amount = 0;
    uint32 PixelBack = 0;
    uint32 PixelIntegralBack = 0;
    uint32 PixelIntegral = 0;
    int32 PixelIntegralFore = 0;
    int32 PixelFore = 0;

    uint32 OmegaBack_100 = 0;
    uint32 OmegaFore_100 = 0;
    uint32 MicroBack_100 = 0;
    uint32 MicroFore_100 = 0;
    uint32 SigmaB = 0;
    uint8 MinValue = 0, MaxValue = 0;
    uint8 Threshold = 0;
    int HistoGram[256];

    int32 diff_100 = 0;
    uint32 temp1 = 0, temp2 = 0;
    uint32 Sigma_100 = 0;

    /* 新增指针变量，必须在这里声明 */
    uint8 *pRow;
    uint8 *pCol;

    /* 初始化直方图 */
    for (X = 0; X < 256; X++)
    {
        HistoGram[X] = 0;
    }

    /* 指针优化：隔2行2列采样统计灰度直方图（步长3） */
    pRow = OSTUImage;                 // 指向当前行起始
    for (Y = 0; Y < height; Y += 3)   // 每隔2行取一行
    {
        pCol = pRow;                   // 指向当前行第一个采样点
        for (X = 0; X < width; X += 3) // 每隔2列取一列
        {
            HistoGram[*pCol]++;         // 统计灰度值
            pCol += 3;                   // 跳过2列
        }
        pRow += 3 * width;               // 跳过2行（共3行宽度）
    }

    /* 找最小灰度值（跳过直方图为0的灰度级） */
    MinValue = 0;
    while (MinValue < 256)
    {
        if (HistoGram[MinValue] != 0)
            break;
        MinValue++;
    }

    /* 找最大灰度值（跳过直方图为0的灰度级） */
    MaxValue = 255;
    while (MaxValue > MinValue)
    {
        if (HistoGram[MaxValue] != 0)
            break;
        MaxValue--;
    }

    /* 边界情况处理 */
    if (MaxValue == MinValue)
        return MaxValue;
    if (MinValue + 1 == MaxValue)
        return MinValue;

    /* 计算总像素数（采样后的） */
    Amount = 0;
    for (Y = MinValue; Y <= MaxValue; Y++)
    {
        Amount += HistoGram[Y];
    }

    /* 计算整体灰度值总和（采样后的） */
    PixelIntegral = 0;
    for (Y = MinValue; Y <= MaxValue; Y++)
    {
        PixelIntegral += ((uint32)HistoGram[Y] * (uint32)Y);
    }

    /* 遍历找最大类间方差（使用整数运算，缩放因子100） */
    SigmaB = 0;
    PixelBack = 0;
    PixelIntegralBack = 0;

    for (Y = MinValue; Y < MaxValue; Y++)
    {
        PixelBack += HistoGram[Y];
        PixelFore = Amount - PixelBack;

        if (PixelBack == 0 || PixelFore == 0)
            continue;

        PixelIntegralBack += ((uint32)HistoGram[Y] * (uint32)Y);
        PixelIntegralFore = PixelIntegral - PixelIntegralBack;

        OmegaBack_100 = (PixelBack * 100) / Amount;
        OmegaFore_100 = (PixelFore * 100) / Amount;

        MicroBack_100 = (PixelIntegralBack * 100) / PixelBack;
        MicroFore_100 = (PixelIntegralFore * 100) / PixelFore;

        if (MicroBack_100 > MicroFore_100)
            diff_100 = MicroBack_100 - MicroFore_100;
        else
            diff_100 = MicroFore_100 - MicroBack_100;

        temp1 = OmegaBack_100 * OmegaFore_100;          // ≤ 10000
        temp2 = diff_100 * diff_100;                    // 安全范围内
        Sigma_100 = (temp1 / 100) * (temp2 / 100);      // 结果 ≤ 6.5e8，32位安全

        if (Sigma_100 > SigmaB)
        {
            SigmaB = Sigma_100;
            Threshold = (uint8)Y;
        }
    }

    return Threshold;
}