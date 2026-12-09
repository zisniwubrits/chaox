#include "track.h"

int8_t Track_Error = 0;
uint8_t Lost_Flag = 0;

static uint8_t L_History = 0xFF;
static uint8_t M_History = 0xFF;
static uint8_t R_History = 0xFF;

static int8_t Last_Error = 0;
int8_t LastDirection = 0;   // -1左 1右
int8_t MiddleSensor=1;
static uint8_t LostCnt = 0;


uint8_t ReadFilter(GPIO_TypeDef* GPIOx,
                   uint16_t GPIO_Pin,
                   uint8_t* history)
{
    *history <<= 1;

    if(HAL_GPIO_ReadPin(GPIOx,GPIO_Pin))
        *history |= 1;

    if(*history == 0x00)
        return 0;

    if(*history == 0xFF)
        return 1;

    return 2;
}

void Track_Read(void)
{
    uint8_t L,M,R;
    uint8_t LF,MF,RF;

    LF = ReadFilter(GPIOD,GPIO_PIN_0,&L_History);
    MF = ReadFilter(GPIOD,GPIO_PIN_1,&M_History);
    RF = ReadFilter(GPIOD,GPIO_PIN_2,&R_History);

    /* 数据未稳定 */
    if(LF==2 || MF==2 || RF==2)
        return;

    L = LF;
    M = MF;
    R = RF;

    /* 检测到正常线 */

    if(L==0 && M==1 && R==1)
    {
        Track_Error = -12;
        LastDirection = -1;
        MiddleSensor=0;
        LostCnt = 0;
        Lost_Flag = 0;


			
    }

    else if(L==0 && M==0 && R==1)
    {
        Track_Error = -4;
        LastDirection = -1;
             MiddleSensor=1;
        LostCnt = 0;
        Lost_Flag = 0;

    }

    else if(L==1 && M==0 && R==1)
    {
        Track_Error = 0;
     MiddleSensor=1;
        LostCnt = 0;
        Lost_Flag = 0;

    }

    else if(L==1 && M==0 && R==0)
    {
        Track_Error = 4;
        LastDirection = 1;
     MiddleSensor=1;
        LostCnt = 0;
        Lost_Flag = 0;

    }

    else if(L==1 && M==1 && R==0)
    {
        Track_Error = 12;
        LastDirection = 1;
     MiddleSensor=0;
        LostCnt = 0;
        Lost_Flag = 0;

    }

    /* 全黑 */

    else if(L==1 && M==1 && R==1)
    {
        Track_Error = Last_Error;
     MiddleSensor=1;
        LostCnt = 0;
        Lost_Flag = 0;

    }

    /* 全白 */

    else if(L==0 && M==0 && R==0)
    {
        LostCnt++;

        if(LostCnt >= 3)
        {
            Lost_Flag = 1;

    
        }
        else
        {
            Lost_Flag = 0;
        }

        MiddleSensor = 1;
    }

    Last_Error = Track_Error;
}
uint8_t Track_ReadMiddleSensor(void)
{
    // GPIOx、GPIO_Pin 根据你中间传感器实际接线修改
    if(HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_1) == GPIO_PIN_RESET)
        return 0; // 黑线
    else
        return 1; // 白底
}
