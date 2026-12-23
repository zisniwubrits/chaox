#ifndef __MISSION_H
#define __MISSION_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* 无机械臂组完整赛题任务状态枚举 */
typedef enum
{
    MISSION_INIT_CALIB = 0,       /* 上电校准完成后的静止发车等待阶段 */

    /* 任务 1：1 号识别 d1∈{2,3} + 45° 空白穿越 + 接线回主路 */
    MISSION_T1_TO_MARK1,          /* 起点实线循迹至 1 号短横线 */
    MISSION_T1_RECOG_D1,          /* 1 号短横线停车识别 d1 */
    MISSION_T1_TO_GAP_END,        /* 1 号短横线实线循迹至断线端 */
    MISSION_T1_GAP_ALIGN,         /* 断线端检测到后直行对齐靠后转弯圆心 */
    MISSION_T1_TURN_45,           /* 断线端原地转向 +45°(d1=2) 或 -45°(d1=3) */
    MISSION_T1_CROSS_GAP,         /* 定航向直行穿越 45 cm 空白区（见线提前退出） */
    MISSION_T1_GAP_REJOIN_ADVANCE,/* 空白区见线后沿 ±45° 前移对齐，再回正 0° */
    MISSION_T1_ALIGN_0,           /* 接上 2/3 水平线后回正 0° */
    MISSION_T1_ARC_TO_MAIN,       /* 沿 2/3 号 40 cm 水平段 + R30 圆弧驶向主路 T 字口 */
    MISSION_T1_MERGE_MAIN,        /* 在主路 T 字口短对齐并原地转回 0° 汇入主路 */

    /* 任务 2：2 号识别 d2∈{4,5} + 正五边形绕圈 + 回主路 */
    MISSION_T2_TO_MARK2,          /* 汇入主路 0° 后实线循迹至 2 号短横线 */
    MISSION_T2_RECOG_D2,          /* 2 号短横线停车识别 d2 */
    MISSION_T2_TO_CROSS,          /* 2 号短横线实线循迹至主路十字路口 */
    MISSION_T2_CROSS_ALIGN,       /* 十字路口直行前移对齐旋转轴心 */
    MISSION_T2_TURN_BRANCH,       /* 原地转向 +90°(d2=4) 或 -90°(d2=5) */
    MISSION_T2_BRANCH_OUT,        /* 沿 25 cm 竖直支线行驶至正五边形接入顶点 */
    MISSION_T2_PENT_TURN,         /* 原地转向对准当前正五边形边航向 */
    MISSION_T2_PENT_EDGE,         /* 沿当前正五边形 40 cm 边行驶（共 5 边） */
    MISSION_T2_TURN_BACK_BRANCH,  /* 5 边完成后转向 -90°(d2=4) 或 +90°(d2=5) */
    MISSION_T2_BRANCH_BACK,       /* 沿 25 cm 竖直支线返回主路十字路口 */
    MISSION_T2_BACK_ALIGN,        /* 返回十字路口直行前移对齐旋转轴心 */
    MISSION_T2_TURN_MAIN,         /* 原地转回 0° 恢复主路循迹 */

    /* 任务 3 & 4：3 号识别 d3∈{6,7,8,9} + 圆环选点 + 虚线斜线穿 O 到对侧出口 */
    MISSION_T3_TO_MARK3,          /* 十字路口实线循迹至 3 号短横线 */
    MISSION_T3_RECOG_D3,          /* 3 号短横线停车识别 d3 */
    MISSION_T3_TO_RING_ENTRY,     /* 3 号短横线实线循迹至圆环入口 */
    MISSION_T3_RING_ENTRY_TURN,   /* 原地转向对准入环切线方向 */
    MISSION_T3_RING_ARC,          /* 沿最短圆弧行驶至目标点 d3 */
    MISSION_T4_TURN_DIAG,         /* 到达 d3 后转向对准过 O 虚线斜线 */
    MISSION_T4_CROSS_O_DASHED,    /* 虚线循迹直穿中心区 O 至对侧出口 */

    /* 任务 5：自主最短返程至 1 号起点停稳提示 */
    MISSION_T5_TURN_RETURN_ARC,   /* 对侧出口转向对准最短返程圆弧切线 */
    MISSION_T5_RETURN_ARC,        /* 沿最短圆弧返回圆环入口 */
    MISSION_T5_TURN_MAIN_180,     /* 圆环入口转向 180° 沿主路返程 */
    MISSION_T5_MAIN_TO_CROSS,     /* 返程主路行驶至第二处十字路口 */
    MISSION_T5_PASS_CROSS,        /* 锁定 180° 直穿第二处十字路口忽略支线 */
    MISSION_T5_TO_RETURN_GAP,     /* 经固定分路圆弧与水平段至 2/3 断线端 */
    MISSION_T5_TURN_GAP_135,      /* 转向 -135°(2号) 或 +135°(3号) 准备过空白区 */
    MISSION_T5_CROSS_GAP_BACK,    /* 定航向穿越 45 cm 空白区回主路断线端 */
    MISSION_T5_ALIGN_180,         /* 接上主路后回正 180° */
    MISSION_T5_TO_START,          /* 沿 60 cm 起点段直行回 1 号起点 */

    MISSION_FINISH                /* 永久停稳 + PA12 LED 规律闪烁提示 */
} Mission_State_t;

/* 初始化视觉串口、MPU6050 零偏校准与任务状态机（在 while(1) 前调用一次） */
void Mission_Init(void);

/* 非阻塞单步推进函数（在 main() 的 while(1) 中持续调用） */
void Mission_Step(void);

/* 只读调试查询接口 */
Mission_State_t Mission_GetState(void);
void Mission_GetDigits(uint8_t *d1, uint8_t *d2, uint8_t *d3);
uint8_t Mission_GetExitNode(void);

/* MPU6050 / I2C4 冒烟测试观测全局变量（供调试器 / pyOCD 读取） */
extern volatile uint8_t  g_imu_smoke_ok;
extern volatile uint8_t  g_imu_smoke_who_am_i;
extern volatile float    g_imu_smoke_yaw_deg;
extern volatile float    g_imu_smoke_gz_dps;
extern volatile uint32_t g_imu_smoke_i2c_err;

/* MPU6050 / I2C4 冒烟测试初始化与非阻塞推进接口 */
void Mission_ImuSmokeTest_Init(uint8_t enable_motor_test);
void Mission_ImuSmokeTest_Step(void);

/* 五路循迹传感器串口冒烟测试接口（USART3 实时打印，电机全程禁转） */
void Mission_TrackSmokeTest_Init(void);
void Mission_TrackSmokeTest_Step(void);

/* 双轮编码器串口冒烟测试接口（USART3 实时打印，电机全程禁转） */
void Mission_EncSmokeTest_Init(void);
void Mission_EncSmokeTest_Step(void);

#ifdef __cplusplus
}
#endif

#endif /* __MISSION_H */
