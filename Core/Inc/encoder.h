#ifndef __ENCODER_H
#define __ENCODER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* 左轮前进计数符号（+1 或 -1，支持外部编译宏覆写） */
#ifndef ENCODER_LEFT_SIGN
#define ENCODER_LEFT_SIGN       (+1)
#endif

/* 右轮前进计数符号（+1 或 -1，支持外部编译宏覆写；镜像安装取 -1） */
#ifndef ENCODER_RIGHT_SIGN
#define ENCODER_RIGHT_SIGN      (-1)
#endif

/* 每厘米对应编码器计数（手推 10 cm 实测标定值：(4810 + 4637) / 2 / 10） */
#ifndef ENCODER_COUNTS_PER_CM
#define ENCODER_COUNTS_PER_CM   472.4f
#endif

/* 双轮编码器采样与里程数据 */
typedef struct
{
    int32_t left_total;
    int32_t right_total;
    int16_t left_delta;
    int16_t right_delta;
    float   left_cps;
    float   right_cps;
    float   left_cms;
    float   right_cms;
    float   dist_cm;
} Encoder_Data_t;

/* 启动 TIM3（左轮）与 TIM4（右轮）正交编码器模式并清零软件状态 */
void Encoder_Init(void);

/* 清零 TIM3/TIM4 硬件计数器与所有软件累计值 */
void Encoder_Reset(void);

/* 采样一次双轮编码器增量，更新累计计数、速度（cps / cm/s）与两轮平均里程（cm） */
void Encoder_Update(void);

/* 拷贝当前编码器状态快照 */
void Encoder_GetData(Encoder_Data_t *out);

/* 读取两轮平均累计里程（cm） */
float Encoder_GetDistanceCm(void);

/* 读取左轮实时线速度（cm/s） */
float Encoder_GetLeftSpeedCms(void);

/* 读取右轮实时线速度（cm/s） */
float Encoder_GetRightSpeedCms(void);

#ifdef __cplusplus
}
#endif

#endif /* __ENCODER_H */
