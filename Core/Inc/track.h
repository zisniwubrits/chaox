#ifndef __TRACK_H
#define __TRACK_H

#include "main.h"

extern int8_t Track_Error;
extern uint8_t Lost_Flag;
uint8_t Track_Read(void);
void Track_ResetState(void);
extern int8_t LastDirection;
extern uint8_t Track_ReadMiddleSensor(void);
extern int8_t MiddleSensor;
extern uint8_t Track_CrossFlag;          /* 1 = 检测到路口（≥3 路稳定黑，十字/单侧 T），锁存直到 Track_ClearCrossFlag() */
uint8_t Track_IsAllBlack(void);         /* 瞬时判据（不走滤波）：1 = 五路当前同时压黑（保留，不再用于起步免疫） */
uint8_t Track_BlackCount(void);         /* 瞬时判据（不走滤波）：返回五路中当前压黑的路数（0..5，引脚高电平=黑线） */
uint8_t Track_IsSensorBlack(uint8_t idx); /* 瞬时判据（不走滤波）：idx=0..4 (S0..S4)，该路压黑返回 1U，白底或越界返回 0U */
uint8_t Track_IsSensorBlackFiltered(uint8_t idx); /* 滤波判据：idx=0..4 (S0..S4)，该路稳定压黑返回 1U，白底或越界返回 0U */
uint8_t Track_IsLeftBranch(void);       /* 瞬时判据（不走滤波）：1 = 左侧三路 S0/S1/S2 同时压黑（左侧 T 字口） */
uint8_t Track_IsRightBranch(void);      /* 瞬时判据（不走滤波）：1 = 右侧三路 S2/S3/S4 同时压黑（右侧 T 字口） */
uint8_t Track_IsJunctionPattern(void);  /* 瞬时判据（不走滤波）：1 = 五路中至少 3 路当前压黑，用于起步免疫 */
uint8_t Track_IsAllWhite(void);         /* 瞬时判据（不走滤波）：1 = 五路当前全部为白，用于抬车解锁路口锁存 */
void Track_ClearCrossFlag(void);
#endif
