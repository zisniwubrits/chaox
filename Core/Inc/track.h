#ifndef __TRACK_H
#define __TRACK_H

#include "main.h"

extern uint8_t Lost_Flag;
extern int8_t Track_Error;
extern uint8_t Lost_Flag;
void Track_Read(void);
extern int8_t LastDirection;
extern uint8_t Track_ReadMiddleSensor(void);
extern int8_t MiddleSensor;
extern uint8_t Track_CrossFlag;          /* 1 = 检测到十字路口（五路全黑），锁存直到 Track_ClearCrossFlag() */
void Track_ClearCrossFlag(void);
#endif
