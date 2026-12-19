#ifndef __VISION_UART_H
#define __VISION_UART_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/*
 * 视觉板卡（AIoTDK UART0）串口通信驱动（基于 STM32G474 USART3 / huart3，115200 8N1）。
 *
 * 支持两种无歧义接收协议（均可通过宏开关配置）：
 *   1) 6 字节二进制校验帧（兼容 AIoTDK《实验 8》协议）：
 *      [0x55][b1][b2][digit][sum][0xAA]，其中 sum == (uint8_t)(b1 + b2 + digit)
 *      digit 支持数值 0..9 或 ASCII '0'..'9'（自动归一化为 0..9）。
 *   2) 单字节 ASCII 数字（默认开启，便于串口助手或简易例程直测）：
 *      空闲态收到 '0'..'9' 直接解析为对应数字 0..9（与 0x55 帧头无冲突）。
 *
 * 请求帧（MCU -> AIoTDK，4 字节）：
 *   [0xAA][0x01][stage_id][checksum]，其中 checksum == (uint8_t)(0x01 + stage_id)。
 */

/* 协议开关与参数配置（可在编译选项中覆盖） */
#ifndef VISION_ACCEPT_BINARY_FRAME
#define VISION_ACCEPT_BINARY_FRAME  1U  /* 1 = 启用 6 字节二进制校验帧解析 */
#endif

#ifndef VISION_ACCEPT_ASCII_DIGIT
#define VISION_ACCEPT_ASCII_DIGIT   1U  /* 1 = 启用空闲态单字节 ASCII '0'..'9' 解析 */
#endif

#ifndef VISION_VOTE_COUNT
#define VISION_VOTE_COUNT           3U  /* Vision_GetStageDigit() 连续一致投票确认次数 */
#endif

#ifndef VISION_FRAME_TIMEOUT_MS
#define VISION_FRAME_TIMEOUT_MS     50U /* 二进制帧字节间超时重同步阈值（ms） */
#endif

#ifndef VISION_TX_TIMEOUT_MS
#define VISION_TX_TIMEOUT_MS        20U /* 请求帧发送超时（ms） */
#endif

/* 协议帧常量 */
#define VISION_RX_FRAME_HEAD        0x55U
#define VISION_RX_FRAME_TAIL        0xAAU
#define VISION_RX_FRAME_LEN         6U

#define VISION_TX_FRAME_HEAD        0xAAU
#define VISION_TX_FRAME_CMD_REQ     0x01U

/* 无有效数字时的占位值 */
#define VISION_DIGIT_INVALID        0xFFU

/* 通信统计信息 */
typedef struct
{
    uint32_t rx_bytes;        /* 累计接收字节数 */
    uint32_t valid_frames;    /* 累计解析成功的有效帧/有效数字数 */
    uint32_t checksum_errors; /* 二进制帧校验、帧尾或载荷数字非法计数 */
    uint32_t uart_errors;     /* UART 硬件错误回调次数（ORE/FE/NE/PE） */
    uint32_t last_rx_tick;    /* 最近一次收到字节时的 HAL_GetTick() */
    uint8_t  last_digit;      /* 最近一次解析出的数字（0..9，无数据时为 VISION_DIGIT_INVALID） */
} Vision_Stats_t;

void Vision_Init(void);
HAL_StatusTypeDef Vision_SendRequest(uint8_t stage_id);
void Vision_ClearResult(void);
uint8_t Vision_HasNewDigit(void);
uint8_t Vision_GetDigit(uint8_t *out_digit);
uint8_t Vision_GetStageDigit(uint8_t stage_id, uint8_t *out_digit);
uint8_t Vision_IsOnline(uint32_t timeout_ms);
void Vision_GetStats(Vision_Stats_t *out_stats);

#ifdef __cplusplus
}
#endif

#endif /* __VISION_UART_H */
