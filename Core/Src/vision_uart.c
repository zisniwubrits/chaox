#include "vision_uart.h"
#include "usart.h"

/*
 * 视觉板卡（AIoTDK UART0）USART3 非阻塞中断接收与请求发送驱动。
 *
 * 硬件引脚（见 Core/Src/usart.c）：
 *   PD8 -> USART3_TX（接 AIoTDK UART0_RX）
 *   PD9 -> USART3_RX（接 AIoTDK UART0_TX）
 *   波特率 115200，8N1，中断优先级 2。
 */

/* 单字节中断接收缓冲（由 HAL_UART_Receive_IT 写入） */
static uint8_t s_rx_byte = 0U;

/* 二进制帧接收状态机（仅在 ISR 与 Init/ErrorCallback 中访问） */
static uint8_t  s_frame_buf[VISION_RX_FRAME_LEN];
static uint8_t  s_frame_idx = 0U;
static uint32_t s_frame_start_tick = 0U;

/* 中断与主循环共享状态（读/清操作走短临界区） */
static volatile uint8_t        s_latched_digit = VISION_DIGIT_INVALID;
static volatile uint8_t        s_has_new_digit = 0U;
static volatile uint8_t        s_vote_digit    = VISION_DIGIT_INVALID;
static volatile uint8_t        s_vote_count    = 0U;
static volatile uint8_t        s_has_rx_ever   = 0U;
static volatile Vision_Stats_t s_stats = {0U, 0U, 0U, 0U, 0U, VISION_DIGIT_INVALID};

/* 进入短临界区，返回调用前 PRIMASK */
static uint32_t Vision_EnterCritical(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

/* 退出短临界区，恢复调用前 PRIMASK */
static void Vision_ExitCritical(uint32_t primask)
{
    __set_PRIMASK(primask);
}

/* 校验数字是否属于对应赛题阶段的合法目标集合 */
static uint8_t Vision_IsStageDigitValid(uint8_t stage_id, uint8_t digit)
{
    switch (stage_id)
    {
        case 1U:
            return (digit == 2U || digit == 3U) ? 1U : 0U;
        case 2U:
            return (digit == 4U || digit == 5U) ? 1U : 0U;
        case 3U:
            return (digit >= 6U && digit <= 9U) ? 1U : 0U;
        default:
            return 0U;
    }
}

/* 将解析出的合法数字（0..9）提交到锁存区与连续投票器（在 ISR 中调用） */
static void Vision_CommitDigit(uint8_t digit)
{
    s_stats.valid_frames++;
    s_stats.last_digit = digit;

    s_latched_digit = digit;
    s_has_new_digit = 1U;

    if (digit == s_vote_digit)
    {
        if (s_vote_count < 0xFFU)
        {
            s_vote_count++;
        }
    }
    else
    {
        s_vote_digit = digit;
        s_vote_count = 1U;
    }
}

/* 逐字节协议解析（在 ISR 中调用，禁止阻塞） */
static void Vision_ParseByte(uint8_t byte)
{
    uint32_t now = HAL_GetTick();

    s_stats.rx_bytes++;
    s_stats.last_rx_tick = now;
    s_has_rx_ever = 1U;

#if (VISION_ACCEPT_BINARY_FRAME != 0U)
    /* 半帧超时重同步：避免残帧吞掉下一帧帧头 */
    if (s_frame_idx > 0U && (uint32_t)(now - s_frame_start_tick) > VISION_FRAME_TIMEOUT_MS)
    {
        s_frame_idx = 0U;
    }

    if (s_frame_idx > 0U)
    {
        s_frame_buf[s_frame_idx++] = byte;
        if (s_frame_idx >= VISION_RX_FRAME_LEN)
        {
            uint8_t expected_sum = (uint8_t)(s_frame_buf[1] + s_frame_buf[2] + s_frame_buf[3]);
            s_frame_idx = 0U;

            if (s_frame_buf[5] == VISION_RX_FRAME_TAIL && s_frame_buf[4] == expected_sum)
            {
                uint8_t raw_digit = s_frame_buf[3];
                if (raw_digit <= 9U)
                {
                    Vision_CommitDigit(raw_digit);
                }
                else if (raw_digit >= (uint8_t)'0' && raw_digit <= (uint8_t)'9')
                {
                    Vision_CommitDigit((uint8_t)(raw_digit - (uint8_t)'0'));
                }
                else
                {
                    s_stats.checksum_errors++;
                }
            }
            else
            {
                s_stats.checksum_errors++;

                /* 若错位帧的最后一个字节恰好是新帧头，立即重同步 */
                if (byte == VISION_RX_FRAME_HEAD)
                {
                    s_frame_buf[0] = byte;
                    s_frame_idx = 1U;
                    s_frame_start_tick = now;
                }
            }
        }
        return;
    }

    if (byte == VISION_RX_FRAME_HEAD)
    {
        s_frame_buf[0] = byte;
        s_frame_idx = 1U;
        s_frame_start_tick = now;
        return;
    }
#endif

#if (VISION_ACCEPT_ASCII_DIGIT != 0U)
    if (byte >= (uint8_t)'0' && byte <= (uint8_t)'9')
    {
        Vision_CommitDigit((uint8_t)(byte - (uint8_t)'0'));
    }
#endif
}

/* 清空所有状态与统计并启动 USART3 单字节中断接收 */
void Vision_Init(void)
{
    uint32_t primask = Vision_EnterCritical();

    s_frame_idx        = 0U;
    s_frame_start_tick = 0U;

    s_latched_digit = VISION_DIGIT_INVALID;
    s_has_new_digit = 0U;
    s_vote_digit    = VISION_DIGIT_INVALID;
    s_vote_count    = 0U;
    s_has_rx_ever   = 0U;

    s_stats.rx_bytes        = 0U;
    s_stats.valid_frames    = 0U;
    s_stats.checksum_errors = 0U;
    s_stats.uart_errors     = 0U;
    s_stats.last_rx_tick    = 0U;
    s_stats.last_digit      = VISION_DIGIT_INVALID;

    Vision_ExitCritical(primask);

    __HAL_UART_CLEAR_OREFLAG(&huart3);
    __HAL_UART_CLEAR_FEFLAG(&huart3);
    __HAL_UART_CLEAR_NEFLAG(&huart3);
    __HAL_UART_CLEAR_PEFLAG(&huart3);

    (void)HAL_UART_Receive_IT(&huart3, &s_rx_byte, 1U);
}

/* 向 AIoTDK 发送 4 字节识别请求帧：[0xAA][0x01][stage_id][checksum] */
HAL_StatusTypeDef Vision_SendRequest(uint8_t stage_id)
{
    uint8_t tx_buf[4];

    tx_buf[0] = VISION_TX_FRAME_HEAD;
    tx_buf[1] = VISION_TX_FRAME_CMD_REQ;
    tx_buf[2] = stage_id;
    tx_buf[3] = (uint8_t)(VISION_TX_FRAME_CMD_REQ + stage_id);

    return HAL_UART_Transmit(&huart3, tx_buf, (uint16_t)sizeof(tx_buf), VISION_TX_TIMEOUT_MS);
}

/* 清空已锁存数字、新数据标志与连续投票计数（保留通信统计） */
void Vision_ClearResult(void)
{
    uint32_t primask = Vision_EnterCritical();

    s_latched_digit = VISION_DIGIT_INVALID;
    s_has_new_digit = 0U;
    s_vote_digit    = VISION_DIGIT_INVALID;
    s_vote_count    = 0U;

    Vision_ExitCritical(primask);
}

/* 查询是否有未消费的新数字 */
uint8_t Vision_HasNewDigit(void)
{
    return (s_has_new_digit != 0U) ? 1U : 0U;
}

/* 读取并消费最新数字（0..9），有效返回 1，否则返回 0 */
uint8_t Vision_GetDigit(uint8_t *out_digit)
{
    uint32_t primask;
    uint8_t has_new;
    uint8_t digit;

    if (out_digit == NULL)
    {
        return 0U;
    }

    primask = Vision_EnterCritical();
    has_new = s_has_new_digit;
    digit   = s_latched_digit;
    if (has_new != 0U && digit <= 9U)
    {
        s_has_new_digit = 0U;
    }
    Vision_ExitCritical(primask);

    if (has_new != 0U && digit <= 9U)
    {
        *out_digit = digit;
        return 1U;
    }

    return 0U;
}

/* 按赛题阶段过滤合法集合，连续一致达到 VISION_VOTE_COUNT 次后确认并消费，返回 1 */
uint8_t Vision_GetStageDigit(uint8_t stage_id, uint8_t *out_digit)
{
    uint32_t primask;
    uint8_t vote_digit;
    uint8_t vote_count;
    uint8_t matched = 0U;

    if (out_digit == NULL)
    {
        return 0U;
    }

    primask = Vision_EnterCritical();
    vote_digit = s_vote_digit;
    vote_count = s_vote_count;
    if (vote_count >= VISION_VOTE_COUNT && Vision_IsStageDigitValid(stage_id, vote_digit) != 0U)
    {
        s_vote_count    = 0U;
        s_has_new_digit = 0U;
        matched         = 1U;
    }
    Vision_ExitCritical(primask);

    if (matched != 0U)
    {
        *out_digit = vote_digit;
        return 1U;
    }

    return 0U;
}

/* 检查 timeout_ms 内是否收到过有效字节/帧 */
uint8_t Vision_IsOnline(uint32_t timeout_ms)
{
    uint32_t primask = Vision_EnterCritical();
    uint8_t  has_rx    = s_has_rx_ever;
    uint32_t last_tick = s_stats.last_rx_tick;
    Vision_ExitCritical(primask);

    if (has_rx == 0U)
    {
        return 0U;
    }

    return ((uint32_t)(HAL_GetTick() - last_tick) <= timeout_ms) ? 1U : 0U;
}

/* 获取当前通信统计快照 */
void Vision_GetStats(Vision_Stats_t *out_stats)
{
    uint32_t primask;

    if (out_stats == NULL)
    {
        return;
    }

    primask = Vision_EnterCritical();
    out_stats->rx_bytes        = s_stats.rx_bytes;
    out_stats->valid_frames    = s_stats.valid_frames;
    out_stats->checksum_errors = s_stats.checksum_errors;
    out_stats->uart_errors     = s_stats.uart_errors;
    out_stats->last_rx_tick    = s_stats.last_rx_tick;
    out_stats->last_digit      = s_stats.last_digit;
    Vision_ExitCritical(primask);
}

/* HAL USART 接收完成回调（仅处理 USART3，禁止阻塞） */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART3)
    {
        return;
    }

    uint8_t byte = s_rx_byte;
    (void)HAL_UART_Receive_IT(&huart3, &s_rx_byte, 1U);
    Vision_ParseByte(byte);
}

/* HAL USART 错误回调：清除 ORE/FE/NE/PE 并重新挂起中断接收，防止串口永久卡死 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART3)
    {
        return;
    }

    s_stats.uart_errors++;
    s_frame_idx = 0U;

    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);

    (void)HAL_UART_Receive_IT(&huart3, &s_rx_byte, 1U);
}
