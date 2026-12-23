#include "mission_smoke.h"
#include "mission_config.h"
#include "motion.h"
#include "motor.h"
#include "encoder.h"
#include "PID.h"
#include "track.h"
#include "mpu6050.h"
#include "usart.h"
#include <stdio.h>
#if (MISSION_IMU_SMOKE_PRINT_UART != 0U)
#include "i2c.h"
#endif

/* ======================== 公共串口格式化与发送工具 ======================== */

Mission_Fix2_t Mission_SplitFloat2(float val)
{
    Mission_Fix2_t out;
    int32_t scaled = (int32_t)(val * 100.0f + ((val >= 0.0f) ? 0.5f : -0.5f));

    if (scaled < 0)
    {
        out.sign = "-";
        scaled   = -scaled;
    }
    else
    {
        out.sign = "";
    }

    out.whole = (long)(scaled / 100);
    out.frac  = (long)(scaled % 100);
    return out;
}

void Mission_UartSend(const char *buf, int len, size_t cap)
{
    if (len > 0)
    {
        uint16_t tx_len = (len < (int)cap) ? (uint16_t)len : (uint16_t)(cap - 1U);
        (void)HAL_UART_Transmit(&huart3, (uint8_t *)buf, tx_len, 10U);
    }
}

/* ======================== 冒烟测试 LED / 蜂鸣器辅助 ======================== */

static uint32_t s_smoke_led_tick = 0U;
static uint8_t  s_smoke_led_on   = 0U;

static void Smoke_LedSet(uint8_t on)
{
    s_smoke_led_on = (on != 0U) ? 1U : 0U;
    HAL_GPIO_WritePin(MISSION_LED_PORT,
                      MISSION_LED_PIN,
                      (s_smoke_led_on != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void Smoke_LedBlink(uint32_t now, uint32_t period_ms)
{
    if ((uint32_t)(now - s_smoke_led_tick) >= period_ms)
    {
        s_smoke_led_tick = now;
        Smoke_LedSet((s_smoke_led_on == 0U) ? 1U : 0U);
    }
}

static void Smoke_BuzzerSet(uint8_t on)
{
#if (MISSION_BUZZER_ENABLE != 0U)
    HAL_GPIO_WritePin(MISSION_BUZZER_PORT,
                      MISSION_BUZZER_PIN,
                      (on != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
#else
    (void)on;
#endif
}

/* ======================== MPU6050 / I2C4 冒烟测试 ======================== */

volatile uint8_t  g_imu_smoke_ok       = 0U;
volatile uint8_t  g_imu_smoke_who_am_i = 0U;
volatile float    g_imu_smoke_yaw_deg  = 0.0f;
volatile float    g_imu_smoke_gz_dps   = 0.0f;
volatile uint32_t g_imu_smoke_i2c_err  = 0U;

typedef enum
{
    IMU_SMOKE_FAULT = 0,
    IMU_SMOKE_HAND_TURN,
    IMU_SMOKE_MOTOR_WAIT_START,
    IMU_SMOKE_MOTOR_TURN_P90,
    IMU_SMOKE_MOTOR_PAUSE_1,
    IMU_SMOKE_MOTOR_TURN_0A,
    IMU_SMOKE_MOTOR_PAUSE_2,
    IMU_SMOKE_MOTOR_TURN_N90,
    IMU_SMOKE_MOTOR_PAUSE_3,
    IMU_SMOKE_MOTOR_TURN_0B,
    IMU_SMOKE_MOTOR_DONE
} ImuSmoke_State_t;

static ImuSmoke_State_t s_smoke_state         = IMU_SMOKE_FAULT;
static uint8_t          s_smoke_motor_enable  = 0U;
static uint32_t         s_smoke_last_imu_tick = 0U;
static uint32_t         s_smoke_state_tick    = 0U;
#if (MISSION_IMU_SMOKE_PRINT_UART != 0U)
static uint32_t         s_smoke_last_print_tick = 0U;
static uint8_t          s_smoke_i2c_found_cnt   = 0U;
static uint8_t          s_smoke_fault_print_cnt = 0U;

static void ImuSmoke_PrintI2cDiag(void)
{
    char buf[80];
    uint32_t hal_err = HAL_I2C_GetError(&hi2c4);
    unsigned int state = (unsigned int)HAL_I2C_GetState(&hi2c4);
    unsigned int scl = (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_6) == GPIO_PIN_SET) ? 1U : 0U;
    unsigned int sda = (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_7) == GPIO_PIN_SET) ? 1U : 0U;
    uint8_t found = 0U;
    int len;

    len = snprintf(buf, sizeof(buf),
                   "[IMU] DIAG hal_err=0x%02lX state=0x%02X scl=%u sda=%u\r\n",
                   (unsigned long)hal_err,
                   state,
                   scl,
                   sda);
    Mission_UartSend(buf, len, sizeof(buf));

    for (uint8_t addr = 0x08U; addr <= 0x77U; addr++)
    {
        if (HAL_I2C_IsDeviceReady(&hi2c4, (uint16_t)((uint16_t)addr << 1), 1U, 5U) == HAL_OK)
        {
            found++;
            len = snprintf(buf, sizeof(buf),
                           "[IMU] I2C4 found 0x%02X\r\n",
                           (unsigned int)addr);
            Mission_UartSend(buf, len, sizeof(buf));
        }
    }

    s_smoke_i2c_found_cnt = found;
    if (found == 0U)
    {
        len = snprintf(buf, sizeof(buf), "[IMU] I2C4 scan: none\r\n");
        Mission_UartSend(buf, len, sizeof(buf));
    }
}
#endif

static void ImuSmoke_SyncTelemetry(void)
{
    MPU6050_Data_t  data;
    MPU6050_Stats_t stats;

    MPU6050_GetData(&data);
    MPU6050_GetStats(&stats);

    g_imu_smoke_yaw_deg = Motion_GetYaw();
    g_imu_smoke_gz_dps  = data.gz_dps;
    g_imu_smoke_i2c_err = stats.i2c_errors;
    if (stats.who_am_i != 0U)
    {
        g_imu_smoke_who_am_i = stats.who_am_i;
    }
}

static void ImuSmoke_EnterFault(uint32_t now)
{
    Motor_Stop();
    g_imu_smoke_ok   = 0U;
    s_smoke_state    = IMU_SMOKE_FAULT;
    s_smoke_led_tick = now;
#if (MISSION_IMU_SMOKE_PRINT_UART != 0U)
    s_smoke_last_print_tick = now;
    s_smoke_fault_print_cnt = 0U;
#endif
    Smoke_LedSet(1U);
}

void Mission_ImuSmokeTest_Init(uint8_t enable_motor_test)
{
    uint8_t  who_am_i = 0U;
    uint32_t now;
#if (MISSION_IMU_SMOKE_PRINT_UART != 0U)
    char     buf[64];
    int      len;
#endif

    Motor_Stop();
    Smoke_BuzzerSet(0U);

    g_imu_smoke_ok       = 0U;
    g_imu_smoke_who_am_i = 0U;
    g_imu_smoke_yaw_deg  = 0.0f;
    g_imu_smoke_gz_dps   = 0.0f;
    g_imu_smoke_i2c_err  = 0U;
#if (MISSION_IMU_SMOKE_PRINT_UART != 0U)
    s_smoke_i2c_found_cnt   = 0U;
    s_smoke_fault_print_cnt = 0U;
#endif

    s_smoke_motor_enable = (enable_motor_test != 0U) ? 1U : 0U;

    if (MPU6050_ReadWhoAmI(&who_am_i) == HAL_OK)
    {
        g_imu_smoke_who_am_i = who_am_i;
    }

    if (MPU6050_Init() != HAL_OK)
    {
        ImuSmoke_SyncTelemetry();
#if (MISSION_IMU_SMOKE_PRINT_UART != 0U)
        len = snprintf(buf, sizeof(buf),
                       "[IMU] INIT FAIL who=0x%02X err=%lu\r\n",
                       (unsigned int)g_imu_smoke_who_am_i,
                       (unsigned long)g_imu_smoke_i2c_err);
        Mission_UartSend(buf, len, sizeof(buf));
        ImuSmoke_PrintI2cDiag();
#endif
        ImuSmoke_EnterFault(HAL_GetTick());
        return;
    }

    ImuSmoke_SyncTelemetry();
#if (MISSION_IMU_SMOKE_PRINT_UART != 0U)
    len = snprintf(buf, sizeof(buf),
                   "[IMU] WHO_AM_I=0x%02X calibrating...\r\n",
                   (unsigned int)g_imu_smoke_who_am_i);
    Mission_UartSend(buf, len, sizeof(buf));
#endif

    /* 通信正常：PA12 LED 常亮，提示保持小车静止进行零偏校准 */
    Smoke_LedSet(1U);
    if (MPU6050_CalibrateGyroZ(MISSION_CALIB_SAMPLES, MISSION_CALIB_INTERVAL_MS) != HAL_OK)
    {
        ImuSmoke_SyncTelemetry();
#if (MISSION_IMU_SMOKE_PRINT_UART != 0U)
        len = snprintf(buf, sizeof(buf),
                       "[IMU] CALIB FAIL err=%lu\r\n",
                       (unsigned long)g_imu_smoke_i2c_err);
        Mission_UartSend(buf, len, sizeof(buf));
        ImuSmoke_PrintI2cDiag();
#endif
        ImuSmoke_EnterFault(HAL_GetTick());
        return;
    }

#if (MISSION_IMU_SMOKE_PRINT_UART != 0U)
    {
        Mission_Fix2_t bias_f = Mission_SplitFloat2(MPU6050_GetGyroZBias());
        len = snprintf(buf, sizeof(buf),
                       "[IMU] CALIB OK bias=%s%ld.%02ld dps\r\n",
                       bias_f.sign, bias_f.whole, bias_f.frac);
        Mission_UartSend(buf, len, sizeof(buf));
    }
#endif

    MPU6050_ResetYaw(0.0f);
    Motion_SetImuOnline(1U);
    g_imu_smoke_ok = 1U;

    /* 校准完成：慢闪 3 下（200 ms 亮 / 200 ms 灭 × 3）提示“通信 + 校准 OK” */
    Smoke_LedSet(0U);
    HAL_Delay(200U);
    for (uint8_t i = 0U; i < 3U; i++)
    {
        Smoke_LedSet(1U);
        HAL_Delay(200U);
        Smoke_LedSet(0U);
        HAL_Delay(200U);
    }

    /* 预读一帧建立在线时间戳并清零航向角 */
    (void)MPU6050_Update();
    MPU6050_ResetYaw(0.0f);
    ImuSmoke_SyncTelemetry();

    now = HAL_GetTick();
    s_smoke_last_imu_tick = now;
    s_smoke_state_tick    = now;
    s_smoke_led_tick      = now;
#if (MISSION_IMU_SMOKE_PRINT_UART != 0U)
    s_smoke_last_print_tick = now;
    s_smoke_fault_print_cnt = 0U;
#endif
    Motion_ResetTurn(now);

    s_smoke_state = (s_smoke_motor_enable != 0U) ? IMU_SMOKE_MOTOR_WAIT_START : IMU_SMOKE_HAND_TURN;
}

void Mission_ImuSmokeTest_Step(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t elapsed = (uint32_t)(now - s_smoke_state_tick);

    if (s_smoke_state == IMU_SMOKE_FAULT)
    {
        Motor_Stop();
        Smoke_LedBlink(now, 100U);
#if (MISSION_IMU_SMOKE_PRINT_UART != 0U)
        if ((uint32_t)(now - s_smoke_last_print_tick) >= 500U)
        {
            char buf[96];
            unsigned int scl = (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_6) == GPIO_PIN_SET) ? 1U : 0U;
            unsigned int sda = (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_7) == GPIO_PIN_SET) ? 1U : 0U;
            int len;

            s_smoke_last_print_tick = now;
            len = snprintf(buf, sizeof(buf),
                           "[IMU] FAULT who=0x%02X err=%lu hal_err=0x%02lX scl=%u sda=%u found=%u\r\n",
                           (unsigned int)g_imu_smoke_who_am_i,
                           (unsigned long)g_imu_smoke_i2c_err,
                           (unsigned long)HAL_I2C_GetError(&hi2c4),
                           scl,
                           sda,
                           (unsigned int)s_smoke_i2c_found_cnt);
            Mission_UartSend(buf, len, sizeof(buf));

            s_smoke_fault_print_cnt++;
            if (s_smoke_fault_print_cnt >= 4U)
            {
                s_smoke_fault_print_cnt = 0U;
                ImuSmoke_PrintI2cDiag();
                s_smoke_last_print_tick = HAL_GetTick();
            }
        }
#endif
        return;
    }

    /* 10 ms 固定周期更新 IMU 并刷新全局观测变量 */
    if ((uint32_t)(now - s_smoke_last_imu_tick) >= MISSION_IMU_PERIOD_MS)
    {
        s_smoke_last_imu_tick = now;
        (void)MPU6050_Update();
        ImuSmoke_SyncTelemetry();
    }

    /* 运行中失联监测：连续 800 ms 无有效读数立即停机并急闪报警 */
    if (MPU6050_IsOnline(800U) == 0U)
    {
        ImuSmoke_EnterFault(now);
        return;
    }

#if (MISSION_IMU_SMOKE_PRINT_UART != 0U)
    if ((uint32_t)(now - s_smoke_last_print_tick) >= MISSION_IMU_SMOKE_PRINT_PERIOD_MS)
    {
        char buf[96];
        MPU6050_Stats_t stats;
        Mission_Fix2_t yaw_f = Mission_SplitFloat2(g_imu_smoke_yaw_deg);
        Mission_Fix2_t gz_f  = Mission_SplitFloat2(g_imu_smoke_gz_dps);
        int len;

        MPU6050_GetStats(&stats);
        s_smoke_last_print_tick = now;
        len = snprintf(buf, sizeof(buf),
                       "[IMU] st=%u yaw=%s%ld.%02ld deg | gz=%s%ld.%02ld dps | err=%lu rec=%lu\r\n",
                       (unsigned int)s_smoke_state,
                       yaw_f.sign, yaw_f.whole, yaw_f.frac,
                       gz_f.sign, gz_f.whole, gz_f.frac,
                       (unsigned long)g_imu_smoke_i2c_err,
                       (unsigned long)stats.bus_recoveries);
        Mission_UartSend(buf, len, sizeof(buf));
    }
#endif

    switch (s_smoke_state)
    {
        /* 模式 A：默认安全手转验证（电机全程不转） */
        case IMU_SMOKE_HAND_TURN:
        {
            float yaw = g_imu_smoke_yaw_deg;

            Motor_Stop();
            if (yaw >= 45.0f)
            {
                /* 逆时针左转 ≥45°：PA12 常亮 */
                Smoke_LedSet(1U);
            }
            else if (yaw <= -45.0f)
            {
                /* 顺时针右转 ≥45°：双闪（80 亮 / 120 灭 / 80 亮 / 620 灭，周期 900 ms） */
                uint32_t phase = elapsed % 900U;
                uint8_t on = (phase < 80U || (phase >= 200U && phase < 280U)) ? 1U : 0U;
                Smoke_LedSet(on);
            }
            else
            {
                /* 零位附近：单闪心跳（80 亮 / 920 灭，周期 1000 ms） */
                uint32_t phase = elapsed % 1000U;
                Smoke_LedSet((phase < 80U) ? 1U : 0U);
            }
            break;
        }

        /* 模式 B：落地闭环 ±90° 实测 */
        case IMU_SMOKE_MOTOR_WAIT_START:
        {
            Motor_Stop();
            Smoke_LedSet(0U);
            if (elapsed >= 1500U)
            {
                Motion_ResetTurn(now);
                s_smoke_state_tick = now;
                s_smoke_state = IMU_SMOKE_MOTOR_TURN_P90;
            }
            break;
        }

        case IMU_SMOKE_MOTOR_TURN_P90:
        {
            if (Motion_TurnToHeading(90.0f, now) != 0U)
            {
                Motor_Stop();
                s_smoke_state_tick = now;
                s_smoke_state = IMU_SMOKE_MOTOR_PAUSE_1;
            }
            break;
        }

        case IMU_SMOKE_MOTOR_PAUSE_1:
        {
            Motor_Stop();
            if (elapsed >= 1000U)
            {
                Motion_ResetTurn(now);
                s_smoke_state_tick = now;
                s_smoke_state = IMU_SMOKE_MOTOR_TURN_0A;
            }
            break;
        }

        case IMU_SMOKE_MOTOR_TURN_0A:
        {
            if (Motion_TurnToHeading(0.0f, now) != 0U)
            {
                Motor_Stop();
                s_smoke_state_tick = now;
                s_smoke_state = IMU_SMOKE_MOTOR_PAUSE_2;
            }
            break;
        }

        case IMU_SMOKE_MOTOR_PAUSE_2:
        {
            Motor_Stop();
            if (elapsed >= 1000U)
            {
                Motion_ResetTurn(now);
                s_smoke_state_tick = now;
                s_smoke_state = IMU_SMOKE_MOTOR_TURN_N90;
            }
            break;
        }

        case IMU_SMOKE_MOTOR_TURN_N90:
        {
            if (Motion_TurnToHeading(-90.0f, now) != 0U)
            {
                Motor_Stop();
                s_smoke_state_tick = now;
                s_smoke_state = IMU_SMOKE_MOTOR_PAUSE_3;
            }
            break;
        }

        case IMU_SMOKE_MOTOR_PAUSE_3:
        {
            Motor_Stop();
            if (elapsed >= 1000U)
            {
                Motion_ResetTurn(now);
                s_smoke_state_tick = now;
                s_smoke_state = IMU_SMOKE_MOTOR_TURN_0B;
            }
            break;
        }

        case IMU_SMOKE_MOTOR_TURN_0B:
        {
            if (Motion_TurnToHeading(0.0f, now) != 0U)
            {
                Motor_Stop();
                Smoke_LedSet(1U);
                s_smoke_state_tick = now;
                s_smoke_state = IMU_SMOKE_MOTOR_DONE;
            }
            break;
        }

        case IMU_SMOKE_MOTOR_DONE:
        default:
        {
            Motor_Stop();
            Smoke_LedSet(1U);
            break;
        }
    }
}

/* ======================== 五路循迹传感器串口冒烟测试 ======================== */

static uint32_t s_trk_smoke_last_trk_tick   = 0U;
static uint32_t s_trk_smoke_last_print_tick = 0U;

void Mission_TrackSmokeTest_Init(void)
{
    static const char kBanner[] =
        "[TRK] Track Smoke Test Start (Left->Right: S0=PD3 S1=PD0 S2=PD1 S3=PD2 S4=PD4, #=BLACK .=WHITE)\r\n";
    uint32_t now;

    Motor_Stop();
    Track_ResetState();
    Smoke_LedSet(0U);

    (void)HAL_UART_Transmit(&huart3,
                            (uint8_t *)kBanner,
                            (uint16_t)(sizeof(kBanner) - 1U),
                            20U);

    now = HAL_GetTick();
    s_trk_smoke_last_trk_tick   = now;
    s_trk_smoke_last_print_tick = now;
}

void Mission_TrackSmokeTest_Step(void)
{
    uint32_t now = HAL_GetTick();

    /* 电机全程绝对不工作 */
    Motor_Stop();

    /* 1 ms 节拍更新循迹状态 */
    if ((uint32_t)(now - s_trk_smoke_last_trk_tick) >= 1U)
    {
        s_trk_smoke_last_trk_tick = now;
        (void)Track_Read();
    }

    /* PA12 LED 实时反映是否检测到黑线（任意一路压黑亮灯，全白灭灯） */
    Smoke_LedSet((Track_BlackCount() > 0U) ? 1U : 0U);

    /* 每 100 ms 通过 USART3 打印 5 路实时状态 */
    if ((uint32_t)(now - s_trk_smoke_last_print_tick) >= 100U)
    {
        uint8_t s0    = Track_IsSensorBlack(0U);
        uint8_t s1    = Track_IsSensorBlack(1U);
        uint8_t s2    = Track_IsSensorBlack(2U);
        uint8_t s3    = Track_IsSensorBlack(3U);
        uint8_t s4    = Track_IsSensorBlack(4U);
        uint8_t cnt   = (uint8_t)(s0 + s1 + s2 + s3 + s4);
        uint8_t cross = Track_CrossFlag;
        char buf[128];
        int len;

        s_trk_smoke_last_print_tick = now;
        len = snprintf(buf, sizeof(buf),
                       "[TRK] [%c%c%c%c%c] S0:%u S1:%u S2:%u S3:%u S4:%u | cnt=%u err=%+d dir=%+d lost=%u cross=%u\r\n",
                       (s0 != 0U) ? '#' : '.',
                       (s1 != 0U) ? '#' : '.',
                       (s2 != 0U) ? '#' : '.',
                       (s3 != 0U) ? '#' : '.',
                       (s4 != 0U) ? '#' : '.',
                       (unsigned int)s0,
                       (unsigned int)s1,
                       (unsigned int)s2,
                       (unsigned int)s3,
                       (unsigned int)s4,
                       (unsigned int)cnt,
                       (int)Track_Error,
                       (int)LastDirection,
                       (unsigned int)Lost_Flag,
                       (unsigned int)cross);
        if (len > 0)
        {
            uint16_t tx_len = (len < (int)sizeof(buf)) ? (uint16_t)len : (uint16_t)(sizeof(buf) - 1U);
            (void)HAL_UART_Transmit(&huart3, (uint8_t *)buf, tx_len, 20U);
        }

        if (cross != 0U)
        {
            Track_ClearCrossFlag();
        }
    }
}

/* ======================== 双轮编码器串口冒烟测试 ======================== */

static uint32_t s_enc_smoke_last_upd_tick   = 0U;
static uint32_t s_enc_smoke_last_print_tick = 0U;

void Mission_EncSmokeTest_Init(void)
{
    static const char kBanner[] =
        "[ENC] Encoder Smoke Test Start (Left=TIM3 PB4/PB5, Right=TIM4 PD12/PD13, Motors OFF)\r\n";
    uint32_t now;

    Motor_Stop();
    Encoder_Init();
    Smoke_LedSet(0U);

    (void)HAL_UART_Transmit(&huart3,
                            (uint8_t *)kBanner,
                            (uint16_t)(sizeof(kBanner) - 1U),
                            20U);

    now = HAL_GetTick();
    s_enc_smoke_last_upd_tick   = now;
    s_enc_smoke_last_print_tick = now;
}

void Mission_EncSmokeTest_Step(void)
{
    uint32_t now = HAL_GetTick();

    /* 电机全程绝对禁转 */
    Motor_Stop();

    /* 10 ms 节拍采样双轮编码器，有转动时点亮 PA12 LED，静止时熄灭 */
    if ((uint32_t)(now - s_enc_smoke_last_upd_tick) >= 10U)
    {
        Encoder_Data_t enc;

        s_enc_smoke_last_upd_tick = now;
        Encoder_Update();
        Encoder_GetData(&enc);
        Smoke_LedSet((enc.left_delta != 0 || enc.right_delta != 0) ? 1U : 0U);
    }

    /* 每 150 ms 经 USART3 打印一行编码器实时数据（不用 %f） */
    if ((uint32_t)(now - s_enc_smoke_last_print_tick) >= 150U)
    {
        Encoder_Data_t enc;
        Mission_Fix2_t dist_f;
        long           l_cps;
        long           r_cps;
        char           buf[128];
        int            len;

        s_enc_smoke_last_print_tick = now;
        Encoder_GetData(&enc);
        dist_f = Mission_SplitFloat2(enc.dist_cm);
        l_cps  = (long)(enc.left_cps + ((enc.left_cps >= 0.0f) ? 0.5f : -0.5f));
        r_cps  = (long)(enc.right_cps + ((enc.right_cps >= 0.0f) ? 0.5f : -0.5f));

        len = snprintf(buf, sizeof(buf),
                       "[ENC] L_tot=%ld R_tot=%ld | dL=%d dR=%d | L_cps=%ld R_cps=%ld | dist=%s%ld.%02ld cm\r\n",
                       (long)enc.left_total,
                       (long)enc.right_total,
                       (int)enc.left_delta,
                       (int)enc.right_delta,
                       l_cps,
                       r_cps,
                       dist_f.sign, dist_f.whole, dist_f.frac);
        if (len > 0)
        {
            uint16_t tx_len = (len < (int)sizeof(buf)) ? (uint16_t)len : (uint16_t)(sizeof(buf) - 1U);
            (void)HAL_UART_Transmit(&huart3, (uint8_t *)buf, tx_len, 20U);
        }
    }
}

/* ======================== 纯循迹单独工作模式 ======================== */

static uint32_t s_trk_only_last_10ms_tick = 0U;
static uint32_t s_trk_only_last_1ms_tick  = 0U;

void Mission_TrackOnlyDrive_Init(void)
{
    uint32_t now;

    Motion_StopAll();
    Encoder_Init();
    Track_ResetState();
    PID_Reset();
    Smoke_LedSet(0U);

    if (MPU6050_Init() == HAL_OK)
    {
        MPU6050_ResetYaw(0.0f);
        (void)MPU6050_Update();
        Motion_Init(1U);
    }
    else
    {
        Motion_Init(0U);
    }

    now = HAL_GetTick();
    s_trk_only_last_10ms_tick = now;
    s_trk_only_last_1ms_tick  = now - MISSION_TRACK_PERIOD_MS;
}

void Mission_TrackOnlyDrive_Step(void)
{
    uint32_t now           = HAL_GetTick();
    uint8_t  track_updated = 0U;
    uint8_t  ctrl_10ms     = 0U;

    /* 每 10 ms 更新双轮编码器（及在线时更新 MPU6050） */
    if ((uint32_t)(now - s_trk_only_last_10ms_tick) >= MISSION_IMU_PERIOD_MS)
    {
        s_trk_only_last_10ms_tick = now;
        Encoder_Update();
        if (Motion_IsImuOnline() != 0U)
        {
            (void)MPU6050_Update();
        }
        ctrl_10ms = 1U;
    }

    /* 每 1 ms 采样五路灰度并清除横线/路口锁存标志，不触发短横线停车 */
    if ((uint32_t)(now - s_trk_only_last_1ms_tick) >= MISSION_TRACK_PERIOD_MS)
    {
        s_trk_only_last_1ms_tick = now;
        track_updated            = Track_Read();
        Track_ClearCrossFlag();
    }

    /* 仅执行瞬时中路 S2 严格锁线 + 目标巡航速度控制 */
    Motion_FollowSolidSpeed(track_updated, MISSION_SPEED_STRAIGHT_CMS);

    /* PA12 LED 实时指示中路 S2：压黑亮、脱线灭 */
    Smoke_LedSet((Track_IsSensorBlack(2U) != 0U) ? 1U : 0U);

    /* 每 10 ms 执行双轮独立速度闭环 PI 输出 */
    if (ctrl_10ms != 0U)
    {
        Motion_RunSpeedLoop10ms();
    }
}
