/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "motor.h"
#include "PID.h"
#include "track.h"
#include "mission.h"
#include <stdio.h>

/* 双轮编码器串口冒烟测试开关：1u = 仅经 USART3 实时打印编码器数据且电机全程禁转；0u = 正常模式 */
#define CHAOX_ENC_SMOKE_TEST    0u
/* 无机械臂组赛题任务总开关：1u = 启用完整赛题任务状态机；0u = 回退到原有基础五路循迹状态机 */
#define CHAOX_MISSION_ENABLE    1u
/* SW1（PE1，低电平有效）按键循环启停主程序开关（仅 CHAOX_MISSION_ENABLE == 1u 生效）：
   1u = 上电保持待机，按 SW1 启动/停止循环；0u = 上电直接启动主程序 */
#define CHAOX_SW1_TOGGLE_START  1u
/* 五路循迹传感器串口冒烟测试开关：1u = 仅经 USART3 实时打印五路状态且电机全程禁转；0u = 正常模式 */
#define CHAOX_TRACK_SMOKE_TEST  0u
/* 陀螺仪（MPU6050 / I2C4）冒烟测试开关：1u = 上电仅执行 IMU 冒烟测试；0u = 正常执行赛题任务状态机 */
#define CHAOX_IMU_SMOKE_TEST    0u
/* IMU 冒烟测试电机开关：0u = 手转安全测（电机不转）；1u = 落地闭环 ±90° 实测 */
#define CHAOX_IMU_SMOKE_MOTOR 1u
#define TRIG_PORT GPIOB
#define TRIG_PIN  GPIO_PIN_15
#define LED_PORT  GPIOA
#define LED_PIN   GPIO_PIN_12
typedef enum
{
    MODE_TRACK_FORWARD = 0,
    MODE_TURN_AROUND,
    MODE_LOST_BACK, 
	MODE_STOP,
    MODE_FOLLOW,
    MODE_JUNCTION_STOP,   /* 识别路口后停车保持（LED 亮） */
    MODE_JUNCTION_TURN,   /* 原地转向 + 出口确认 */
    MODE_JUNCTION_FAILED, /* 转向超时未确认：安全停车并保持锁存（LED 亮） */
    MODE_JUNCTION_ADVANCE /* 停车后先直行对齐：把靠后的旋转轴心送到路口中心 */
}CarMode_t;

CarMode_t CarMode =MODE_TRACK_FORWARD;


/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

int16_t BaseSpeed = 400;
/* 后退基准速度 400 = 约 40% 占空比：实测低于 40% 电机起转不起来，会直接堵转 */
const int16_t back_Speed = 400;
uint8_t FindLineCnt = 0;
volatile uint32_t UpEdge = 0;
volatile uint32_t DownEdge = 0;
volatile float distance = 0;
volatile uint8_t UpEdgeValid = 0;
volatile uint8_t NewData = 0;
uint8_t distanceReady = 0; /* 首次测距完成标志 */
uint32_t ModeTick = 0;
uint32_t Mode_Back_Tick = 0;
/* 超声波测距与旧避障逻辑开关：0 = 关闭（默认，避免每 20 ms 忙等 15 us 并误翻转 PB15）；1 = 启用 */
#define CHAOX_ULTRASONIC_ENABLE 0u
/* 按键/跟随模式开关：板上 PE1 悬空且未装按键，实测会被随机电平当成"按下"而误切 MODE_FOLLOW 并刹死整车。
   0 = 完全禁用按键处理与 FOLLOW 切换（当前硬件正确值）；1 = 保留原行为（将来焊上按键再用）。 */
#define CHAOX_KEY_ENABLE 0
#if CHAOX_KEY_ENABLE
static uint8_t FollowFlag = 0;  // 0: 循迹, 1: 跟随
static uint8_t LastKeyState = 1; // 上次按键状态
#endif
uint32_t StartTick = 0;
uint32_t DistanceTick = 0;      /* 最近一次有效回波的时间戳，用于判定读数过期 */
#define DISTANCE_STALE_MS 300u   /* 超过这么久没有新回波即视为读数失效 */
int flag=0;
/* 上电冒烟自检开关：置 0 关闭自检 */
#define CHAOX_SMOKE_TEST 0
/* 左轮候选状态表测试开关（**临时排查用**，排查完置 0）：
   背景：左轮在"后退"路径上抱死不转（上电原地左转只剩右轮在动），怀疑是 PE11/PE14
   方向电平与 TIM1 CCR 的占空比极性组合不对，导致左轮刹死或滑行而不转。
   本开关把 7 组候选状态写进固件，上电后自动按表跑**无限循环**，用 LED 闪次数标步号，
   用户只需断电/上电即可复测，全程不用连电脑、不用 SWD 直驱寄存器。
   1 = 进入测试序列，一直循环到断电，主循环的 CarMode 状态机不执行；
   0 = 关闭，回到原来的五路循迹行为。排查完请置 0 重新编译。
   注意：测试期间只动左轮、右轮一直 Motor_Stop() 刹车，车会绕左轮蹭着走，请把车架起来。 */
#define CHAOX_LEFT_TEST 0
/* 上电一直原地左转测试开关（**临时**，量转弯半径 / 确认左轮能退用）：
   1 = 上电后左轮后退 + 右轮前进，等幅绕两轮中点持续原地左转，直到断电（主循环状态机不执行）；
   0 = 回到正常五路循迹行为。 */
#define CHAOX_BOOT_SPIN_TEST 0
/* 十字路口处理总开关：1 = 主循环里一旦锁存路口标志（≥3 路稳定黑连续 3 帧，十字/单侧 T）
   就按下面的流程停车→直行对齐轴心→原地转向→恢复循迹；0 = 关闭，忽略路口继续循迹。 */
#define CHAOX_CROSS_STOP 1
/* run timeout (ms): 0 = off; non-zero = force stop after that long since init */
#define CHAOX_RUN_TIMEOUT_MS 0u
/* tracking-mode max duration (ms): 0 = off; non-zero = force turn-around */
#define CHAOX_TURN_TIMEOUT_MS 0u
/* 起步/转向后免疫：从 CrossArmTick 起先不判路口，避免"车压在横带上上电/刚转完向还压着横带
   → 立刻又判路口"。至少经过 CHAOX_CROSS_REARM_DELAY_MS 且离开路口区域（瞬时 <3 路压黑），
   或经过 CHAOX_CROSS_ARM_MS 兜底后才武装路口判定。计时用相对 HAL_GetTick() 差值，
   不再用开机 uptime，避免开机超过该值后条件恒真、免疫失效。 */
#define CHAOX_CROSS_ARM_MS 3000u
#if (!CHAOX_ENC_SMOKE_TEST && !CHAOX_TRACK_SMOKE_TEST && !CHAOX_IMU_SMOKE_TEST && !CHAOX_MISSION_ENABLE)
static uint8_t CrossArmed = 0;
static uint32_t CrossArmTick = 0;    /* 武装计时起点（上电 / 退出转向时用 HAL_GetTick() 赋值） */
#endif

/* ---- 十字路口转弯参数（上车标定用；改完重编，常量都在 main.c 用户可调参数区） ---- */
/* 路口命中后停车保持时间 (ms)：先停稳并点亮 LED，约 400–500；期间不输出电机。 */
#define CHAOX_JUNCTION_STOP_MS 450u
/* 停车后、转向前的直行对齐时间 (ms)：底盘重心靠后时旋转轴心在车前传感器的后方，
   直接原地转 90° 会让车头传感器落到新车道线的左侧/右侧而丢线。先以 BaseSpeed 直行
   这段时间把旋转轴心送到路口中心，再原地转向。0 = 不对齐直接转。
   标定：转后中心线在车左 → 加大本值；在车右 → 减小本值。300 ms 为初值。 */
#define CHAOX_JUNCTION_ADVANCE_MS 300u
/* 转向方向：0 = 左转（默认），1 = 右转。只改这一个数即可切换左右转。
   左转 = 左轮后退 + 右轮前进；右转 = 左轮前进 + 右轮后退，均为原地旋转。 */
#define CHAOX_JUNCTION_TURN_DIR 0
/* 原地转向速度（PWM 入参，0..999）：400 = 实测起转门槛，取 450 留余量；卡住不转时加大。 */
#define CHAOX_JUNCTION_TURN_SPEED 450
/* 90° 原地转向名义时长 (ms)：用于决定确认窗口何时打开，不作为强制停车点；
   到最大时长仍无确认才停车锁存。架空实测到约 90° 的时间填这里。 */
#define CHAOX_JUNCTION_TURN_MS 900u
/* 退出确认窗口长度 (ms)：只在名义转向的最后这段时间（TURN_MS - 本值）打开中心线确认，
   避免转向刚开始/过早确认；确认前持续旋转，直到确认成功或到达最大时长。 */
#define CHAOX_JUNCTION_CONFIRM_WINDOW_MS 250u
/* 最大转向时长 (ms)：到期仍未确认则刹车并保持锁存（LED 亮、不恢复循迹）；必须 >= TURN_MS。 */
#define CHAOX_JUNCTION_TURN_MAX_MS 1400u
/* 退出确认连续帧数：中心线稳定压线且非多路黑连续这么多帧，才允许结束转向。 */
#define CHAOX_JUNCTION_CONFIRM_CNT 3u
/* 转向结束/超时后的短刹车时间 (ms)：避免电机正反转瞬间换向。 */
#define CHAOX_JUNCTION_BRAKE_MS 40u
/* 转向完成回循迹后，重新武装路口检测的最小相对延时 (ms)：防止同一路口残留横带立刻再次停车。 */
#define CHAOX_CROSS_REARM_DELAY_MS 600u
#if (CHAOX_JUNCTION_TURN_DIR != 0) && (CHAOX_JUNCTION_TURN_DIR != 1)
#error "CHAOX_JUNCTION_TURN_DIR must be 0 (left) or 1 (right)"
#endif
#if (CHAOX_JUNCTION_CONFIRM_WINDOW_MS > CHAOX_JUNCTION_TURN_MS)
#error "CHAOX_JUNCTION_CONFIRM_WINDOW_MS must not exceed CHAOX_JUNCTION_TURN_MS"
#endif
#if (CHAOX_JUNCTION_TURN_MAX_MS < CHAOX_JUNCTION_TURN_MS)
#error "CHAOX_JUNCTION_TURN_MAX_MS must be >= CHAOX_JUNCTION_TURN_MS"
#endif
#if (!CHAOX_ENC_SMOKE_TEST && !CHAOX_TRACK_SMOKE_TEST && !CHAOX_IMU_SMOKE_TEST && !CHAOX_MISSION_ENABLE)
static uint32_t JunctionStopTick = 0;    /* 进入路口停车状态的时刻 */
static uint32_t JunctionAdvanceTick = 0; /* 开始直行对齐的时刻 */
static uint32_t JunctionTurnTick = 0;    /* 开始原地转向的时刻 */
static uint8_t JunctionSpinActive = 0;   /* 1 = 正在原地旋转，直到出口确认或超时才停 */
static uint8_t JunctionConfirmCnt = 0;   /* 出口确认连续计数 */
#endif
/* 丢线后先保持最后方向继续前进的容忍时间：全白持续超过它才进 MODE_LOST_BACK 后退找线 */
#define CHAOX_LOST_FORWARD_MS 400u
#if (!CHAOX_ENC_SMOKE_TEST && !CHAOX_TRACK_SMOKE_TEST && !CHAOX_IMU_SMOKE_TEST && !CHAOX_MISSION_ENABLE)
static uint32_t LostForwardTick = 0;   /* 开始容忍计时的时刻 */
static uint8_t LostForwardActive = 0;  /* 1 = 正在容忍计时，用标志而不是 0 时间戳当哨兵 */
static uint32_t LastTrackTick = 0;     /* 上次执行 Track_Read() 的 ms 节拍，保证固定 1 ms 采样 */
#endif
#if (!CHAOX_ENC_SMOKE_TEST && !CHAOX_TRACK_SMOKE_TEST && !CHAOX_IMU_SMOKE_TEST && CHAOX_MISSION_ENABLE && CHAOX_SW1_TOGGLE_START)
#define SW1_PORT                GPIOE
#define SW1_PIN                 GPIO_PIN_1
#define SW1_DEBOUNCE_MS         30u
#define SW1_IDLE_LED_PERIOD_MS  500u

static uint8_t  s_mission_running   = 0u;
static uint8_t  s_sw1_raw           = 1u;
static uint8_t  s_sw1_stable        = 1u;
static uint32_t s_sw1_debounce_tick = 0u;
static uint32_t s_sw1_led_tick      = 0u;
static uint8_t  s_sw1_led_on        = 0u;
#endif
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if(htim->Instance != TIM15) return;

    if(htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1)
    {
        UpEdge = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
        UpEdgeValid = 1;
    }
    else if(htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2 && UpEdgeValid)
    {
        DownEdge = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);
        uint32_t pulse_width;
        if(DownEdge >= UpEdge)
            pulse_width = DownEdge - UpEdge;
        else
            pulse_width = 0xFFFF - UpEdge + DownEdge + 1;

        distance = pulse_width / 58.0f; // cm
        UpEdgeValid = 0;
        NewData = 1;
        DistanceTick = HAL_GetTick();     /* 记录回波时刻，供过期判定 */
        distanceReady = 1; /* 已收到有效回波 */
    }
}

#if CHAOX_ULTRASONIC_ENABLE
/* 超声波 TRIG 触发：每 20 ms 一次 */
void HC_SR04_NonBlocking(void)
{
    static uint32_t lastTrig = 0;
    uint32_t now = HAL_GetTick();
    if(now - lastTrig >= 20)
    {
        lastTrig = now;
        HAL_GPIO_WritePin(TRIG_PORT, TRIG_PIN, GPIO_PIN_SET);
        for(volatile int i=0;i<300;i++); /* 粗略延时约 15 us */
        HAL_GPIO_WritePin(TRIG_PORT, TRIG_PIN, GPIO_PIN_RESET);
    }
}

/* 非阻塞避障主循环控制 */
void Car_Control_NonBlocking(void)
{
    static uint32_t backStart = 0;
    static uint8_t backing = 0;

    if(!distanceReady) return; /* 未收到第一帧有效回波 */

    /* 近距触发倒车逻辑 */
    if(!backing && distance < 10.0f)
    {
        backing = 1;
        backStart = HAL_GetTick();
        Motor_Stop();
        LeftMotor_Back(back_Speed);
        RightMotor_Back(back_Speed);
    }

    /* 分段后退 + 停止 + 恢复前进 */
    if(backing)
    {
        uint32_t elapsed = HAL_GetTick() - backStart;

        if(elapsed < 200) /* 后退 200 ms */
        {
            LeftMotor_Back(back_Speed);
            RightMotor_Back(back_Speed);
        }
        else if(elapsed < 500) /* 停止 300 ms */
        {
            Motor_Stop();
        }
        else if(elapsed < 700) /* 前进 200 ms */
        {
            LeftMotor(BaseSpeed);
            RightMotor(BaseSpeed);
        }
        else
        {
            backing = 0; /* 倒车动作完成 */
        }
    }

    /* LED 距离指示 */
    if(distance >= 10.0f && distance <= 15.0f)
        HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);
    else
        HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);
}
#endif

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

#if CHAOX_LEFT_TEST
/* ---- 左轮候选状态表（临时排查用，见 CHAOX_LEFT_TEST 注释）----
   左轮驱动事实：PE9 = TIM1_CH1(INB/PWM)、PE13 = TIM1_CH3(INB/PWM)、
   PE11 = INA(普通 GPIO)、PE14 = INA(普通 GPIO)。TIM1 的 OCPolarity = HIGH、ARR = 999，
   所以 CCR/1000 就是该通道的高电平占比，中间没有引脚反相。
   pe11/pe14 是方向脚电平，ccr 同时写给 TIM1_CH1 与 TIM1_CH3。
   步 2 = 现有 LeftMotor_Back() 的实现（怀疑抱死）；步 3 = 只把占空比反相回来，
   若步 3 能后退就说明只需改 motor.c 里 LeftMotor_Back 的比较值极性。 */
static const struct
{
    uint8_t  pe11;   /* PE11 电平：1 = SET，0 = RESET */
    uint8_t  pe14;   /* PE14 电平：1 = SET，0 = RESET */
    uint16_t ccr;    /* TIM1_CH1 / TIM1_CH3 的比较值，ccr/1000 = 高电平占比 */
} kLeftTest[] =
{
    { 1, 1, 599 },   /* 步 1 基准：等价 LeftMotor(400)，应为前进 400 */
    { 0, 0, 400 },   /* 步 2 现有 LeftMotor_Back(400) 的写法，怀疑抱死 */
    { 0, 0, 599 },   /* 步 3 只把占空比反相回来（最关键的一步） */
    { 0, 1, 599 },   /* 步 4 一低一高 */
    { 1, 0, 599 },   /* 步 5 一高一低 */
    { 0, 1, 400 },   /* 步 6 同步 4 但更弱 */
    { 1, 0, 400 }    /* 步 7 同步 5 但更弱 */
};
#define CHAOX_LEFT_TEST_STEPS  (sizeof(kLeftTest) / sizeof(kLeftTest[0]))
#endif

#if (!CHAOX_ENC_SMOKE_TEST && !CHAOX_TRACK_SMOKE_TEST && !CHAOX_IMU_SMOKE_TEST && CHAOX_MISSION_ENABLE && CHAOX_SW1_TOGGLE_START)
static void Sw1_Log(const char *msg)
{
    uint32_t wait_start = HAL_GetTick();
    uint16_t len = 0u;

    while (msg[len] != '\0')
    {
        len++;
    }
    if (len == 0u)
    {
        return;
    }

    while (huart3.gState != HAL_UART_STATE_READY &&
           (uint32_t)(HAL_GetTick() - wait_start) < 20u)
    {
    }
    if (huart3.gState == HAL_UART_STATE_READY)
    {
        (void)HAL_UART_Transmit(&huart3, (uint8_t *)msg, len, 50u);
    }
}

static void Sw1_Init(void)
{
    char buf[32];
    uint32_t now = HAL_GetTick();
    uint8_t raw = (HAL_GPIO_ReadPin(SW1_PORT, SW1_PIN) == GPIO_PIN_SET) ? 1u : 0u;

    Motor_Stop();
    s_mission_running   = 0u;
    s_sw1_raw           = raw;
    s_sw1_stable        = raw;
    s_sw1_debounce_tick = now;
    s_sw1_led_tick      = now;
    s_sw1_led_on        = 0u;
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);

    (void)snprintf(buf, sizeof(buf), "[SW1] IDLE (PE1=%u)\r\n", (unsigned int)raw);
    Sw1_Log(buf);
}

static uint8_t Sw1_PollFallingEdge(uint32_t now)
{
    uint8_t raw = (HAL_GPIO_ReadPin(SW1_PORT, SW1_PIN) == GPIO_PIN_SET) ? 1u : 0u;

    if (raw != s_sw1_raw)
    {
        s_sw1_raw = raw;
        s_sw1_debounce_tick = now;
        return 0u;
    }

    if (raw != s_sw1_stable && (uint32_t)(now - s_sw1_debounce_tick) >= SW1_DEBOUNCE_MS)
    {
        uint8_t prev_stable = s_sw1_stable;
        s_sw1_stable = raw;
        if (prev_stable == 1u && s_sw1_stable == 0u)
        {
            return 1u;
        }
    }

    return 0u;
}
#endif

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM15_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_USART3_UART_Init();
  MX_I2C4_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */

  /* 启动 PWM 前先预置刹车态（方向脚全高 + CCR=PWM_MAX），消除上电反向满速毛刺 */
  Motor_Stop();
  HAL_TIM_Base_Start(&htim15);
  HAL_TIM_IC_Start_IT(&htim15, TIM_CHANNEL_1);
  HAL_TIM_IC_Start_IT(&htim15, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_3);

  HAL_TIM_PWM_Start(&htim2,TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim2,TIM_CHANNEL_3);
#if CHAOX_ENC_SMOKE_TEST
  Mission_EncSmokeTest_Init();
#elif CHAOX_TRACK_SMOKE_TEST
  Mission_TrackSmokeTest_Init();
#elif CHAOX_IMU_SMOKE_TEST
  Mission_ImuSmokeTest_Init(CHAOX_IMU_SMOKE_MOTOR);
#elif CHAOX_MISSION_ENABLE
#if CHAOX_SW1_TOGGLE_START
  Sw1_Init();
#else
  Mission_Init();
#endif
#else
/* ---- 上电极性诊断：6 段。顺序 1=左前100% 2=左前60% 3=左后60% 4=右前100% 5=右前60% 6=右后60% ---- */
#if CHAOX_SMOKE_TEST
    Motor_Stop();
    LeftMotor(0);
    RightMotor(0);
    HAL_Delay(200);

    /* 第 1 段：左轮 前进 100%（H:L 恒通、无 PWM） 0.4s —— 短促，避免满压过流 */
    LeftMotor(999);
    HAL_Delay(400);
    Motor_Stop();
    LeftMotor(0);
    HAL_Delay(800);

    /* 第 2 段：左轮 前进 60%（有 PWM，关断相为 H:H 刹车） 1.2s */
    LeftMotor(600);
    HAL_Delay(1200);
    Motor_Stop();
    LeftMotor(0);
    HAL_Delay(800);

    /* 第 3 段：左轮 后退 60%（关断相为 L:L 滑行） 1.2s */
    LeftMotor_Back(600);
    HAL_Delay(1200);
    Motor_Stop();
    LeftMotor(0);
    HAL_Delay(800);

    /* 第 4 段：右轮 前进 100% 0.4s */
    RightMotor(999);
    HAL_Delay(400);
    Motor_Stop();
    RightMotor(0);
    HAL_Delay(800);

    /* 第 5 段：右轮 前进 60% 1.2s */
    RightMotor(600);
    HAL_Delay(1200);
    Motor_Stop();
    RightMotor(0);
    HAL_Delay(800);

    /* 第 6 段：右轮 后退 60% 1.2s */
    RightMotor_Back(600);
    HAL_Delay(1200);
    Motor_Stop();
    RightMotor(0);
    HAL_Delay(800);

    CarMode = MODE_STOP;   /* 关键：否则进主循环立刻 40% 前进 */
    flag = 0;
#if CHAOX_KEY_ENABLE
    FollowFlag = 0;
#endif
#endif
#if CHAOX_KEY_ENABLE
    LastKeyState = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_1);   /* 上电按实际电平初始化，避免首轮被当作按下：PE1 上电实测为低 */
#endif
ModeTick = HAL_GetTick();
    StartTick = HAL_GetTick();
    CrossArmTick = HAL_GetTick();   /* 上电起始免疫以此刻为相对计时起点 */
    LastTrackTick = HAL_GetTick() - 1u; /* 进主循环首轮即可采样，之后固定每 1 ms 一次 */
#if CHAOX_BOOT_SPIN_TEST
    /* 上电原地左转测试（临时）：左轮后退 + 右轮前进，等幅 => 绕两轮中点左转，
       半径的理论下限是左右轮间距的一半。无限循环到断电，主循环状态机不执行。 */
    Motor_Stop();
    HAL_Delay(200);
    while (1) {
        LeftMotor_Back(BaseSpeed);
        RightMotor(BaseSpeed);
        HAL_Delay(10);
    }
#endif
#if CHAOX_LEFT_TEST
    /* ---- 左轮候选状态表测试（临时排查用）：无限循环，直到断电 ----
       右轮全程保持 Motor_Stop() 的刹车态（四脚全高 + 四 CCR = 999），只动左轮，
       所以车不会跑远，只会绕左轮蹭着走 —— 请把车架起来再上电。
       每一步的格式：
         1) 闪 LED 标号：亮 150 ms / 灭 250 ms，闪 n 次（n = 步号），再灭 700 ms；
         2) 施加该步状态并保持 3000 ms，期间 LED 常灭，方便看清电机动作；
         3) 刹车 1200 ms（Motor_Stop()），让下一次闪灯前轮子完全停住。 */
    Motor_Stop();
    HAL_Delay(1000);                 /* 先停 1 s，让用户知道测试开始了 */
    while (1)
    {
        uint32_t step;
        for (step = 0; step < CHAOX_LEFT_TEST_STEPS; step++)
        {
            uint32_t blink;
            /* 1) 闪 LED (step+1) 次标号 */
            for (blink = 0; blink <= step; blink++)
            {
                HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);
                HAL_Delay(150);
                HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);
                HAL_Delay(250);
            }
            HAL_Delay(700);          /* 闪完留白，分清"这一步"和"下一步" */

            /* 2) 施加该步状态：先刹车（右轮同时被刹死），再覆盖左轮四脚 */
            Motor_Stop();
            HAL_GPIO_WritePin(GPIOE, GPIO_PIN_11, kLeftTest[step].pe11 ? GPIO_PIN_SET : GPIO_PIN_RESET);
            HAL_GPIO_WritePin(GPIOE, GPIO_PIN_14, kLeftTest[step].pe14 ? GPIO_PIN_SET : GPIO_PIN_RESET);
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, kLeftTest[step].ccr);
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, kLeftTest[step].ccr);
            HAL_Delay(3000);

            /* 3) 刹车 1200 ms */
            Motor_Stop();
            HAL_Delay(1200);
        }
    }
#endif
#endif /* CHAOX_MISSION_ENABLE */
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
#if CHAOX_ENC_SMOKE_TEST
		Mission_EncSmokeTest_Step();
#elif CHAOX_TRACK_SMOKE_TEST
		Mission_TrackSmokeTest_Step();
#elif CHAOX_IMU_SMOKE_TEST
		Mission_ImuSmokeTest_Step();
#elif CHAOX_MISSION_ENABLE
#if CHAOX_SW1_TOGGLE_START
		{
			uint32_t now = HAL_GetTick();
			if (Sw1_PollFallingEdge(now) != 0u)
			{
				if (s_mission_running == 0u)
				{
					s_mission_running = 1u;
					Sw1_Log("[SW1] START\r\n");
					Mission_Init();
				}
				else
				{
					s_mission_running = 0u;
					Motor_Stop();
					s_sw1_led_tick = now;
					s_sw1_led_on = 0u;
					HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);
					Sw1_Log("[SW1] STOP\r\n");
				}
			}

			if (s_mission_running != 0u)
			{
				Mission_Step();
			}
			else
			{
				Motor_Stop();
				if ((uint32_t)(now - s_sw1_led_tick) >= SW1_IDLE_LED_PERIOD_MS)
				{
					s_sw1_led_tick = now;
					s_sw1_led_on = (s_sw1_led_on == 0u) ? 1u : 0u;
					HAL_GPIO_WritePin(LED_PORT, LED_PIN,
									  (s_sw1_led_on != 0u) ? GPIO_PIN_SET : GPIO_PIN_RESET);
				}
			}
		}
#else
		Mission_Step();
#endif
#else
#if CHAOX_ULTRASONIC_ENABLE
		HC_SR04_NonBlocking();
#endif
		uint32_t nowTick = HAL_GetTick();
		uint8_t trackSampleDue = 0u;
		if(nowTick != LastTrackTick)
		{
			LastTrackTick = nowTick;
			trackSampleDue = 1u;
		}
#if CHAOX_KEY_ENABLE
uint8_t keyState = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_1);
if(keyState == 0 && LastKeyState == 1)  // 检测按键下降沿
{
    FollowFlag = !FollowFlag;  	// 切换模式
    if(FollowFlag)
        CarMode = MODE_FOLLOW;
    else
    {
        Track_ResetState();
        PID_Reset();
        LostForwardActive = 0;
        LostForwardTick = 0;
        CarMode = MODE_TRACK_FORWARD;
    }
		flag=1;
}
LastKeyState = keyState;
#endif
if(CarMode != MODE_STOP&&flag==0)
{
    if(CHAOX_RUN_TIMEOUT_MS != 0u && HAL_GetTick() - StartTick >= CHAOX_RUN_TIMEOUT_MS)
    {
        CarMode = MODE_STOP;
    }
}
switch(CarMode)
{
	case MODE_TRACK_FORWARD:
{
    uint8_t trackUpdated = trackSampleDue ? Track_Read() : 0u;

#if CHAOX_CROSS_STOP
    /* 起步/转向后免疫期：还没武装前，丢弃任何路口判定。
       条件（相对 CrossArmTick 计时）：至少 CHAOX_CROSS_REARM_DELAY_MS，且车离开路口区域
       （瞬时 <3 路压黑）；或超过 CHAOX_CROSS_ARM_MS 兜底。 */
    if(!CrossArmed)
    {
        Track_ClearCrossFlag();
        uint32_t armElapsed = HAL_GetTick() - CrossArmTick;
        if(armElapsed >= CHAOX_CROSS_REARM_DELAY_MS &&
           (Track_IsJunctionPattern() == 0 || armElapsed >= CHAOX_CROSS_ARM_MS))
            CrossArmed = 1;
    }

    /* 十字路口：≥3 路稳定黑连续 3 帧（十字/单侧 T）即停车、点亮 LED，进入
       MODE_JUNCTION_STOP → MODE_JUNCTION_TURN 完成原地转向并恢复循迹。
       位置：Track_Read() 之后、任何 LeftMotor()/RightMotor() 之前，避免识别当轮再动一次。 */
    if(Track_CrossFlag)
    {
        Motor_Stop();
        HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);   /* LED 常亮 = 路口处理中 */
        CrossArmed = 0;                  /* 本次路口已消费；成功转向后再重新武装 */
        JunctionStopTick = HAL_GetTick();
        CarMode = MODE_JUNCTION_STOP;
        break;                           /* 本轮不再输出循迹电机 */
    }
#endif

	if(Lost_Flag==1)
	{
		/* 短暂全白：保持最后 Track_Error 继续前进；超时才进后退找线 */
		if(!LostForwardActive)
		{
			LostForwardTick = HAL_GetTick();
			LostForwardActive = 1;
		}
		else if(HAL_GetTick() - LostForwardTick >= CHAOX_LOST_FORWARD_MS)
		{
			LostForwardActive = 0;
			LostForwardTick = 0;
			CarMode = MODE_LOST_BACK;
			Mode_Back_Tick = HAL_GetTick();
			break;                  /* 本轮不再输出前进电机，下一轮交给 MODE_LOST_BACK */
		}
	}
	else
	{
		/* 重新看到线：清零计时，下次丢线重新计 */
		LostForwardActive = 0;
		LostForwardTick = 0;
	}

    if(trackUpdated)
    {
        float pid = PID_Calc((float)Track_Error);
        LeftMotor((int16_t)(BaseSpeed - pid));
        RightMotor((int16_t)(BaseSpeed + pid));
    }

    if(CHAOX_TURN_TIMEOUT_MS != 0u && HAL_GetTick()-ModeTick > CHAOX_TURN_TIMEOUT_MS)
    {
      CarMode = MODE_TURN_AROUND;
			ModeTick = HAL_GetTick();
    }

    break;
}

case MODE_LOST_BACK:
		/* 后退期间继续按 1 ms 节拍采样：重新看到线就立刻退出，不必干等超时。
		   原来只在前进态采样，全白时"后退→前进→又全白"会无限循环，车永远挪不动。 */
		if(trackSampleDue)
		{
			Track_Read();
			/* 倒车期间的采样不参与路口判定：倒车擦过横线不应把整车锁死 */
			Track_ClearCrossFlag();
		}

		if(Lost_Flag == 0)      /* 已重新看到线：立即回到循迹 */
		{
			Motor_Stop();
			HAL_Delay(40);      /* 倒车→正转之间保持 40 ms 刹车，避免 H 桥瞬间换向 */
			Track_ResetState();
			PID_Reset();
			LostForwardActive = 0;
			LostForwardTick = 0;
			FindLineCnt = 0;
			CarMode = MODE_TRACK_FORWARD;
			break;
		}
		if(LastDirection > 0)
{
    /* 左弯丢线（线在左）→ 后退时左后慢、右后快，车尾向右摆、车头向左找线（400 = 40% 起转门槛） */
    LeftMotor_Back(400);
    RightMotor_Back(650);
}
else if(LastDirection < 0)
{
    /* 右弯丢线（线在右）→ 后退时左后快、右后慢，车尾向左摆、车头向右找线（400 = 40% 起转门槛） */
    LeftMotor_Back(650);
    RightMotor_Back(400);
}
else
{
    LeftMotor_Back(400);
    RightMotor_Back(400);
}

    // 后退一小段时间（300 ms 电机还没真正挪动，放宽到 400 ms）
    if(HAL_GetTick() - Mode_Back_Tick > 400)
    {
        Motor_Stop();
        HAL_Delay(40);     /* 同上：倒车→正转之间保持 40 ms 刹车 */

        Track_ResetState();
        PID_Reset();
        LostForwardActive = 0;
        LostForwardTick = 0;
        FindLineCnt = 0;

        CarMode = MODE_TRACK_FORWARD;
    }
		break;
case MODE_TURN_AROUND:
{
    uint8_t trackUpdated = trackSampleDue ? Track_Read() : 0u;

    LeftMotor(600);
    RightMotor_Back(600);   

    /* ====== 稳定检测黑线（仅在 Track_Read() 返回有效帧时计数）====== */
    if(trackUpdated)
    {
        if(MiddleSensor == 0)
        {
            if(FindLineCnt < 0xFFU)
                FindLineCnt++;
        }
        else
        {
            FindLineCnt = 0;
        }
    }

    // ====== 找到连续稳定黑线 ======
    if(FindLineCnt >= 3 && HAL_GetTick() - ModeTick > 500)
    {
        Motor_Stop();
        HAL_Delay(80);
        Track_ResetState();
        PID_Reset();
        LostForwardActive = 0;
        LostForwardTick = 0;
        FindLineCnt = 0;
        CarMode = MODE_TRACK_FORWARD;
        ModeTick = HAL_GetTick();
        break;
    }

    // ====== 防卡死机制（必须）======
    if(HAL_GetTick() - ModeTick > 5000)
    {
        Motor_Stop();
        Track_ResetState();
        PID_Reset();
        LostForwardActive = 0;
        LostForwardTick = 0;
        FindLineCnt = 0;
        CarMode = MODE_TRACK_FORWARD;
        ModeTick = HAL_GetTick();
    }

    break;
}

case MODE_JUNCTION_STOP:
{
    /* 路口命中后停车保持：先 Motor_Stop() 停稳并保持 LED 常亮，等 CHAOX_JUNCTION_STOP_MS 后进入直行对齐。
       期间继续按 1 ms 节拍 Track_Read() 保持滤波历史连续，但路口标志每轮清掉，避免残留。 */
    Motor_Stop();
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);
    if(trackSampleDue)
    {
        Track_Read();
        Track_ClearCrossFlag();
    }

    if(HAL_GetTick() - JunctionStopTick >= CHAOX_JUNCTION_STOP_MS)
    {
#if (CHAOX_JUNCTION_ADVANCE_MS == 0u)
        /* 不做直行对齐：直接开始原地转向，避免多余停顿 */
        JunctionTurnTick = HAL_GetTick();
        JunctionSpinActive = 1;
        JunctionConfirmCnt = 0;
        LostForwardActive = 0;
        LostForwardTick = 0;
        FindLineCnt = 0;
        CarMode = MODE_JUNCTION_TURN;
#else
        /* 停车结束：先直行一段做轴心对齐，再进入原地转向 */
        JunctionAdvanceTick = HAL_GetTick();
        CarMode = MODE_JUNCTION_ADVANCE;
#endif
    }
    break;
}

case MODE_JUNCTION_ADVANCE:
{
    /* 停车后直行对齐：让旋转轴心靠近路口中心，转向后中心探头才落得到新车道线上。
       期间不判路口、不进丢线逻辑；时间到先刹车，再开始原地转向。 */
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);
    if(trackSampleDue)
    {
        Track_Read();
        Track_ClearCrossFlag();
    }

    if(HAL_GetTick() - JunctionAdvanceTick >= CHAOX_JUNCTION_ADVANCE_MS)
    {
        Motor_Stop();
        HAL_Delay(CHAOX_JUNCTION_BRAKE_MS);
        /* 转向开始：复位出口确认与历史计时，转向期间不进入丢线后退逻辑 */
        JunctionTurnTick = HAL_GetTick();
        JunctionSpinActive = 1;
        JunctionConfirmCnt = 0;
        LostForwardActive = 0;
        LostForwardTick = 0;
        FindLineCnt = 0;
        CarMode = MODE_JUNCTION_TURN;
    }
    else
    {
        LeftMotor(BaseSpeed);
        RightMotor(BaseSpeed);
    }
    break;
}

case MODE_JUNCTION_TURN:
{
    uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - JunctionTurnTick;
    uint8_t confirmWindowOpen;
    uint8_t trackUpdated = trackSampleDue ? Track_Read() : 0u;

    /* 转向期间继续按 1 ms 节拍采样（保持滤波历史），并始终清掉路口标志：原地旋转扫过横带不能再次锁存 */
    if(trackSampleDue)
        Track_ClearCrossFlag();

    /* 原地旋转阶段：以受控速度一侧后退、一侧前进。
       名义时长只用于打开确认窗口，未确认时继续转，避免转速偏慢就必然失败。 */
    if(JunctionSpinActive)
    {
#if (CHAOX_JUNCTION_TURN_DIR == 0)
        LeftMotor_Back(CHAOX_JUNCTION_TURN_SPEED);
        RightMotor(CHAOX_JUNCTION_TURN_SPEED);
#else
        LeftMotor(CHAOX_JUNCTION_TURN_SPEED);
        RightMotor_Back(CHAOX_JUNCTION_TURN_SPEED);
#endif
    }

    /* 出口确认窗口：名义转向的最后 CHAOX_JUNCTION_CONFIRM_WINDOW_MS 才打开，持续到最大时长。
       要求中心线稳定压线（MiddleSensor == 0，滤波后）且当前中心仍压线（Track_ReadMiddleSensor() == 0，
       防滤波旧值滞留）、瞬时非多路黑，仅在 Track_Read() 返回有效帧时累计，连续 CHAOX_JUNCTION_CONFIRM_CNT 帧。 */
    confirmWindowOpen = (elapsed >= (CHAOX_JUNCTION_TURN_MS - CHAOX_JUNCTION_CONFIRM_WINDOW_MS)) ? 1u : 0u;
    if(trackUpdated)
    {
        if(confirmWindowOpen && MiddleSensor == 0 && Track_ReadMiddleSensor() == 0 &&
           Track_IsJunctionPattern() == 0)
        {
            if(JunctionConfirmCnt < 0xFFU)
                JunctionConfirmCnt++;
        }
        else
        {
            JunctionConfirmCnt = 0;
        }
    }

    if(JunctionConfirmCnt >= CHAOX_JUNCTION_CONFIRM_CNT)
    {
        /* 已落回另一条车道：立即停止并短刹车，复位路口锁存/计时与循迹/PID 状态后回到循迹 */
        Motor_Stop();
        HAL_Delay(CHAOX_JUNCTION_BRAKE_MS);
        JunctionSpinActive = 0;
        JunctionConfirmCnt = 0;
        Track_ResetState();
        PID_Reset();
        CrossArmed = 0;                 /* 重新进入免疫，CrossArmTick 用相对时间重新起算 */
        CrossArmTick = HAL_GetTick();
        LostForwardActive = 0;
        LostForwardTick = 0;
        FindLineCnt = 0;
        ModeTick = HAL_GetTick();
        HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);
        CarMode = MODE_TRACK_FORWARD;
        break;
    }

    if(elapsed >= CHAOX_JUNCTION_TURN_MAX_MS)
    {
        /* 超时仍无确认：安全停车并保持锁存（LED 亮），不恢复循迹、不盲走 */
        Motor_Stop();
        HAL_Delay(CHAOX_JUNCTION_BRAKE_MS);
        JunctionSpinActive = 0;
        JunctionConfirmCnt = 0;
        HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);
        CarMode = MODE_JUNCTION_FAILED;
    }
    break;
}

case MODE_JUNCTION_FAILED:
{
    /* 转向未能确认：保持刹车与 LED 常亮，只能断电/复位。不自动解锁，避免原地转偏后全白就"盲走" */
    Motor_Stop();
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);
    break;
}
		
		case MODE_FOLLOW:

    if(!distanceReady || distance <= 0.0f ||
       (HAL_GetTick() - DistanceTick) > DISTANCE_STALE_MS)   /* 读数过期：宁可停车，绝不后退 */
    {
        Motor_Stop();
    }
    else if(distance > 15)
    {
        LeftMotor(180);
        RightMotor(180);
    }
    else if(distance < 10)
    {
        LeftMotor_Back(180);
        RightMotor_Back(180);
    }
    else
    {
        Motor_Stop();
    }

break;
		case MODE_STOP:

    LeftMotor(0);
    RightMotor(0);

break;
}
#endif /* CHAOX_MISSION_ENABLE */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */


/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
