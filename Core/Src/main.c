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
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "motor.h"
#include "PID.h"
#include "track.h"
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
    MODE_FOLLOW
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
uint8_t distanceReady = 0; // �״β���־
uint32_t ModeTick = 0;
uint32_t Mode_Back_Tick = 0;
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
/* 十字路口识别停车开关：1 = 主循环里一旦锁存路口标志（≥3 路稳定黑连续 3 帧，十字/单侧 T）
   就 Motor_Stop() 并锁死；0 = 关闭，忽略路口继续循迹。 */
#define CHAOX_CROSS_STOP 1
/* run timeout (ms): 0 = off; non-zero = force stop after that long since init */
#define CHAOX_RUN_TIMEOUT_MS 0u
/* tracking-mode max duration (ms): 0 = off; non-zero = force turn-around */
#define CHAOX_TURN_TIMEOUT_MS 0u
/* 起步免疫：复位/上电后先不判路口，避免"车压在横带上上电 → 立刻判路口 → 永久锁死起不来"。
   离开路口区域（瞬时 <3 路压黑，或超过 CHAOX_CROSS_ARM_MS 兜底）后才武装路口判定。 */
#define CHAOX_CROSS_ARM_MS 3000u
static uint8_t CrossArmed = 0;
/* 抬车解锁：路口锁存后，五路全白（把车抬离地面/横带）连续保持足够次数即解除锁存，不必复位。
   现场实测（2026-12-14）：路口停下后按 SW1 前后状态完全没变，SW1 不是复位键，PE1–PE4 也无按键，
   所以"停机后重启继续走"不成立；抬车让五路全白是唯一可靠的"继续"手段。 */
#define CHAOX_CROSS_UNLATCH_CNT 20u      /* 20 次 × 20 ms 主循环 ≈ 400 ms 全白 */
static uint8_t WhiteHoldCnt = 0;
/* 丢线后先保持最后方向继续前进的容忍时间：全白持续超过它才进 MODE_LOST_BACK 后退找线 */
#define CHAOX_LOST_FORWARD_MS 400u
static uint32_t LostForwardTick = 0;   /* 开始容忍计时的时刻 */
static uint8_t LostForwardActive = 0;  /* 1 = 正在容忍计时，用标志而不是 0 时间戳当哨兵 */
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
        distanceReady = 1; // ���յ���Ч���
    }
}

/* ������TRIG������ÿ20msһ�� */
void HC_SR04_NonBlocking(void)
{
    static uint32_t lastTrig = 0;
    uint32_t now = HAL_GetTick();
    if(now - lastTrig >= 20)
    {
        lastTrig = now;
        HAL_GPIO_WritePin(TRIG_PORT, TRIG_PIN, GPIO_PIN_SET);
        for(volatile int i=0;i<300;i++); // ��΢��ʱԼ15us
        HAL_GPIO_WritePin(TRIG_PORT, TRIG_PIN, GPIO_PIN_RESET);
    }
}

/* ��������ѭ������ */
void Car_Control_NonBlocking(void)
{
    static uint32_t backStart = 0;
    static uint8_t backing = 0;

    if(!distanceReady) return; // δ�յ���һ����Ч���

    // ���������߼�
    if(!backing && distance < 10.0f)
    {
	
        backing = 1;
        backStart = HAL_GetTick();
        Motor_Stop();
        LeftMotor_Back(back_Speed);
        RightMotor_Back(back_Speed);
    }

    // ƽ������ + �ָ�ǰ��
    if(backing)
    {
        uint32_t elapsed = HAL_GetTick() - backStart;

        if(elapsed < 200) // ����200ms
        {
            LeftMotor_Back(back_Speed);
            RightMotor_Back(back_Speed);
        }
        else if(elapsed < 500) // 停止300ms
        {
            Motor_Stop();
        }
        else if(elapsed < 700) // ǰ��200ms
        {
            LeftMotor(BaseSpeed);
            RightMotor(BaseSpeed);
        }
        else
        {
            backing = 0; // ���˶������
        }
    }

    // LED����
    if(distance >= 10.0f && distance <= 15.0f)
        HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);
    else
        HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);
}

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
  /* USER CODE BEGIN 2 */

  HAL_TIM_Base_Start(&htim15);
  HAL_TIM_IC_Start_IT(&htim15, TIM_CHANNEL_1);
  HAL_TIM_IC_Start_IT(&htim15, TIM_CHANNEL_2);
HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1);
HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_3);

HAL_TIM_PWM_Start(&htim2,TIM_CHANNEL_2);
HAL_TIM_PWM_Start(&htim2,TIM_CHANNEL_3);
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
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		HC_SR04_NonBlocking();
		float pid = PID_Calc(Track_Error);
#if CHAOX_KEY_ENABLE
uint8_t keyState = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_1);
if(keyState == 0 && LastKeyState == 1)  // 检测按键下降沿
{
    FollowFlag = !FollowFlag;  	// 切换模
    if(FollowFlag)
        CarMode = MODE_FOLLOW;
    else
        CarMode = MODE_TRACK_FORWARD;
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

    Track_Read();

#if CHAOX_CROSS_STOP
    /* 起步免疫期：还没武装前，丢弃任何路口判定，直到车离开路口区域（瞬时 <3 路压黑）或超时兜底 */
    if(!CrossArmed)
    {
        Track_ClearCrossFlag();
        if(Track_IsJunctionPattern() == 0 || (HAL_GetTick() - StartTick) > CHAOX_CROSS_ARM_MS)
            CrossArmed = 1;
    }

    /* 十字路口停车（锁死）：≥3 路稳定黑连续 3 帧（十字/单侧 T）即 Motor_Stop() 并点亮 LED，此后不再执行任何运动输出。
       解锁出口只有两条：本处"抬车（五路全白持续 ≈400 ms）"自动解锁，或断电/复位。
       位置：Track_Read() 之后、任何 LeftMotor()/RightMotor() 之前，避免识别当轮再动一次。
       continue 的目标是外层 while(1)（switch 不是循环）。 */
    if(Track_CrossFlag)
    {
        Motor_Stop();
        HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);   /* LED 常亮 = 停在路口 */

        /* 抬车解锁：五路全白持续 CHAOX_CROSS_UNLATCH_CNT 次就恢复循迹。
           抬车不足 400 ms 就放回线上 => 计数清零，仍保持锁存（防误触）。 */
        if(Track_IsAllWhite())
        {
            if(WhiteHoldCnt < 0xFF)
                WhiteHoldCnt++;

            if(WhiteHoldCnt >= CHAOX_CROSS_UNLATCH_CNT)
            {
                Track_ClearCrossFlag();
                CrossArmed = 0;          /* 重新进入起步免疫：放回线上时不会立刻又被判路口 */
                WhiteHoldCnt = 0;
                HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);   /* 灭灯 = 已解锁 */
                CarMode = MODE_TRACK_FORWARD;
            }
        }
        else
        {
            WhiteHoldCnt = 0;            /* 一旦有一路压黑，重新计时 */
        }

        HAL_Delay(20);                   /* ≈50 Hz，够判断又不忙等；与上面的计数时基一致 */
        continue;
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
    LeftMotor(BaseSpeed - pid);
    RightMotor(BaseSpeed + pid);

    if(CHAOX_TURN_TIMEOUT_MS != 0u && HAL_GetTick()-ModeTick > CHAOX_TURN_TIMEOUT_MS)
    {
      CarMode = MODE_TURN_AROUND;
			ModeTick = HAL_GetTick();
    }

break;

case MODE_LOST_BACK:
		/* 后退期间继续采样：重新看到线就立刻退出，不必干等超时。
		   原来只在前进态采样，全白时"后退→前进→又全白"会无限循环，车永远挪不动。 */
		Track_Read();
		/* 倒车期间的采样不参与路口判定：倒车擦过横线不应把整车锁死 */
		Track_ClearCrossFlag();

		if(Lost_Flag == 0)      /* 已重新看到线：立即回到循迹 */
		{
			Motor_Stop();
			HAL_Delay(40);      /* 倒车→正转之间保持 40 ms 刹车，避免 H 桥瞬间换向 */
			FindLineCnt = 0;
			CarMode = MODE_TRACK_FORWARD;
			break;
		}
		if(LastDirection < 0)
{
    // 左弯丢线 → 后退时向左修（左慢右快；400 = 40% 是起转门槛，低于它会堵转）
    LeftMotor_Back(400);
    RightMotor_Back(650);
}
else if(LastDirection > 0)
{
    // 右弯丢线 → 后退时向右修（右慢左快；400 = 40% 是起转门槛，低于它会堵转）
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

        Lost_Flag = 0;     // 清标志
        FindLineCnt = 0;   // 清计数

        CarMode = MODE_TRACK_FORWARD;
    }
		break;
case MODE_TURN_AROUND:

    LeftMotor(600);
    RightMotor_Back(600);   

    Track_Read();

    // ====== 稳定检测黑线 ======
    if(MiddleSensor == 0)
        FindLineCnt++;
    else
        FindLineCnt = 0;

    // ====== 找到连续稳定黑线 ======
    if(FindLineCnt >= 3&&HAL_GetTick() - ModeTick > 500)
    {
        Motor_Stop();
        HAL_Delay(80);

        CarMode = MODE_TRACK_FORWARD;
        ModeTick = HAL_GetTick();
    }

    // ====== 防卡死机制（必须）======
    if(HAL_GetTick() - ModeTick > 5000)
    {
        Motor_Stop();
        CarMode = MODE_TRACK_FORWARD;
        ModeTick = HAL_GetTick();
    }

break;
		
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
