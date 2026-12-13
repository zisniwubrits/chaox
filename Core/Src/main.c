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
const int16_t back_Speed = 200;
uint8_t FindLineCnt = 0;
volatile uint32_t UpEdge = 0;
volatile uint32_t DownEdge = 0;
volatile float distance = 0;
volatile uint8_t UpEdgeValid = 0;
volatile uint8_t NewData = 0;
uint8_t distanceReady = 0; // �״β���־
uint32_t ModeTick = 0;
uint32_t Mode_Back_Tick = 0;
static uint8_t FollowFlag = 0;  // 0: 循迹, 1: 跟随
static uint8_t LastKeyState = 1; // 上次按键状态
uint32_t StartTick = 0;
uint32_t DistanceTick = 0;      /* 最近一次有效回波的时间戳，用于判定读数过期 */
#define DISTANCE_STALE_MS 300u   /* 超过这么久没有新回波即视为读数失效 */
int flag=0;
/* 上电冒烟自检开关：置 0 关闭自检 */
#define CHAOX_SMOKE_TEST 0
/* 上电原地左转测试开关（临时，给用户上车量最小转弯半径 + 验证电机能往一边转）：
   1 = 上电后一直原地左转圈直到断电，不设超时/圈数，主循环的 CarMode 状态机不执行；
   0 = 关闭，回到原来的五路循迹行为。量完半径请置 0 重新编译。 */
#define CHAOX_BOOT_SPIN_TEST 1
/* run timeout (ms): 0 = off; non-zero = force stop after that long since init */
#define CHAOX_RUN_TIMEOUT_MS 0u
/* tracking-mode max duration (ms): 0 = off; non-zero = force turn-around */
#define CHAOX_TURN_TIMEOUT_MS 0u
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
    FollowFlag = 0;
#endif
    LastKeyState = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_1);   /* 上电按实际电平初始化，避免首轮被当作按下：PE1 上电实测为低 */
ModeTick = HAL_GetTick();
    StartTick = HAL_GetTick();
#if CHAOX_BOOT_SPIN_TEST
    /* ---- 上电原地左转测试（临时）：一直左转圈，直到断电 ----
       左轮反转 / 右轮正转、等幅 => 两轮反向，绕车体中心逆时针（左转）原地转，
       转弯半径 ≈ 轮距/2，是最小的"原地转圈"形态。
       先把车停住再起转（Motor_Stop 是唯一的正确停车方式），不依赖 CHAOX_SMOKE_TEST 打开。
       量完半径把 CHAOX_BOOT_SPIN_TEST 置 0 即可回到五路循迹。 */
    Motor_Stop();
    HAL_Delay(200);
    while (1)
    {
        LeftMotor_Back(BaseSpeed);   /* PE11/PE14 拉低 = 左轮后退 */
        RightMotor(BaseSpeed);       /* PA5/PB11 拉高 = 右轮前进 */
        HAL_Delay(10);               /* 10 ms 重写一次，兼作循环节奏 */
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
	if(Lost_Flag==1)
{
	
	CarMode=MODE_LOST_BACK;
	Mode_Back_Tick=HAL_GetTick();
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
		if(LastDirection < 0)
{
    // 左弯丢线 → 后退时向左修
    LeftMotor_Back(200);
    RightMotor_Back(500);
}
else if(LastDirection > 0)
{
    // 右弯丢线 → 后退时向右修
    LeftMotor_Back(500);
    RightMotor_Back(200);
}
else
{
    LeftMotor_Back(240);
    RightMotor_Back(240);
}

    // 后退一小段时间
    if(HAL_GetTick() - Mode_Back_Tick > 300)
    {
        Motor_Stop();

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
