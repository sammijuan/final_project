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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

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
I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef hlpuart1;

TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim6;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM3_Init(void);
static void MX_LPUART1_UART_Init(void);
static void MX_TIM6_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* =====================================
   系統參數
   ===================================== */

#define MPU_ADDR (0x68 << 1)
#define RX_SIZE 128

float slow_threshold = 30.0f;
float fast_threshold = 100.0f;
float hit_threshold = 1.8f;

uint32_t breath_period = 3000;
uint32_t slow_duty = 75;

uint32_t motion_tick = 0;

float gyro = 0;
float gyro_smooth = 0;
float accel = 0;
float prev_accel = 0;
float delta_accel = 0;

uint8_t first_sample = 1;
uint8_t mpu_ok = 0;
uint8_t saber_on = 0;
uint8_t hit_armed = 1;

uint32_t duty = 0;
uint32_t fade_duty = 0;
uint32_t state_start = 0;
uint32_t hit_end = 0;

/* =====================================
   光劍狀態
   ===================================== */

typedef enum
{
    SABER_OFF,
    SABER_STARTING,
    SABER_IDLE,
    SABER_SLOW,
    SABER_FAST,
    SABER_HIT,
    SABER_STOPPING

} SaberState;

SaberState state = SABER_OFF;

/* =====================================
   中斷旗標
   ===================================== */

volatile uint8_t sample_due = 0;
volatile uint8_t button_event = 0;

volatile uint32_t last_button = 0;

/* =====================================
   UART Ring Buffer
   ===================================== */

uint8_t rx_byte;

volatile uint8_t rx_buffer[RX_SIZE];

volatile uint16_t rx_head = 0;
volatile uint16_t rx_tail = 0;

volatile uint8_t rx_overflow = 0;

char command[80];

uint16_t cmd_index = 0;
uint8_t cmd_discard = 0;

/* =====================================
   UART 傳送
   ===================================== */

void UART_Send(const char *msg)
{
    HAL_UART_Transmit(
        &hlpuart1,
        (uint8_t *)msg,
        strlen(msg),
        100
    );
}

/* =====================================
   PWM LED 亮度
   ===================================== */

void LED_Set(uint32_t value)
{
    if (value > 100)
        value = 100;

    duty = value;

    uint32_t period =
        __HAL_TIM_GET_AUTORELOAD(&htim3) + 1;

    __HAL_TIM_SET_COMPARE(
        &htim3,
        TIM_CHANNEL_1,
        period * value / 100
    );
}

/* =====================================
   MPU6050 寫入
   ===================================== */

HAL_StatusTypeDef MPU_Write(
    uint8_t reg,
    uint8_t value
)
{
    return HAL_I2C_Mem_Write(
        &hi2c1,
        MPU_ADDR,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        &value,
        1,
        20
    );
}

/* =====================================
   MPU6050 初始化
   ===================================== */

uint8_t MPU_Init(void)
{
    uint8_t who = 0;

    if (HAL_I2C_Mem_Read(
        &hi2c1,
        MPU_ADDR,
        0x75,
        I2C_MEMADD_SIZE_8BIT,
        &who,
        1,
        20
    ) != HAL_OK)
        return 0;

    if (who != 0x68)
        return 0;

    /* 喚醒感測器 */

    if (MPU_Write(0x6B, 0x01) != HAL_OK)
        return 0;

    HAL_Delay(100);

    /* 數位低通濾波 */

    if (MPU_Write(0x1A, 0x03) != HAL_OK)
        return 0;

    /* 陀螺儀 +/-500 deg/s */

    if (MPU_Write(0x1B, 0x08) != HAL_OK)
        return 0;

    /* 加速度計 +/-4g */

    if (MPU_Write(0x1C, 0x08) != HAL_OK)
        return 0;

    return 1;
}

/* =====================================
   MPU6050 六軸資料讀取
   ===================================== */

uint8_t MPU_Read(void)
{
    uint8_t data[14];

    if (HAL_I2C_Mem_Read(
        &hi2c1,
        MPU_ADDR,
        0x3B,
        I2C_MEMADD_SIZE_8BIT,
        data,
        14,
        10
    ) != HAL_OK)
    {
        first_sample = 1;
        return 0;
    }

    int16_t rax =
        (int16_t)((data[0] << 8) | data[1]);

    int16_t ray =
        (int16_t)((data[2] << 8) | data[3]);

    int16_t raz =
        (int16_t)((data[4] << 8) | data[5]);

    int16_t rgx =
        (int16_t)((data[8] << 8) | data[9]);

    int16_t rgy =
        (int16_t)((data[10] << 8) | data[11]);

    int16_t rgz =
        (int16_t)((data[12] << 8) | data[13]);

    float ax = rax / 8192.0f;
    float ay = ray / 8192.0f;
    float az = raz / 8192.0f;

    float gx = rgx / 65.5f;
    float gy = rgy / 65.5f;
    float gz = rgz / 65.5f;

    gyro = sqrtf(
        gx * gx +
        gy * gy +
        gz * gz
    );

    accel = sqrtf(
        ax * ax +
        ay * ay +
        az * az
    );

    if (first_sample)
    {
        gyro_smooth = gyro;
        prev_accel = accel;
        delta_accel = 0;
        first_sample = 0;
    }
    else
    {
    	gyro_smooth =
    	    0.65f * gyro_smooth +
    	    0.35f * gyro;

        delta_accel =
            fabsf(accel - prev_accel);

        prev_accel = accel;
    }

    return 1;
}

/* =====================================
   狀態切換
   ===================================== */

void Set_State(SaberState new_state)
{
    if (state != new_state)
    {
        state = new_state;
        state_start = HAL_GetTick();
    }
}

const char *State_Name(void)
{
    switch (state)
    {
        case SABER_OFF:
            return "OFF";

        case SABER_STARTING:
            return "STARTING";

        case SABER_IDLE:
            return "IDLE";

        case SABER_SLOW:
            return "SLOW";

        case SABER_FAST:
            return "FAST";

        case SABER_HIT:
            return "HIT";

        case SABER_STOPPING:
            return "STOPPING";

        default:
            return "UNKNOWN";
    }
}

/* =====================================
   啟動光劍
   ===================================== */

void Saber_Start(void)
{
    if (saber_on)
        return;

    saber_on = 1;
    first_sample = 1;
    hit_armed = 1;

    fade_duty = duty;

    hit_end = HAL_GetTick() - 350;

    Set_State(SABER_STARTING);

    HAL_GPIO_WritePin(
        GPIOA,
        GPIO_PIN_5,
        GPIO_PIN_SET
    );

    UART_Send("SABER ON\r\n");
}

/* =====================================
   關閉光劍
   ===================================== */

void Saber_Stop(void)
{
    if (!saber_on)
        return;

    saber_on = 0;
    fade_duty = duty;

    Set_State(SABER_STOPPING);

    UART_Send("SABER OFF\r\n");
}

/* =====================================
   動作辨識
   ===================================== */

void Motion_Detect(uint32_t now)
{
    if (!saber_on ||
        state == SABER_STARTING ||
        state == SABER_HIT)
    {
        return;
    }

    /* 撞擊重新啟用 */

    if (delta_accel < hit_threshold * 0.5f)
    {
        hit_armed = 1;
    }

    /* 撞擊判斷 */

    if (hit_armed &&
        delta_accel >= hit_threshold &&
        now - hit_end >= 350)
    {
        hit_armed = 0;

        Set_State(SABER_HIT);

        UART_Send("EVENT HIT\r\n");

        return;
    }

    /* 快速揮動 */

    if (gyro_smooth >= fast_threshold)
    {
        motion_tick = now;

        Set_State(SABER_FAST);
    }

    /* 慢速揮動 */

    else if (gyro_smooth >= slow_threshold)
    {
        if (state != SABER_FAST ||
            now - motion_tick >= 500)
        {
            motion_tick = now;

            Set_State(SABER_SLOW);
        }
    }

    /* 停止揮動後維持亮度500ms */

    else
    {
        if (now - motion_tick >= 500)
        {
            Set_State(SABER_IDLE);
        }
    }
}
/* =====================================
   呼吸燈
   ===================================== */

void LED_Breath(uint32_t now)
{
    uint32_t half = breath_period / 2;

    uint32_t t =
        (now - state_start) % breath_period;

    if (t < half)
    {
        LED_Set(
            25 - 20 * t / half
        );
    }
    else
    {
        LED_Set(
            5 + 20 * (t - half)
            / (breath_period - half)
        );
    }
}

/* =====================================
   LED 燈效狀態機
   ===================================== */

void LED_Process(uint32_t now)
{
    uint32_t elapsed = now - state_start;

    switch (state)
    {
        case SABER_OFF:

            LED_Set(0);

            break;

        /* 開機漸亮500ms */

        case SABER_STARTING:

            if (elapsed >= 500)
            {
                LED_Set(100);

                Set_State(SABER_IDLE);
            }
            else
            {
                LED_Set(
                    fade_duty +
                    (100 - fade_duty)
                    * elapsed / 500
                );
            }

            break;

        /* 靜止呼吸燈 */

        case SABER_IDLE:

            LED_Breath(now);

            break;

        /* 慢速揮動 */

        case SABER_SLOW:

            LED_Set(slow_duty);

            break;

        /* 快速揮動 */

        case SABER_FAST:

            LED_Set(100);

            break;

        /* 撞擊閃爍三次 */

        case SABER_HIT:

            if (elapsed >= 600)
            {
                hit_end = now;

                Set_State(SABER_IDLE);

                LED_Set(100);
            }
            else
            {
                if ((elapsed / 100) % 2 == 0)
                {
                    LED_Set(100);
                }
                else
                {
                    LED_Set(0);
                }
            }

            break;

        /* 關機漸暗500ms */

        case SABER_STOPPING:

            if (elapsed >= 500)
            {
                LED_Set(0);

                Set_State(SABER_OFF);

                HAL_GPIO_WritePin(
                    GPIOA,
                    GPIO_PIN_5,
                    GPIO_PIN_RESET
                );
            }
            else
            {
                LED_Set(
                    fade_duty -
                    fade_duty * elapsed / 500
                );
            }

            break;
    }
}

/* =====================================
   UART 狀態顯示
   ===================================== */

void Print_Status(void)
{
    char msg[160];

    snprintf(
        msg,
        sizeof(msg),
        "STATE=%s GYRO=%ld "
        "ACC=%ldmg DELTA=%ldmg "
        "PWM=%lu%% MPU=%s\r\n",
        State_Name(),
        (long)gyro_smooth,
        (long)(accel * 1000),
        (long)(delta_accel * 1000),
        (unsigned long)duty,
        mpu_ok ? "OK" : "ERROR"
    );

    UART_Send(msg);
}

/* =====================================
   UART 指令控制
   ===================================== */

void Process_Command(char *cmd)
{
    char *end;
    float value;

    if (strcmp(cmd, "START") == 0)
    {
        Saber_Start();
        return;
    }

    if (strcmp(cmd, "STOP") == 0)
    {
        Saber_Stop();
        return;
    }

    if (strcmp(cmd, "STATUS") == 0)
    {
        Print_Status();
        return;
    }

    if (strcmp(cmd, "TEST HIT") == 0)
    {
        if (saber_on)
        {
            state = SABER_HIT;
            state_start = HAL_GetTick();

            UART_Send("OK HIT\r\n");
        }
        else
        {
            UART_Send("START FIRST\r\n");
        }

        return;
    }

    if (strncmp(cmd, "SET SLOW ", 9) == 0)
    {
        value = strtof(cmd + 9, &end);

        if (end != cmd + 9 &&
            *end == '\0' &&
            value >= 5 &&
            value < fast_threshold)
        {
            slow_threshold = value;

            UART_Send("OK SLOW\r\n");
            return;
        }
    }

    else if (strncmp(cmd, "SET FAST ", 9) == 0)
    {
        value = strtof(cmd + 9, &end);

        if (end != cmd + 9 &&
            *end == '\0' &&
            value > slow_threshold &&
            value <= 500)
        {
            fast_threshold = value;

            UART_Send("OK FAST\r\n");
            return;
        }
    }

    else if (strncmp(cmd, "SET HIT ", 8) == 0)
    {
        value = strtof(cmd + 8, &end);

        if (end != cmd + 8 &&
            *end == '\0' &&
            value >= 0.1f &&
            value <= 4.0f)
        {
            hit_threshold = value;

            UART_Send("OK HIT\r\n");
            return;
        }
    }

    else if (strncmp(cmd, "SET BREATH ", 11) == 0)
    {
        value = strtof(cmd + 11, &end);

        if (end != cmd + 11 &&
            *end == '\0' &&
            value >= 500 &&
            value <= 10000)
        {
            breath_period = (uint32_t)value;

            state_start = HAL_GetTick();

            UART_Send("OK BREATH\r\n");
            return;
        }
    }

    else if (strncmp(cmd, "SET PWM ", 8) == 0)
    {
        value = strtof(cmd + 8, &end);

        if (end != cmd + 8 &&
            *end == '\0' &&
            value >= 0 &&
            value <= 100)
        {
            slow_duty = (uint32_t)value;

            UART_Send("OK PWM\r\n");
            return;
        }
    }

    UART_Send("INVALID COMMAND\r\n");
}

/* =====================================
   Ring Buffer 處理
   ===================================== */

void UART_Process(void)
{
    if (rx_overflow)
    {
        __disable_irq();

        rx_overflow = 0;
        rx_tail = rx_head;

        __enable_irq();

        cmd_index = 0;
        cmd_discard = 1;

        UART_Send("RX OVERFLOW\r\n");
    }

    while (rx_tail != rx_head)
    {
        char c = rx_buffer[rx_tail];

        rx_tail =
            (rx_tail + 1) % RX_SIZE;

        if (c == '\r' || c == '\n')
        {
            if (!cmd_discard &&
                cmd_index > 0)
            {
                command[cmd_index] = '\0';

                Process_Command(command);
            }

            cmd_index = 0;
            cmd_discard = 0;
        }
        else if (!cmd_discard)
        {
            if (cmd_index < sizeof(command) - 1)
            {
                command[cmd_index++] = c;
            }
            else
            {
                cmd_index = 0;
                cmd_discard = 1;
            }
        }
    }
}

/* =====================================
   UART 接收中斷
   ===================================== */

void HAL_UART_RxCpltCallback(
    UART_HandleTypeDef *huart
)
{
    if (huart->Instance == LPUART1)
    {
        uint16_t next =
            (rx_head + 1) % RX_SIZE;

        if (next != rx_tail)
        {
            rx_buffer[rx_head] = rx_byte;

            rx_head = next;
        }
        else
        {
            rx_overflow = 1;
        }

        HAL_UART_Receive_IT(
            &hlpuart1,
            &rx_byte,
            1
        );
    }
}

void HAL_UART_ErrorCallback(
    UART_HandleTypeDef *huart
)
{
    if (huart->Instance == LPUART1)
    {
        HAL_UART_Receive_IT(
            &hlpuart1,
            &rx_byte,
            1
        );
    }
}

/* =====================================
   按鍵 EXTI 中斷
   ===================================== */

void HAL_GPIO_EXTI_Callback(
    uint16_t GPIO_Pin
)
{
    if (GPIO_Pin == GPIO_PIN_13)
    {
        uint32_t now = HAL_GetTick();

        if (now - last_button >= 200)
        {
            last_button = now;

            button_event = 1;
        }
    }
}

/* =====================================
   TIM6 定時器中斷
   ===================================== */

void HAL_TIM_PeriodElapsedCallback(
    TIM_HandleTypeDef *htim
)
{
    if (htim->Instance == TIM6)
    {
        sample_due = 1;
    }
}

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
  MX_I2C1_Init();
  MX_TIM3_Init();
  MX_LPUART1_UART_Init();
  MX_TIM6_Init();
  /* USER CODE BEGIN 2 */

    if (HAL_TIM_PWM_Start(
        &htim3,
        TIM_CHANNEL_1
    ) != HAL_OK)
    {
        Error_Handler();
    }

    LED_Set(0);

    if (HAL_UART_Receive_IT(
        &hlpuart1,
        &rx_byte,
        1
    ) != HAL_OK)
    {
        Error_Handler();
    }

    UART_Send("\r\n");
    UART_Send("LIGHTSABER SYSTEM\r\n");

    mpu_ok = MPU_Init();

    if (mpu_ok)
    {
        UART_Send("MPU6050 OK\r\n");
    }
    else
    {
        UART_Send("MPU6050 ERROR\r\n");
    }

    if (HAL_TIM_Base_Start_IT(
        &htim6
    ) != HAL_OK)
    {
        Error_Handler();
    }

    UART_Send("SYSTEM READY\r\n");
    UART_Send("PRESS USER BUTTON\r\n");

    uint32_t last_report = HAL_GetTick();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

    while (1)
    {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

        UART_Process();

        /* 按鍵控制 */

        if (button_event)
        {
            __disable_irq();

            button_event = 0;

            __enable_irq();

            if (saber_on)
            {
                Saber_Stop();
            }
            else
            {
                Saber_Start();
            }
        }

        /* 每20ms取樣 */

        if (sample_due)
        {
            __disable_irq();

            sample_due = 0;

            __enable_irq();

            if (saber_on && mpu_ok)
            {
                if (MPU_Read())
                {
                    Motion_Detect(
                        HAL_GetTick()
                    );
                }
                else
                {
                    if (state == SABER_SLOW ||
                        state == SABER_FAST)
                    {
                        Set_State(SABER_IDLE);
                    }
                }
            }

            LED_Process(HAL_GetTick());
        }

        /* 每500ms回傳狀態 */

        if (HAL_GetTick() - last_report >= 500)
        {
            last_report = HAL_GetTick();

            Print_Status();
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

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x40B285C2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief LPUART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_LPUART1_UART_Init(void)
{

  /* USER CODE BEGIN LPUART1_Init 0 */

  /* USER CODE END LPUART1_Init 0 */

  /* USER CODE BEGIN LPUART1_Init 1 */

  /* USER CODE END LPUART1_Init 1 */
  hlpuart1.Instance = LPUART1;
  hlpuart1.Init.BaudRate = 209700;
  hlpuart1.Init.WordLength = UART_WORDLENGTH_8B;
  hlpuart1.Init.StopBits = UART_STOPBITS_1;
  hlpuart1.Init.Parity = UART_PARITY_NONE;
  hlpuart1.Init.Mode = UART_MODE_TX_RX;
  hlpuart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  hlpuart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  hlpuart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  hlpuart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&hlpuart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&hlpuart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN LPUART1_Init 2 */

  /* USER CODE END LPUART1_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 169;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 16999;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 199;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PA5 */
  GPIO_InitStruct.Pin = GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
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
