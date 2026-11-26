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
#include "can.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "bsp_can.h"
#include "CAN_receive.h"
#include "pid.h"
#include <string.h>
#include "motor.h"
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

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

extern UART_HandleTypeDef huart2;   // or just include "usart.h"

static void uart2_send(const char *buf, uint16_t len)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)buf, len, 10);
}

static uint32_t last_plot_ms = 0;
#define PLOT_PERIOD_MS 20
static char plot_buf[96];

static void plot_sample(uint32_t now, float set, float rpm1, float rpm2, float rpm3, float rpm4)
{
    if ((now - last_plot_ms) < PLOT_PERIOD_MS) return;
    last_plot_ms = now;
    
    // Format the data
    int n = snprintf(plot_buf, sizeof(plot_buf), "%d,%d,%d,%d,%d\r\n", (int)set, (int)rpm1, (int)rpm2, (int)rpm3, (int)rpm4);
    
    if (n < 0) n = 0;
    if (n >= (int)sizeof(plot_buf)) n = sizeof(plot_buf) - 1;
    if (n > 0) uart2_send(plot_buf, (uint16_t)n);

}

// Create an instance of the motor class
motor_t my_motor1;
motor_t my_motor2;
motor_t my_motor3;
motor_t my_motor4;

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
  MX_CAN1_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  can_filter_init();
  printf("setpoint,rpm1,rpm2,rpm3,rpm4\n");
  HAL_Delay(50);

    // Initialize the motor library
  Motor_Init(&my_motor1, get_chassis_motor_measure_point(0));
  Motor_Init(&my_motor2, get_chassis_motor_measure_point(1));
  Motor_Init(&my_motor3, get_chassis_motor_measure_point(2));
  Motor_Init(&my_motor4, get_chassis_motor_measure_point(3));  
  
  // Set the target speed
  Motor_SetSpeed(&my_motor1, 500.0f);
  Motor_SetSpeed(&my_motor2, 500.0f);
  Motor_SetSpeed(&my_motor3, 500.0f);
  Motor_SetSpeed(&my_motor4, 500.0f);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now_ms = HAL_GetTick();
    
    // 1. Library reads CAN & filters
    Motor_UpdateFeedback(&my_motor1);
    Motor_UpdateFeedback(&my_motor2);
    Motor_UpdateFeedback(&my_motor3);
    Motor_UpdateFeedback(&my_motor4);

    // 2. Library calculates PID + FF
    Motor_CalculateOutput(&my_motor1);
    Motor_CalculateOutput(&my_motor2);
    Motor_CalculateOutput(&my_motor3);
    Motor_CalculateOutput(&my_motor4);

    // 3. Send to CAN (M1 gets the current, M2 gets 0)
    CAN_cmd_chassis(my_motor1.give_current, my_motor2.give_current,my_motor3.give_current,my_motor4.give_current);
    
    // 4. Plot
    plot_sample(now_ms, my_motor1.speed_set, my_motor1.current_speed,my_motor2.current_speed,my_motor3.current_speed,my_motor4.current_speed);
    
    HAL_Delay(10); 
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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 6;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
int __io_putchar(int ch)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, 10);
    return ch;
}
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
