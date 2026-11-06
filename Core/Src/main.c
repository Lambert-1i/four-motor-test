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
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "bsp_can.h"
#include "CAN_receive.h"
#include "pid.h"
#include <string.h>
#include "usbd_cdc_if.h"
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
static uint32_t last_plot_ms = 0;
#define PLOT_PERIOD_MS 20
static char plot_buf[96];

static void plot_sample(uint32_t now, float set, float rpm, float cmd)
{
    if ((now - last_plot_ms) < PLOT_PERIOD_MS) return;
    last_plot_ms = now;
    
    // Format the data
    int n = snprintf(plot_buf, sizeof(plot_buf), "%d,%d\r\n", (int)set, (int)rpm);
    
    // Send data over the USB Virtual COM Port
    CDC_Transmit_FS((uint8_t*)plot_buf, n);
}
// --- MOTOR CONTROL STRUCT (Mimics DJI's chassis_move_t) ---
typedef struct {
    pid_type_def speed_pid;           // The PID controller
    const motor_measure_t *measure;   // Pointer to CAN feedback data
    float speed_set;                  // Target speed (RPM)
    float current_speed;              // Filtered actual speed (RPM)
    int16_t give_current;             // Output to send to CAN
} single_motor_t;

// Global instance of our motor
single_motor_t my_motor;

// --- INITIALIZATION ---
static void motor_init(single_motor_t *motor)
{
    // 1. PID Parameters (Restored to a stable baseline)
    const static fp32 speed_pid_params[3] = { 12.0f, 0.5f, 0.0f }; // Kp, Ki, Kd
    const static fp32 max_out = 16000.0f;
    const static fp32 max_iout = 8000.0f;
    
    // 2. Initialize PID
    PID_init(&motor->speed_pid, PID_POSITION, speed_pid_params, max_out, max_iout);
    
    // 3. Link the CAN feedback pointer
    motor->measure = get_chassis_motor_measure_point();
    
    // 4. Set default target
    motor->speed_set = 200.0f; 
    motor->current_speed = 0.0f;
    motor->give_current = 0;
}

// --- FEEDBACK UPDATE ---
static void motor_feedback_update(single_motor_t *motor)
{
    // Read raw RPM from CAN
    float raw_rpm = (float)motor->measure->speed_rpm;
    
    // Apply Low-Pass Filter (Crucial for stability!)
    // 0.1 means 10% new data, 90% old data.
    motor->current_speed = (0.1f * raw_rpm) + (0.9f * motor->current_speed);
}

// --- CONTROL LOOP ---
static void motor_control_loop(single_motor_t *motor)
{
    // Calculate PID using the FILTERED speed
    PID_calc(&motor->speed_pid, motor->current_speed, motor->speed_set);
    
    // Assign output to struct
    motor->give_current = (int16_t)motor->speed_pid.out;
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
  MX_CAN1_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */
  can_filter_init();
  printf("setpoint,rpm\n");
  HAL_Delay(50);

  // Initialize the motor struct and PID
  motor_init(&my_motor);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
  {
    /* USER CODE END WHILE */

        /* USER CODE BEGIN 3 */
    uint32_t now_ms = HAL_GetTick();
    
    // 1. Update feedback (reads CAN and filters)
    motor_feedback_update(&my_motor);
    
    // 2. Calculate PID
    motor_control_loop(&my_motor);
    
    // 3. Send to motor
    CAN_cmd_chassis(my_motor.give_current);
    
    // 4. Plot
    plot_sample(now_ms, my_motor.speed_set, my_motor.current_speed, my_motor.give_current);
    
    // 5. Delay (100 Hz)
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
