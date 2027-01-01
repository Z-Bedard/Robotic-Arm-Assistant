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
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "drv8711.h"
#include <stdbool.h>
#include <stdint.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MOTOR_TEST_CURRENT_MA       2000U

#define MOTOR_TEST_MICROSTEP        DRV8711_MICROSTEP_FULL
#define MOTOR_TEST_DECAY_MODE       DRV8711_DECAY_AUTO_MIXED
#define MOTOR_TEST_FULL_STEPS       200U

#define MOTOR_TEST_DURATION_S       5U
#define MOTOR_TEST_START_HZ         100U
#define MOTOR_TEST_ACCELERATION     500U
#define MOTOR_TEST_PAUSE_MS         1000U

#define MOTOR_TEST_MICROSTEP_RATIO \
    (1U << MOTOR_TEST_MICROSTEP)

#define MOTOR_TEST_REVOLUTION_STEPS \
    (MOTOR_TEST_FULL_STEPS * MOTOR_TEST_MICROSTEP_RATIO)

#define MOTOR_TEST_STEPS \
    (MOTOR_TEST_DURATION_S * motor_test_frequency_hz)

#define MOTOR_TEST_TIMEOUT_MS \
    ((MOTOR_TEST_DURATION_S * 1000U) + 10000U)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
DRV8711_Handle motor1;
DRV8711_FaultStatus motor1_faults = {0};

volatile bool fault_monitor_armed = false;
volatile uint32_t fault_irq_count = 0U;

HAL_StatusTypeDef motor1_init_status = HAL_ERROR;
HAL_StatusTypeDef fault_service_status = HAL_ERROR;

HAL_StatusTypeDef enable_status = HAL_ERROR;
HAL_StatusTypeDef forward_status = HAL_ERROR;
HAL_StatusTypeDef disable_status = HAL_ERROR;
HAL_StatusTypeDef motor_test_status = HAL_ERROR;

volatile bool motor_test_requested = true;
bool motor_test_started = false;
bool motor_test_finished = false;

HAL_StatusTypeDef stall_clear_status = HAL_ERROR;

uint16_t stall_status_before = 0U;
uint16_t stall_status_after = 0U;

HAL_StatusTypeDef fault_clear_status = HAL_ERROR;

uint16_t startup_status_before = 0U;
uint16_t status_after_fault_clear = 0U;

HAL_StatusTypeDef stall_config_status = HAL_ERROR;

HAL_StatusTypeDef stall_handler_status = HAL_ERROR;

static DRV8711_StallQualification motor1_stall_qualification = {
    .mode = MOTOR_TEST_MICROSTEP,
    .min_frequency_hz = 0U,
    .max_frequency_hz = 0U
};

HAL_StatusTypeDef hardware_reset_status = HAL_ERROR;

uint16_t startup_status_after_reset = 0U;

DRV8711_FaultStatus pre_reset_faults = {0};

uint16_t stall_register_after_reset = 0U;

static const uint32_t motor_test_frequencies[] = {
    250U,
    500U,
    750U,
    867U,
    1000U
};

volatile uint32_t motor_test_frequency_hz = 0U;
volatile uint32_t motor_test_frequencies_completed = 0U;

volatile uint32_t spi_read_error_count = 0U;
volatile uint16_t spi_failed_raw_status = 0U;
volatile HAL_StatusTypeDef spi_failed_status = HAL_OK;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static HAL_StatusTypeDef Motor1_Init(void);
static HAL_StatusTypeDef Motor1_CheckFault(void);
static HAL_StatusTypeDef Motor1_WaitForMove(uint32_t timeout_ms);
static HAL_StatusTypeDef Motor1_Move(DRV8711_Direction direction);
static HAL_StatusTypeDef Motor1_RunTest(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static HAL_StatusTypeDef Motor1_Init(void)
{
    HAL_StatusTypeDef status;

    motor1.hspi = &hspi1;

    motor1.cs_port = Motor1_CS_GPIO_Port;
    motor1.cs_pin = Motor1_CS_Pin;

    motor1.fault_port = Motor1_FAULT_GPIO_Port;
    motor1.fault_pin = Motor1_FAULT_Pin;

    motor1.dir_port = Motor1_DIR_GPIO_Port;
    motor1.dir_pin = Motor1_DIR_Pin;

    motor1.htim = &htim11;
    motor1.tim_channel = TIM_CHANNEL_1;
    motor1.timer_clock_hz = 84000000U;

    motor1.sleep_port = Motor1_SLEEP_GPIO_Port;
    motor1.sleep_pin = Motor1_SLEEP_Pin;

    motor1.reset_port = Motor1_RESET_GPIO_Port;
    motor1.reset_pin = Motor1_RESET_Pin;

    // Initialize driver.
    status = DRV8711_Init(&motor1);
    if (status != HAL_OK) {
        return status;
    }

    // Reset hardware to a known initial state.
    hardware_reset_status = DRV8711_ResetHardware(
        &motor1,
        &pre_reset_faults
    );

    startup_status_before = pre_reset_faults.raw_status;

    if (hardware_reset_status != HAL_OK) {
        return hardware_reset_status;
    }

    // Verify hardware status following reset.
    status = DRV8711_ReadFaultStatus(
        &motor1,
        &motor1_faults
    );

    if (status != HAL_OK) {
        return status;
    }

    status = DRV8711_ReadRegister(
        &motor1,
        DRV8711_REG_STALL,
        &stall_register_after_reset
    );

    if (status != HAL_OK) {
        return status;
    }

    startup_status_after_reset = motor1_faults.raw_status;

    // Configure microstepping.
    status = DRV8711_SetMicrostepping(
        &motor1,
        MOTOR_TEST_MICROSTEP
    );

    if (status != HAL_OK) {
        return status;
    }

    // Configure current limit.
    status = DRV8711_SetCurrentLimit(&motor1, MOTOR_TEST_CURRENT_MA);

    if (status != HAL_OK) {
        return status;
    }

    // Configure decay mode.
    status = DRV8711_SetDecayMode(&motor1, MOTOR_TEST_DECAY_MODE);

    if (status != HAL_OK) {
        return status;
    }
    
    // Read fault status.
    status = DRV8711_ReadFaultStatus(
        &motor1,
        &motor1_faults
    );

    if (status != HAL_OK) {
        return status;
    }

    // Handle electrical faults first.
    if (motor1_faults.fault_active)
    {
        // Only acknowledge resolved UVLO automatically.
        if (motor1_faults.fault_flags != DRV8711_STATUS_UVLO ||
            motor1_faults.fault_pin_active)
        {
            return HAL_ERROR;
        }

        fault_clear_status = DRV8711_ClearFaults(&motor1);

        status = DRV8711_ReadFaultStatus(
            &motor1,
            &motor1_faults
        );

        if (status != HAL_OK) {
            return status;
        }

        status_after_fault_clear = motor1_faults.raw_status;

        if (fault_clear_status != HAL_OK ||
            motor1_faults.fault_active)
        {
            return HAL_ERROR;
        }
    }

    // Configure internal stall detection.
    stall_config_status =
        DRV8711_ConfigureStallDetection(
            &motor1,
            0U,
            2U,
            0U
        );

    if (stall_config_status != HAL_OK) {
        return stall_config_status;
    }

    status = DRV8711_ReadFaultStatus(
        &motor1,
        &motor1_faults
    );

    if (status != HAL_OK) {
        return status;
    }

    // Handle latched stall history separately.
    if (motor1_faults.raw_status & DRV8711_STATUS_STDLAT)
    {
        stall_status_before = motor1_faults.raw_status;

        stall_clear_status = DRV8711_ClearStall(&motor1);

        status = DRV8711_ReadFaultStatus(
            &motor1,
            &motor1_faults
        );

        if (status != HAL_OK) {
            return status;
        }

        stall_status_after = motor1_faults.raw_status;

        if (stall_clear_status != HAL_OK) {
            return stall_clear_status;
        }
    }

    // Retain the existing conservative startup check.
    if (motor1_faults.fault_active ||
        motor1_faults.stall_detected)
    {
        return HAL_ERROR;
    }

    // Set default direction.
    return DRV8711_SetDirection(
        &motor1,
        DRV8711_DIRECTION_FORWARD
    );

}

static HAL_StatusTypeDef Motor1_CheckFault(void)
{
    if (!motor1.fault_latched)
    {
        HAL_StatusTypeDef status =
            DRV8711_ReadFaultStatus(
                &motor1,
                &motor1_faults
            );

        // Communication failure requires shutdown.
        if (status != HAL_OK)
        {
            spi_read_error_count++;
            spi_failed_raw_status = motor1_faults.raw_status;
            spi_failed_status = status;
            
            if (!motor1.fault_latched) {
                DRV8711_HandleFault(&motor1);
            }
        }
        else
        {
            // Evaluate electrical faults and stall conditions.
            stall_handler_status =
                DRV8711_HandleStall(
                    &motor1,
                    &motor1_faults,
                    &motor1_stall_qualification
                );
        }
    }

    // Service any latched fault or confirmed stall.
    if (motor1.fault_pending)
    {
        fault_service_status =
            DRV8711_ServiceFault(
                &motor1,
                &motor1_faults
            );
    }

    return (motor1.fault_latched ||
            motor1.stall_latched ||
            motor1.fault_pending)
           ? HAL_ERROR
           : HAL_OK;
}

static HAL_StatusTypeDef Motor1_WaitForMove(uint32_t timeout_ms) {
    uint32_t start_tick = HAL_GetTick();

    while (1) {
        if (Motor1_CheckFault() != HAL_OK) {
            return HAL_ERROR;
        }

        if (motor1.move_complete)
        {
            if (motor1.move_status == HAL_OK &&
                !motor1.stepping &&
                motor1.steps_remaining == 0U &&
                motor1.steps_completed == MOTOR_TEST_STEPS)
            {
                return HAL_OK;
            }

            return HAL_ERROR;
        }

        if (motor1.move_status != HAL_BUSY && motor1.move_status != HAL_OK)
        {
            DRV8711_HandleFault(&motor1);
            return HAL_ERROR;
        }

        if ((HAL_GetTick() - start_tick) >= timeout_ms)
        {
            DRV8711_HandleFault(&motor1);
            return HAL_TIMEOUT;
        }

        HAL_Delay(10);
    }
}

static HAL_StatusTypeDef Motor1_Move(DRV8711_Direction direction) {
    if (Motor1_CheckFault() != HAL_OK) {
        return HAL_ERROR;
    }

    if (motor1.stepping) {
        return HAL_BUSY;
    }

    HAL_StatusTypeDef status =
        DRV8711_SetDirection(&motor1, direction);

    if (status != HAL_OK) {
        return status;
    }

    // Allow direction signal to settle.
    HAL_Delay(1);

    status = DRV8711_MoveProfile(
        &motor1,
        MOTOR_TEST_STEPS,
        MOTOR_TEST_START_HZ,
        motor_test_frequency_hz,
        MOTOR_TEST_ACCELERATION
    );

    if (status != HAL_OK) {
        return status;
    }

    return Motor1_WaitForMove(
        MOTOR_TEST_TIMEOUT_MS
    );
}

static HAL_StatusTypeDef Motor1_RunTest(void)
{
    HAL_StatusTypeDef status;

    if (Motor1_CheckFault() != HAL_OK) {
        return HAL_ERROR;
    }

    // Enable motor outputs.
    enable_status = DRV8711_Enable(&motor1);

    if (enable_status != HAL_OK) {
        status = enable_status;
        goto test_failed;
    }

    // Accelerate, maintain speed, then decelerate.
    forward_status =
        Motor1_Move(DRV8711_DIRECTION_FORWARD);

    if (forward_status != HAL_OK) {
        status = forward_status;
        goto test_failed;
    }

    // Disable motor outputs.
    disable_status = DRV8711_Disable(&motor1);

    if (disable_status != HAL_OK) {
        status = disable_status;
        goto test_failed;
    }

    return HAL_OK;

test_failed:

    if (!motor1.fault_latched) {
        DRV8711_HandleFault(&motor1);
    }

    return status;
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
  MX_SPI1_Init();
  MX_USART2_UART_Init();
  MX_TIM11_Init();
  /* USER CODE BEGIN 2 */
    motor1_init_status = Motor1_Init();

    if (motor1_init_status != HAL_OK)
    {
        HAL_GPIO_WritePin(
            Motor1_SLEEP_GPIO_Port,
            Motor1_SLEEP_Pin,
            GPIO_PIN_RESET
        );

        Error_Handler();
    }

    // Arm runtime fault monitoring.
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    fault_monitor_armed = true;

    if (HAL_GPIO_ReadPin(
            Motor1_FAULT_GPIO_Port,
            Motor1_FAULT_Pin
        ) == GPIO_PIN_RESET)
    {
        DRV8711_HandleFault(&motor1);
    }

    __set_PRIMASK(primask);

    HAL_Delay(3000);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    HAL_StatusTypeDef health = Motor1_CheckFault();

        if (motor_test_requested &&
            !motor_test_started &&
            health == HAL_OK)
        {
            motor_test_started = true;
            motor_test_frequencies_completed = 0U;

            for (uint32_t i = 0U;
                i < sizeof(motor_test_frequencies) /
                    sizeof(motor_test_frequencies[0]);
                i++)
            {
                if (Motor1_CheckFault() != HAL_OK)
                {
                    motor_test_status = HAL_ERROR;
                    break;
                }

                motor_test_frequency_hz =
                    motor_test_frequencies[i];

                motor_test_status = Motor1_RunTest();

                if (motor_test_status != HAL_OK)
                {
                    break;
                }

                if (Motor1_CheckFault() != HAL_OK)
                {
                    motor_test_status = HAL_ERROR;
                    break;
                }

                motor_test_frequencies_completed++;

                HAL_Delay(MOTOR_TEST_PAUSE_MS);
            }

            motor_test_finished = true;
            motor_test_requested = false;
        }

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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PWM_PulseFinishedCallback(
    TIM_HandleTypeDef *htim)
{
    if (htim == motor1.htim &&
        htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1)
    {
        DRV8711_StepCallback(&motor1);
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == Motor1_FAULT_Pin)
    {
        fault_irq_count++;

        if (fault_monitor_armed)
        {
            DRV8711_HandleFault(&motor1);
        }
    }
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
