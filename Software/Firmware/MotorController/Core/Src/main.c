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
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_def.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "drv8711.h"
#include <stdint.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MOTOR_TEST_MICROSTEP       DRV8711_MICROSTEP_2

#define MOTOR_TEST_FULL_STEPS      200U
#define MOTOR_TEST_MICROSTEP_RATIO (1U << MOTOR_TEST_MICROSTEP)

#define MOTOR_TEST_STEPS \
    (MOTOR_TEST_FULL_STEPS * MOTOR_TEST_MICROSTEP_RATIO)

#define MOTOR_TEST_START_HZ \
    ((50U * MOTOR_TEST_MICROSTEP_RATIO > 500U) ? \
    500U : (50U * MOTOR_TEST_MICROSTEP_RATIO))

#define MOTOR_TEST_MAX_HZ \
    ((100U * MOTOR_TEST_MICROSTEP_RATIO > 1000U) ? \
    1000U : (100U * MOTOR_TEST_MICROSTEP_RATIO))

#define MOTOR_TEST_ACCELERATION    2000U
#define MOTOR_TEST_PAUSE_MS        1000U

#define MOTOR_TEST_TIMEOUT_MS \
    ((1000U * MOTOR_TEST_STEPS / MOTOR_TEST_START_HZ) + 3000U)

#define MOTOR_TEST_STALL_RECOVERY 1U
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
HAL_StatusTypeDef reverse_status = HAL_ERROR;
HAL_StatusTypeDef disable_status = HAL_ERROR;
HAL_StatusTypeDef motor_test_status = HAL_ERROR;

volatile bool motor_test_requested = false;
bool motor_test_started = false;
bool motor_test_finished = false;

HAL_StatusTypeDef stall_clear_status = HAL_ERROR;

uint16_t stall_status_before = 0U;
uint16_t stall_status_after = 0U;

HAL_StatusTypeDef fault_clear_status = HAL_ERROR;

uint16_t startup_status_before = 0U;
uint16_t status_after_fault_clear = 0U;

HAL_StatusTypeDef stall_config_status = HAL_ERROR;

HAL_StatusTypeDef stall_test_result = HAL_ERROR;

HAL_StatusTypeDef stall_test_status[7];
DRV8711_StallState stall_test_state[7];

uint32_t stall_tests_passed = 0U;

bool stall_test_finished = false;

HAL_StatusTypeDef wrong_recovery_status = HAL_ERROR;
HAL_StatusTypeDef pending_recovery_status = HAL_ERROR;
HAL_StatusTypeDef stall_recovery_status = HAL_ERROR;

HAL_StatusTypeDef recovery_ctrl_status = HAL_ERROR;
uint16_t recovery_ctrl = 0xFFFFU;

bool stall_recovery_passed = false;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static HAL_StatusTypeDef Motor1_Init(void);
static HAL_StatusTypeDef Motor1_CheckFault(void);
static HAL_StatusTypeDef Motor1_WaitForMove(uint32_t timeout_ms);
static HAL_StatusTypeDef Motor1_Move(DRV8711_Direction direction);
static HAL_StatusTypeDef Motor1_RunTest(void);
static HAL_StatusTypeDef Motor1_TestStallStates(void);
static bool Motor1_TestStallRecovery(void);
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
    // Initialize driver.
    status = DRV8711_Init(&motor1);
    if (status != HAL_OK) {
        return status;
    }

    // Keep driver asleep.
    HAL_GPIO_WritePin(
        motor1.sleep_port,
        motor1.sleep_pin,
        GPIO_PIN_RESET
    );

    // Ensure outputs are disabled.
    status = DRV8711_Disable(&motor1);

    if (status != HAL_OK) {
        return status;
    }

    // Wake driver.
    HAL_GPIO_WritePin(
        motor1.sleep_port,
        motor1.sleep_pin,
        GPIO_PIN_SET
    );

    HAL_Delay(10);

    // Configure microstepping.
    status = DRV8711_SetMicrostepping(
        &motor1,
        MOTOR_TEST_MICROSTEP
    );

    if (status != HAL_OK) {
        return status;
    }

    // Configure current limit.
    status = DRV8711_SetCurrentLimit(&motor1, 1000U);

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

    startup_status_before = motor1_faults.raw_status;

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

        if (status != HAL_OK ||
            motor1_faults.fault_active ||
            motor1_faults.stall_detected)
        {
            if (!motor1.fault_latched) {
                DRV8711_HandleFault(&motor1);
            }
        }
    }

    if (motor1.fault_pending)
    {
        fault_service_status =
            DRV8711_ServiceFault(
                &motor1,
                &motor1_faults
            );
    }

    return motor1.fault_latched ? HAL_ERROR : HAL_OK;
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
        MOTOR_TEST_MAX_HZ,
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

    // Move forward.
    forward_status = Motor1_Move(
        DRV8711_DIRECTION_FORWARD
    );

    if (forward_status != HAL_OK) {
        status = forward_status;
        goto test_failed;
    }

    // Pause while maintaining holding torque.
    uint32_t pause_start = HAL_GetTick();

    while ((HAL_GetTick() - pause_start) <
        MOTOR_TEST_PAUSE_MS)
    {
        if (Motor1_CheckFault() != HAL_OK) {
            status = HAL_ERROR;
            goto test_failed;
        }

        HAL_Delay(10);
    }

    // Move in reverse.
    reverse_status = Motor1_Move(
        DRV8711_DIRECTION_REVERSE
    );

    if (reverse_status != HAL_OK) {
        status = reverse_status;
        goto test_failed;
    }

    // Disable motor after successful completion.
    disable_status = DRV8711_Disable(&motor1);

    if (disable_status != HAL_OK) {
        status = disable_status;
        goto test_failed;
    }

    return HAL_OK;

test_failed:

    // Stop stepping and assert hardware sleep.
    if (!motor1.fault_latched) {
        DRV8711_HandleFault(&motor1);
    }

    return status;
}

static HAL_StatusTypeDef Motor1_TestStallStates(void)
{
    HAL_StatusTypeDef status;

    // Ensure outputs remain disabled.
    status = DRV8711_Disable(&motor1);

    if (status != HAL_OK) {
        return status;
    }

    // Ensure no STEP pulses are generated.
    status = DRV8711_StopStepping(&motor1);

    if (status != HAL_OK) {
        return status;
    }

    // Use half-stepping for this test.
    status = DRV8711_SetMicrostepping(
        &motor1,
        DRV8711_MICROSTEP_2
    );

    if (status != HAL_OK) {
        return status;
    }

    // Configure a nonzero test threshold.
    status = DRV8711_ConfigureStallDetection(
        &motor1,
        1U,
        2U,
        0U
    );

    if (status != HAL_OK) {
        return status;
    }

    // Verify actual hardware health before testing.
    status = DRV8711_ReadFaultStatus(
        &motor1,
        &motor1_faults
    );

    if (status != HAL_OK ||
        motor1_faults.fault_active ||
        motor1_faults.stall_detected ||
        motor1.fault_latched)
    {
        return HAL_ERROR;
    }

    // Synthetic qualification range.
    DRV8711_StallQualification qualification = {
        .mode = DRV8711_MICROSTEP_2,
        .min_frequency_hz = 100U,
        .max_frequency_hz = 500U
    };

    DRV8711_FaultStatus simulated_faults = {0};

    // Define the seven test scenarios.
    const struct {
        bool moving;
        uint32_t frequency;
        uint32_t steps;
        uint16_t raw_status;
        DRV8711_StallState expected_state;
        HAL_StatusTypeDef expected_status;
    } tests[7] = {

        {false, 0U, 0U, 0xC0U,
         DRV8711_STALL_UNAVAILABLE, HAL_OK},

        {true, 50U, 0U, 0xC0U,
         DRV8711_STALL_UNAVAILABLE, HAL_OK},

        {true, 200U, 0U, 0U,
         DRV8711_STALL_MONITORING, HAL_OK},

        {true, 200U, 9U, 0U,
         DRV8711_STALL_MONITORING, HAL_OK},

        {true, 200U, 10U, 0U,
         DRV8711_STALL_ARMED, HAL_OK},

        {true, 200U, 10U, 0x80U,
         DRV8711_STALL_ARMED, HAL_OK},

        {true, 200U, 11U, 0xC0U,
         DRV8711_STALL_CONFIRMED, HAL_ERROR}
    };

    // Protect synthetic state from interrupt interference.
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (motor1.fault_latched ||
        HAL_GPIO_ReadPin(
            motor1.fault_port,
            motor1.fault_pin) == GPIO_PIN_RESET)
    {
        __set_PRIMASK(primask);
        DRV8711_HandleFault(&motor1);
        return HAL_ERROR;
    }

    for (uint32_t i = 0U; i < 7U; i++)
    {
        // Simulate movement without starting the timer.
        motor1.stepping = tests[i].moving;
        motor1.profile_active = tests[i].moving;
        motor1.finite_move_active = tests[i].moving;

        motor1.profile_current_hz = tests[i].frequency;
        motor1.steps_completed = tests[i].steps;
        motor1.steps_remaining = 100U - tests[i].steps;

        simulated_faults.raw_status = tests[i].raw_status;

        simulated_faults.stall_flags =
            tests[i].raw_status & DRV8711_STATUS_STALL_MASK;

        simulated_faults.stall_detected =
            simulated_faults.stall_flags != 0U;

        // Execute stall handler.
        stall_test_status[i] =
            DRV8711_HandleStall(
                &motor1,
                &simulated_faults,
                &qualification
            );

        // Record resulting state.
        stall_test_state[i] = motor1.stall_state;

        // Verify expected results.
        if (stall_test_state[i] != tests[i].expected_state ||
            stall_test_status[i] != tests[i].expected_status ||
            (i < 6U &&
             (motor1.fault_latched || motor1.stall_latched)))
        {
            break;
        }

        stall_tests_passed++;
    }

    __set_PRIMASK(primask);

    // Confirm final shutdown state.
    if (stall_tests_passed != 7U ||
        !motor1.stall_latched ||
        !motor1.fault_latched ||
        !motor1.position_uncertain ||
        motor1.stepping ||
        motor1.fault_stop_status != HAL_OK)
    {
        DRV8711_HandleFault(&motor1);
        return HAL_ERROR;
    }

    return HAL_OK;
}

static bool Motor1_TestStallRecovery(void)
{
    // Verify ordinary recovery rejects a stall.
    wrong_recovery_status = DRV8711_RecoverFault(
        &motor1, DRV8711_MICROSTEP_2, 1000U
    );

    if (wrong_recovery_status != HAL_ERROR) {
        return false;
    }

    // Verify recovery rejects a pending fault.
    pending_recovery_status = DRV8711_RecoverStall(
        &motor1, DRV8711_MICROSTEP_2, 1000U
    );

    if (pending_recovery_status != HAL_BUSY) {
        return false;
    }

    // Service the fault.
    fault_service_status =
        DRV8711_ServiceFault(&motor1, &motor1_faults);

    if (fault_service_status != HAL_OK ||
        motor1_faults.fault_active)
    {
        return false;
    }

    // Recover from the stall.
    stall_recovery_status = DRV8711_RecoverStall(
        &motor1, DRV8711_MICROSTEP_2, 1000U
    );

    if (stall_recovery_status != HAL_OK) {
        return false;
    }

    // Verify outputs remain disabled.
    recovery_ctrl_status = DRV8711_ReadRegister(
        &motor1, DRV8711_REG_CTRL, &recovery_ctrl
    );

    return !motor1.fault_latched &&
           !motor1.fault_pending &&
           !motor1.stall_latched &&
           !motor1.stepping &&
           motor1.microstep_configured &&
           motor1.current_configured &&
           motor1.stall_configured &&
           motor1.stall_config_value == 513U &&
           motor1.position_uncertain &&
           motor1.stall_history == 192U &&
           motor1.stall_state == DRV8711_STALL_UNAVAILABLE &&
           recovery_ctrl_status == HAL_OK &&
           (recovery_ctrl & 0x0001U) == 0U;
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

#if MOTOR_TEST_STALL_RECOVERY

    stall_test_result = Motor1_TestStallStates();
    stall_test_finished = true;

    if (stall_test_result == HAL_OK)
    {
        stall_recovery_passed =
            Motor1_TestStallRecovery();
    }

    if (!stall_recovery_passed && !motor1.fault_latched)
    {
        DRV8711_HandleFault(&motor1);
    }

    // Preserve results for debugger inspection.
    while (1)
    {
        HAL_Delay(10);
    }

#else

    HAL_Delay(3000);

#endif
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

        motor_test_status = Motor1_RunTest();

        motor_test_finished = true;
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
