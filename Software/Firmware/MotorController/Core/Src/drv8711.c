#include "drv8711.h"
#include "stm32f401xe.h"
#include "stm32f4xx.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_def.h"
#include "stm32f4xx_hal_gpio.h"
#include "stm32f4xx_hal_tim.h"
#include <stddef.h>
#include <stdint.h>

#define DRV8711_SPI_DEBUG 1

#define DRV8711_READ_BIT   0x8000U
#define DRV8711_DATA_MASK  0x0FFFU
#define DRV8711_ADDR_SHIFT 12U
#define DRV8711_TIMEOUT_MS 10U

// Microstep Macros
#define DRV8711_CTRL_MODE_MASK  0x0078U
#define DRV8711_CTRL_MODE_SHIFT 3U
#define DRV8711_CTRL_ENBL_MASK  0x0001U
#define DRV8711_CTRL_RSTEP_MASK 0x0004U

// Current Limit Macros
#define DRV8711_CTRL_ISGAIN_MASK   0x0300U
#define DRV8711_CTRL_ISGAIN_SHIFT  8U
#define DRV8711_TORQUE_MASK       0x00FFU
#define DRV8711_SMPLTH_MASK       0x0700U
#define DRV8711_RSENSE_MOHM       30U
#define DRV8711_ISGAIN_MIN        5U
#define DRV8711_ISGAIN_MAX        40U
#define DRV8711_ISGAIN_MAX_CONFIG 3U
#define DRV8711_MAX_CURRENT_MA    4000U

// Step Frequency Macors
#define DRV8711_STEP_COUNTER_HZ  1000000U
#define DRV8711_STEP_MAX_HZ      250000U
#define DRV8711_STEP_MAX_TICKS   65536U
#define DRV8711_STEP_MIN_TICKS   4U
#define DRV8711_PROFILE_MAX_HZ   1000U
#define DRV8711_PROFILE_MIN_HZ   16U

// Stall Detection Macros
#define DRV8711_CTRL_EXSTALL_MASK  0x0080U
#define DRV8711_STALL_SDTHR_MASK   0x00FFU
#define DRV8711_STALL_SDCNT_MASK   0x0300U
#define DRV8711_STALL_SDCNT_SHIFT  8U
#define DRV8711_STALL_VDIV_MASK    0x0C00U
#define DRV8711_STALL_VDIV_SHIFT   10U

// Decay Configuration Macros
#define DRV8711_DECAY_TDECAY_MASK  0x00FFU
#define DRV8711_DECAY_DECMOD_MASK  0x0700U
#define DRV8711_DECAY_DECMOD_SHIFT 8U
#define DRV8711_DECAY_DEFAULT      0x0110U


// TEMP - DEBUG
#if DRV8711_SPI_DEBUG

static volatile bool spi_diag_captured = false;
static volatile uint16_t spi_diag_tx = 0U;
static volatile uint16_t spi_diag_rx = 0U;
static volatile HAL_StatusTypeDef spi_diag_status = HAL_OK;
static volatile uint32_t spi_diag_hal_error = 0U;

#endif 

static uint32_t DRV8711_IntegerSqrt(uint32_t value) {
    uint32_t low = 0U;
    uint32_t high = DRV8711_PROFILE_MAX_HZ;

    while (low < high) {
        uint32_t mid = low + (high - low + 1U) / 2U;
        if (mid * mid <= value) {
            low = mid;
        } else {
            high = mid - 1U;
        }
    }

    return low;
}

static bool DRV8711_MotionBlocked(const DRV8711_Handle *driver) {
    return driver == NULL || driver->fault_port == NULL || driver->fault_latched || driver->stall_latched || HAL_GPIO_ReadPin(driver->fault_port, driver->fault_pin) == GPIO_PIN_RESET;
}

HAL_StatusTypeDef DRV8711_Init(DRV8711_Handle *driver) {
    if (driver == NULL || driver->hspi == NULL || driver->cs_port == NULL || driver->sleep_port == NULL || driver->sleep_pin == 0U) {
        return HAL_ERROR;
    }

    HAL_GPIO_WritePin(driver->cs_port, driver->cs_pin, GPIO_PIN_RESET);
    driver->microstep_configured = false;
    driver->current_configured = false;
    driver->expected_mode_bits = 0U;
    driver->expected_torque_bits = 0U;
    driver->expected_isgain_bits = 0U;
    driver->step_frequency_configured = false;
    driver->stepping = false;
    driver->steps_remaining = 0U;
    driver->steps_completed = 0U;
    driver->finite_move_active = false;
    driver->move_complete = false;
    driver->move_status = HAL_OK;
    driver->profile_active = false;
    driver->profile_total_steps = 0U;
    driver->profile_start_hz = 0U;
    driver->profile_max_hz = 0U;
    driver->profile_acceleration = 0U;
    driver->profile_current_hz = 0U;
    driver->profile_peak_hz = 0U;
    driver->fault_latched = false;
    driver->fault_pending = false;
    driver->fault_generation = 0U;
    driver->fault_stop_status = HAL_OK;
    driver->stall_state = DRV8711_STALL_UNAVAILABLE;
    driver->stall_latched = false;
    driver->position_uncertain = true;
    driver->stall_history = 0U;
    driver->stall_monitor_start_step = 0U;
    driver->stall_configured = false;
    driver->stall_config_value = 0U;
    driver->stall_config_saved = false;
    driver->decay_configured = false;
    driver->decay_config_value = DRV8711_DECAY_DEFAULT;
    return HAL_OK;
}

static HAL_StatusTypeDef DRV8711_Transfer(DRV8711_Handle *driver, uint16_t tx_data, uint16_t *rx_data) {
    uint8_t tx_buffer[2];
    uint8_t rx_buffer[2] = {0U, 0U};

    tx_buffer[0] = (uint8_t)(tx_data >> 8);
    tx_buffer[1] = (uint8_t)(tx_data & 0xFFU);

    // Select the driver.
    HAL_GPIO_WritePin(driver->cs_port, driver->cs_pin, GPIO_PIN_SET);

    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(driver->hspi, tx_buffer, rx_buffer, 2, DRV8711_TIMEOUT_MS);

    // Deselect the driver.
    HAL_GPIO_WritePin(driver->cs_port, driver->cs_pin, GPIO_PIN_RESET);

    uint16_t received = ((uint16_t)rx_buffer[0] << 8) | rx_buffer[1];

    #if DRV8711_SPI_DEBUG
    // Capture the first SPI failure.
    if (!spi_diag_captured && (status != HAL_OK || (tx_data == 0xF000U && (received & DRV8711_DATA_MASK) == 0x0FFFU))) {
        spi_diag_tx = tx_data;
        spi_diag_rx = received;
        spi_diag_status = status;
        spi_diag_hal_error = HAL_SPI_GetError(driver->hspi);

        spi_diag_captured = true;
    }

    #endif

    if (status == HAL_OK && rx_data != NULL) {
        *rx_data = received;
    }

    return status;
}

HAL_StatusTypeDef DRV8711_WriteRegister(DRV8711_Handle *driver, DRV8711_Register reg, uint16_t data) {
    if (driver == NULL || driver->hspi == NULL || driver->cs_port == NULL || (unsigned int)reg > 7U || data > DRV8711_DATA_MASK) {
        return HAL_ERROR;
    }

    uint16_t packet = ((uint16_t)reg << DRV8711_ADDR_SHIFT) | data;
    return DRV8711_Transfer(driver, packet, NULL);
}

HAL_StatusTypeDef DRV8711_ReadRegister(DRV8711_Handle *driver, DRV8711_Register reg, uint16_t *data) {
    if (driver == NULL || driver->hspi == NULL || driver->cs_port == NULL || data == NULL || (unsigned int)reg > 7U) {
        return HAL_ERROR;
    }

    uint16_t packet = DRV8711_READ_BIT | ((uint16_t)reg << DRV8711_ADDR_SHIFT);
    uint16_t received;

    HAL_StatusTypeDef status = DRV8711_Transfer(driver, packet, &received);

    if (status == HAL_OK) {
        *data = received & DRV8711_DATA_MASK;
    }

    return status;
}

static HAL_StatusTypeDef DRV8711_ApplyDecayConfig(DRV8711_Handle *driver, uint16_t config) {
    if (driver == NULL) {
        return HAL_ERROR;
    }

    driver->decay_configured = false;

    // Reject reserved register bits and decay modes.
    if ((config & ~(DRV8711_DECAY_TDECAY_MASK | DRV8711_DECAY_DECMOD_MASK)) != 0U || ((config & DRV8711_DECAY_DECMOD_MASK) >> DRV8711_DECAY_DECMOD_SHIFT) > DRV8711_DECAY_AUTO_MIXED) {
        return HAL_ERROR;
    }

    if (driver->stepping) {
        return HAL_BUSY;
    }

    uint16_t ctrl;
    uint16_t readback;

    HAL_StatusTypeDef status;

    // Ensure motor outputs are disabled.
    status = DRV8711_ReadRegister(driver, DRV8711_REG_CTRL, &ctrl);
    if (status != HAL_OK) {
        return status;
    }

    if (ctrl & DRV8711_CTRL_ENBL_MASK) {
        return HAL_BUSY;
    }

    // Write the decay configuration.
    status = DRV8711_WriteRegister(driver, DRV8711_REG_DECAY, config);
    if (status != HAL_OK) {
        return status;
    }

    // Verify the written configuration.
    status = DRV8711_ReadRegister(driver, DRV8711_REG_DECAY, &readback);
    if (status != HAL_OK) {
        return status;
    }

    if (readback != config) {
        return HAL_ERROR;
    }

    driver->decay_config_value = config;
    driver->decay_configured = true;

    return HAL_OK;
}

HAL_StatusTypeDef DRV8711_SetDecayMode(DRV8711_Handle *driver, DRV8711_DecayMode mode) {
    if (driver == NULL) {
        return HAL_ERROR;
    }

    driver->decay_configured = false;

    if ((unsigned int)mode > DRV8711_DECAY_AUTO_MIXED) {
        return HAL_ERROR;
    }

    uint16_t decay_reg;

    HAL_StatusTypeDef status = DRV8711_ReadRegister(driver, DRV8711_REG_DECAY, &decay_reg);
    if (status != HAL_OK) {
        return status;
    }

    // Reject invalid register responses.
    if ((decay_reg & 0x0800U) != 0U) {
        return HAL_ERROR;
    }

    // Preserve the existing TDECAY configuration.
    decay_reg &= DRV8711_DECAY_TDECAY_MASK;

    // Insert the requested decay mode.
    decay_reg |= ((uint16_t)mode << DRV8711_DECAY_DECMOD_SHIFT);

    return DRV8711_ApplyDecayConfig(driver, decay_reg);
}

HAL_StatusTypeDef DRV8711_SetMicrostepping(DRV8711_Handle *driver, DRV8711_MicrostepMode mode) {
    if (driver == NULL) {
        return HAL_ERROR;
    }
    driver->microstep_configured = false;

    if ((unsigned int)mode > DRV8711_MICROSTEP_256) {
        return HAL_ERROR;
    }

    uint16_t ctrl;

    HAL_StatusTypeDef status = DRV8711_ReadRegister(driver, DRV8711_REG_CTRL, &ctrl);
    if (status != HAL_OK) {
        return status;
    }

    if (ctrl & DRV8711_CTRL_ENBL_MASK) {
        return HAL_BUSY;
    }

    ctrl &= ~DRV8711_CTRL_MODE_MASK; // Clear the existing microstepping bits.
    ctrl &= ~DRV8711_CTRL_RSTEP_MASK; // Ensure we don't issue a software step.
    ctrl |= ((uint16_t)mode << DRV8711_CTRL_MODE_SHIFT); // Insert the requested microstepping mode.

    // Write the updated configuration.
    status = DRV8711_WriteRegister(driver, DRV8711_REG_CTRL, ctrl);
    if (status != HAL_OK) {
        return status;
    }

    uint16_t readback;
    status = DRV8711_ReadRegister(driver, DRV8711_REG_CTRL, &readback);
    if (status != HAL_OK) {
        return status;
    }

    if ((readback & ~DRV8711_CTRL_RSTEP_MASK) != ctrl) {
        return HAL_ERROR;
    }

    driver->expected_mode_bits = ctrl & DRV8711_CTRL_MODE_MASK;
    driver->microstep_configured = true;

    return HAL_OK;
}

HAL_StatusTypeDef DRV8711_SetCurrentLimit(DRV8711_Handle *driver, uint16_t current_mA) {
    if (driver == NULL) {
        return HAL_ERROR;
    }

    driver->current_configured = false;
    if (current_mA == 0U || current_mA > DRV8711_MAX_CURRENT_MA) {
        return HAL_ERROR;
    }

    uint16_t ctrl;
    uint16_t torque_reg;
    uint16_t readback;

    HAL_StatusTypeDef status;

    // Read CTRL and ensure outputs are disabled.
    status = DRV8711_ReadRegister(driver, DRV8711_REG_CTRL, &ctrl);
    if (status != HAL_OK) {
        return status;
    }

    if (ctrl & DRV8711_CTRL_ENBL_MASK) {
        return HAL_BUSY;
    }

    // Start with the highest available gain.
    uint32_t gain = DRV8711_ISGAIN_MAX;
    uint16_t gain_config = DRV8711_ISGAIN_MAX_CONFIG;

    uint32_t torque_value = ((uint32_t)current_mA * 256U * gain * DRV8711_RSENSE_MOHM) / 2750000U;

    // Reduce gain until TORQUE fits within 8 bits.
    while (torque_value > DRV8711_TORQUE_MASK && gain > DRV8711_ISGAIN_MIN) {
        gain >>= 1;
        gain_config--;
        torque_value = ((uint32_t)current_mA * 256U * gain * DRV8711_RSENSE_MOHM) / 2750000U;
    }

    // Validate calculated TORQUE.
    if (torque_value == 0U || torque_value > DRV8711_TORQUE_MASK) {
        return HAL_ERROR;
    }

    // Read existing TORQUE register.
    status = DRV8711_ReadRegister(driver, DRV8711_REG_TORQUE, &torque_reg);
    if (status != HAL_OK) {
        return status;
    }

    // Configure the selected current-sense gain.
    ctrl &= ~DRV8711_CTRL_ISGAIN_MASK;
    ctrl &= ~DRV8711_CTRL_RSTEP_MASK;
    ctrl |= (gain_config << DRV8711_CTRL_ISGAIN_SHIFT);

    // Preserve stall sampling configuration.
    torque_reg &= DRV8711_SMPLTH_MASK;
    torque_reg |= (uint16_t)torque_value;

    // Write CTRL.
    status = DRV8711_WriteRegister(driver, DRV8711_REG_CTRL, ctrl);
    if (status != HAL_OK) {
        return status;
    }

    // Write TORQUE.
    status = DRV8711_WriteRegister(driver, DRV8711_REG_TORQUE, torque_reg);
    if (status != HAL_OK) {
        return status;
    }

    // Verify CTRL.
    status = DRV8711_ReadRegister(driver, DRV8711_REG_CTRL, &readback);
    if (status != HAL_OK) {
        return status;
    }

    if ((readback & ~DRV8711_CTRL_RSTEP_MASK) != ctrl) {
        return HAL_ERROR;
    }

    // Verify TORQUE.
    status = DRV8711_ReadRegister(driver, DRV8711_REG_TORQUE, &readback);
    if (status != HAL_OK) {
        return status;
    }

    if (readback != torque_reg) {
        return HAL_ERROR;
    }

    // Save verified configuration.
    driver->expected_isgain_bits = ctrl & DRV8711_CTRL_ISGAIN_MASK;
    driver->expected_torque_bits = torque_reg & DRV8711_TORQUE_MASK;
    driver->current_configured = true;
    return HAL_OK;
}

HAL_StatusTypeDef DRV8711_ReadFaultStatus(DRV8711_Handle *driver, DRV8711_FaultStatus *faults) {   
    if (faults == NULL) {
        return HAL_ERROR;
    }

    // Assume fault until read says otherwise
    *faults = (DRV8711_FaultStatus){0};
    faults->fault_active = true;

    if (driver == NULL || driver->fault_port == NULL || driver->fault_pin == 0U) {
        return HAL_ERROR;
    }

    // Check fault pin
    faults->fault_pin_active = HAL_GPIO_ReadPin(driver->fault_port, driver->fault_pin) == GPIO_PIN_RESET;

    // Read status register
    HAL_StatusTypeDef status = DRV8711_ReadRegister(driver, DRV8711_REG_STATUS, &faults->raw_status);
    if (status != HAL_OK) {
        return status;
    }

    // Reject an all-ones SPI response.
    if (faults->raw_status == 0x0FFFU) {
        return HAL_ERROR;
    }
    
    // Extract hardware fault and stall detection bits
    faults->fault_flags = faults->raw_status & DRV8711_STATUS_FAULT_MASK;
    faults->stall_flags = faults->raw_status & DRV8711_STATUS_STALL_MASK;

    // Determine hardware fault status
    faults->fault_active = faults->fault_pin_active || (faults->fault_flags != 0U);

    // Determine stall status
    faults->stall_detected = (faults->stall_flags != 0U);

    return HAL_OK;
}

HAL_StatusTypeDef DRV8711_ClearFaults(DRV8711_Handle *driver) {
    if (driver == NULL || driver->sleep_port == NULL || driver->sleep_pin == 0U) {
        return HAL_ERROR;
    }

    uint16_t ctrl;
    uint16_t clear_mask;

    DRV8711_FaultStatus faults;
    HAL_StatusTypeDef status;

    // Require the motor to be stationary.
    if (driver->stepping || driver->finite_move_active || driver->profile_active) {
        return HAL_BUSY;
    }

    // Require the driver to be awake.
    if (HAL_GPIO_ReadPin(driver->sleep_port, driver->sleep_pin) == GPIO_PIN_RESET) {
        return HAL_BUSY;
    }

    // Verify outputs are disabled.
    status = DRV8711_ReadRegister(driver, DRV8711_REG_CTRL, &ctrl);
    if (status != HAL_OK) {
        return status;
    }

    if (ctrl & DRV8711_CTRL_ENBL_MASK) {
        return HAL_BUSY;
    }

    // Read current fault state.
    status = DRV8711_ReadFaultStatus(driver, &faults);
    if (status != HAL_OK) {
        return status;
    }

    // No electrical fault bits to clear.
    if (faults.fault_flags == 0U) {
        return faults.fault_active ? HAL_ERROR : HAL_OK;
    }

    // Clear observed electrical faults.
    // Preserve unobserved fault bits and STDLAT.
    clear_mask = (uint16_t)((DRV8711_STATUS_FAULT_MASK & ~faults.fault_flags) | DRV8711_STATUS_STDLAT);
    status = DRV8711_WriteRegister(driver, DRV8711_REG_STATUS, clear_mask);
    if (status != HAL_OK) {
        return status;
    }

    HAL_Delay(10);

    // Verify electrical fault state.
    status = DRV8711_ReadFaultStatus(driver, &faults);
    if (status != HAL_OK) {
        return status;
    }
    if (faults.fault_active) {
        return HAL_ERROR;
    }
    return HAL_OK;
}

HAL_StatusTypeDef DRV8711_Enable(DRV8711_Handle *driver) {
    if (DRV8711_MotionBlocked(driver)) {
        return HAL_ERROR;
    }

    if (driver == NULL || !driver->microstep_configured || !driver->current_configured || !driver->decay_configured) {
        return HAL_ERROR;
    }

    uint16_t ctrl;
    uint16_t torque_reg;
    uint16_t decay_reg;
    uint16_t readback;

    DRV8711_FaultStatus faults;
    HAL_StatusTypeDef status; 

    bool stall_monitor_disabled = driver->stall_configured && ((driver->stall_config_value & DRV8711_STALL_SDTHR_MASK) == 0U);


    status = DRV8711_ReadRegister(driver, DRV8711_REG_CTRL, &ctrl);
    if (status != HAL_OK) {
        return status;
    }

    // Verify microstep config
    if ((ctrl & DRV8711_CTRL_MODE_MASK) != driver->expected_mode_bits) {
        return HAL_ERROR;
    }

    // Verify current sense gain
    if ((ctrl & DRV8711_CTRL_ISGAIN_MASK) != driver->expected_isgain_bits) {
        return HAL_ERROR;
    }

    // Read torque
    status = DRV8711_ReadRegister(driver, DRV8711_REG_TORQUE, &torque_reg);
    if (status != HAL_OK) {
        return status; 
    }

    // Verify current limit config
    if ((torque_reg & DRV8711_TORQUE_MASK) != driver->expected_torque_bits) {
        return HAL_ERROR;
    }

    status = DRV8711_ReadRegister(driver, DRV8711_REG_DECAY, &decay_reg);
    if (status != HAL_OK) {
        return status;
    }
    if (decay_reg != driver->decay_config_value) {
        return HAL_ERROR;
    }

    // Ensure no faults or stalls
    status = DRV8711_ReadFaultStatus(driver,& faults);
    if (status != HAL_OK) {
        return status;
    }

    if (faults.fault_active || driver->stall_latched || (faults.stall_detected && !stall_monitor_disabled)) {
        return HAL_ERROR;
    }

    if (DRV8711_MotionBlocked(driver)) {
        return HAL_ERROR;
    }

    // Enable motor outputs.
    ctrl |= DRV8711_CTRL_ENBL_MASK;
    ctrl &= ~DRV8711_CTRL_RSTEP_MASK;

    status = DRV8711_WriteRegister(driver, DRV8711_REG_CTRL, ctrl);

    if (status != HAL_OK) {
        if (DRV8711_Disable(driver) != HAL_OK) {
            DRV8711_HandleFault(driver);
        }
        return status;
    }

    // Verify CTRL register.
    status = DRV8711_ReadRegister(driver, DRV8711_REG_CTRL, &readback);

    if (status != HAL_OK || (readback & ~DRV8711_CTRL_RSTEP_MASK) != ctrl) {
        if (DRV8711_Disable(driver) != HAL_OK) {
            DRV8711_HandleFault(driver);
        }
        return HAL_ERROR;
    }

    // Final fault verification.
    status = DRV8711_ReadFaultStatus(driver, &faults);

    if (status != HAL_OK || faults.fault_active || driver->stall_latched || (faults.stall_detected && !stall_monitor_disabled) || DRV8711_MotionBlocked(driver)) {
        if (DRV8711_Disable(driver) != HAL_OK) {
            DRV8711_HandleFault(driver);
        }
        return HAL_ERROR;
    }

    return HAL_OK;
}

HAL_StatusTypeDef DRV8711_Disable(DRV8711_Handle *driver) {
    uint16_t ctrl;
    uint16_t readback;

    HAL_StatusTypeDef status;

    status = DRV8711_ReadRegister(driver, DRV8711_REG_CTRL, &ctrl);
    if (status != HAL_OK) {
        return status;
    }

    ctrl &= ~DRV8711_CTRL_ENBL_MASK;
    ctrl &= ~DRV8711_CTRL_RSTEP_MASK;

    status = DRV8711_WriteRegister(driver, DRV8711_REG_CTRL, ctrl);
    if (status != HAL_OK) {
        return status;
    }

    status = DRV8711_ReadRegister(driver, DRV8711_REG_CTRL, &readback);
    if (status != HAL_OK) {
        return status;
    }

    if (readback & DRV8711_CTRL_ENBL_MASK) {
        return HAL_ERROR;
    }

    return HAL_OK;
}

HAL_StatusTypeDef DRV8711_SetDirection(DRV8711_Handle *driver, DRV8711_Direction direction) {
    if (driver == NULL || driver->dir_port == NULL || driver->dir_pin == 0U) {
        return HAL_ERROR;
    }

    GPIO_PinState pin_state;

    switch (direction) {
        case DRV8711_DIRECTION_FORWARD:
            pin_state = GPIO_PIN_SET;
            break;

        case DRV8711_DIRECTION_REVERSE:
            pin_state = GPIO_PIN_RESET;
            break;

        default: 
            return HAL_ERROR;
    }

    HAL_GPIO_WritePin(driver->dir_port, driver->dir_pin, pin_state);
    if (HAL_GPIO_ReadPin(driver->dir_port, driver->dir_pin) != pin_state) {
        return HAL_ERROR;
    }

    return HAL_OK;
}

HAL_StatusTypeDef DRV8711_SetStepFrequency(DRV8711_Handle *driver, uint32_t frequency_hz) {
    if (driver == NULL || driver->htim == NULL || driver->htim->Instance == NULL || frequency_hz == 0U || frequency_hz > DRV8711_STEP_MAX_HZ) {
        return HAL_ERROR;
    }

    // Verify timer channerl
    TIM_HandleTypeDef *htim = driver->htim;
    if (!IS_TIM_CCX_INSTANCE(htim->Instance, driver->tim_channel)) {
        return HAL_ERROR;
    }

    // Don't modify while stepping
    if (driver->stepping || htim->Instance->CR1 & TIM_CR1_CEN) {
        return HAL_BUSY;
    }

    // Verify timer runs at 1Mhz
    uint32_t prescaler = htim->Instance->PSC + 1U;
    if ((driver->timer_clock_hz / prescaler) != DRV8711_STEP_COUNTER_HZ || (driver->timer_clock_hz % prescaler) != 0U) {
        return HAL_ERROR;
    }

    uint32_t period_ticks = (DRV8711_STEP_COUNTER_HZ + frequency_hz - 1U) / frequency_hz;
    if (period_ticks < DRV8711_STEP_MIN_TICKS || period_ticks > DRV8711_STEP_MAX_TICKS) {
        return HAL_ERROR;
    }

    uint32_t arr = period_ticks - 1U;
    uint32_t ccr = period_ticks / 2U;

    // Update PWM
    __HAL_TIM_SET_AUTORELOAD(htim, arr);
    __HAL_TIM_SET_COMPARE(htim, driver->tim_channel, ccr);

    htim->Instance->EGR = TIM_EGR_UG;

    // Reset counter and flags
    __HAL_TIM_SET_COUNTER(htim, 0U);
    __HAL_TIM_CLEAR_FLAG(htim, TIM_FLAG_UPDATE);

    driver->step_frequency_configured = true;
    return HAL_OK;
}

HAL_StatusTypeDef DRV8711_UpdateStepFrequency(DRV8711_Handle *driver, uint32_t frequency_hz) {
    if (DRV8711_MotionBlocked(driver)) {
        return HAL_ERROR;
    }
    
    if (driver == NULL || driver->htim == NULL || driver->htim->Instance == NULL || frequency_hz == 0U || frequency_hz > DRV8711_PROFILE_MAX_HZ) {
        return HAL_ERROR;
    }

    TIM_HandleTypeDef *htim = driver->htim;
    if (!IS_TIM_CCX_INSTANCE(htim->Instance, driver->tim_channel)) {
        return HAL_ERROR;
    }

    // Calculate new period
    uint32_t period_ticks = (DRV8711_STEP_COUNTER_HZ + frequency_hz - 1U) / frequency_hz;
    if (period_ticks < DRV8711_STEP_MIN_TICKS || period_ticks > DRV8711_STEP_MAX_TICKS) {
        return HAL_ERROR;
    }

    uint32_t arr = period_ticks - 1U;
    uint32_t ccr = period_ticks / 2U;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (DRV8711_MotionBlocked(driver)) {
        __set_PRIMASK(primask);
        return HAL_ERROR;
    }

    // Verify active configured timer
    if (!driver->step_frequency_configured || !driver->stepping || !(htim->Instance->CR1 & TIM_CR1_CEN)) {
        __set_PRIMASK(primask);
        return HAL_ERROR;
    }

    // Verify ARR preload enabled
    if (!(htim->Instance->CR1 & TIM_CR1_ARPE)) {
        __set_PRIMASK(primask);
        return HAL_ERROR;
    }

    uint32_t channel_index = driver->tim_channel >> 2U;
    uint32_t ccmr = (channel_index < 2U) ? htim->Instance->CCMR1 : htim->Instance->CCMR2;
    uint32_t preload_mask = TIM_CCMR1_OC1PE << ((channel_index % 2U) * 8U);

    if (!(ccmr & preload_mask)) {
        __set_PRIMASK(primask);
        return HAL_ERROR;
    }

    // Reject if update events are disabled
    if (htim->Instance->CR1 & TIM_CR1_UDIS) {
        __set_PRIMASK(primask);
        return HAL_BUSY;
    }

    // Prevent partial transfer
    SET_BIT(htim->Instance->CR1, TIM_CR1_UDIS);
    __HAL_TIM_SET_AUTORELOAD(htim, arr);
    __HAL_TIM_SET_COMPARE(htim, driver->tim_channel, ccr);

    // Allow new config to load at overflow
    CLEAR_BIT(htim->Instance->CR1, TIM_CR1_UDIS);
    __set_PRIMASK(primask);
    return HAL_OK;
}

HAL_StatusTypeDef DRV8711_StartStepping(DRV8711_Handle *driver) {
    if (DRV8711_MotionBlocked(driver)) {
        return HAL_ERROR;
    }
    
    if (driver == NULL || driver->htim == NULL || driver->htim->Instance == NULL) {
        return HAL_ERROR;
    }

    TIM_HandleTypeDef *htim = driver->htim;

    // Verify timer channel
    if (!IS_TIM_CCX_INSTANCE(htim->Instance, driver->tim_channel)){
        return HAL_ERROR;
    }

    // Reject if stepping
    if (driver->stepping || (htim->Instance->CR1 & TIM_CR1_CEN)) {
        return HAL_BUSY;
    }

    // Require frequency configured
    if (!driver->step_frequency_configured) {
        return HAL_ERROR;
    }

    // Reset timer counter
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (DRV8711_MotionBlocked(driver)) {
        __set_PRIMASK(primask);
        return HAL_ERROR;
    }

    // Reset timer counter.
    __HAL_TIM_SET_COUNTER(htim, 0U);
    __HAL_TIM_CLEAR_FLAG(htim, TIM_FLAG_UPDATE);

    // Start STEP pulses.
    HAL_StatusTypeDef status =
        HAL_TIM_PWM_Start(htim, driver->tim_channel);

    if (status == HAL_OK) {
        driver->stepping = true;
    }

    __set_PRIMASK(primask);
    return status;
}

HAL_StatusTypeDef DRV8711_StopStepping(DRV8711_Handle *driver) {
    if (driver == NULL || driver->htim == NULL || driver->htim->Instance == NULL) {
        return HAL_ERROR;
    }

    TIM_HandleTypeDef *htim = driver->htim;

    if (!IS_TIM_CCX_INSTANCE(htim->Instance, driver->tim_channel)) {
        return HAL_ERROR;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    bool was_finite = driver->finite_move_active;

    // Stop PWM and disable its compare interrupt.
    HAL_StatusTypeDef status = HAL_TIM_PWM_Stop_IT(htim, driver->tim_channel);

    if (status == HAL_OK && !(htim->Instance->CR1 & TIM_CR1_CEN)) {
        driver->stepping = false;
        __HAL_TIM_SET_COUNTER(htim, 0U);
        uint32_t cc_flag = TIM_FLAG_CC1 << (driver->tim_channel >> 2U);
        __HAL_TIM_CLEAR_FLAG(htim, cc_flag | TIM_FLAG_UPDATE);
    } else {
        status = HAL_ERROR;
    }

    // A manually interrupted movement is not complete.
    if (was_finite) {
        driver->finite_move_active = false;
        driver->profile_active = false;
        driver->move_complete = false;
        driver->move_status = HAL_ERROR;
    }

    __set_PRIMASK(primask);
    return status;
}

HAL_StatusTypeDef DRV8711_MoveSteps(DRV8711_Handle *driver, uint32_t steps) {
    if (DRV8711_MotionBlocked(driver)) {
        return HAL_ERROR;
    }

    if (driver == NULL || driver->htim == NULL || driver->htim->Instance == NULL || steps == 0U) {
        return HAL_ERROR;
    }

    TIM_HandleTypeDef *htim = driver->htim;
    if (!IS_TIM_CCX_INSTANCE(htim->Instance, driver->tim_channel) || !driver->step_frequency_configured) {
        return HAL_ERROR;
    }

    // Reject overlapping movements
    if (driver->stepping || driver->finite_move_active || (htim->Instance->CR1 & TIM_CR1_CEN)) {
        return HAL_BUSY;
    }

    uint32_t period_ticks = __HAL_TIM_GET_AUTORELOAD(htim) + 1U;
    if (period_ticks < 1000U) {
        return HAL_ERROR;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (DRV8711_MotionBlocked(driver)) {
        __set_PRIMASK(primask);
        return HAL_ERROR;
    }

    driver->steps_remaining = steps;
    driver->steps_completed = 0U;
    driver->stall_state = DRV8711_STALL_UNAVAILABLE;
    driver->stall_monitor_start_step = 0U;
    driver->finite_move_active = true;
    driver->move_complete = false;
    driver->move_status = HAL_BUSY;
    driver->stepping = true;

    __HAL_TIM_SET_COUNTER(htim, 0U);

    uint32_t cc_flag = TIM_FLAG_CC1 << (driver->tim_channel >> 2U);
    __HAL_TIM_CLEAR_FLAG(htim, cc_flag | TIM_FLAG_UPDATE);

    HAL_StatusTypeDef status = HAL_TIM_PWM_Start_IT(htim, driver->tim_channel);
    if (status != HAL_OK) {
        driver->finite_move_active = false;
        driver->stepping = false;
        driver->move_status = status;
    }

    __set_PRIMASK(primask);
    return status;
}

void DRV8711_StepCallback(DRV8711_Handle *driver)
{
    // Validate driver and timer.
    if (driver == NULL ||
        driver->htim == NULL ||
        driver->htim->Instance == NULL)
    {
        return;
    }

    // Ignore interrupts outside finite movements.
    if (!driver->finite_move_active ||
        !driver->stepping ||
        driver->steps_remaining == 0U)
    {
        return;
    }

    // Record completed pulse.
    driver->steps_remaining--;
    driver->steps_completed++;

    // Stop after the final pulse.
    if (driver->steps_remaining == 0U)
    {
        HAL_StatusTypeDef status = HAL_TIM_PWM_Stop_IT(
            driver->htim,
            driver->tim_channel
        );

        driver->finite_move_active = false;
        driver->profile_active = false;

        if (status != HAL_OK ||
            (driver->htim->Instance->CR1 & TIM_CR1_CEN))
        {
            driver->move_status = HAL_ERROR;
            driver->move_complete = false;
            return;
        }

        __HAL_TIM_SET_COUNTER(driver->htim, 0U);

        driver->stepping = false;
        driver->move_status = HAL_OK;
        driver->move_complete = true;

        return;
    }

    // Update frequency only for profiled movements.
    if (driver->profile_active) {
        uint32_t next_hz;

        HAL_StatusTypeDef status = DRV8711_CalculateProfileFrequency(driver->steps_completed, driver->profile_total_steps, driver->profile_start_hz, driver->profile_max_hz, driver->profile_acceleration, &next_hz);

        // Only update timer if frequency has changed.
        if (status == HAL_OK && next_hz != driver->profile_current_hz) {
            status = DRV8711_UpdateStepFrequency(driver, next_hz);
        }

        // Stop movement if profile update fails.
        if (status != HAL_OK) {
            HAL_StatusTypeDef stop_status = DRV8711_StopStepping(driver);
            driver->profile_active = false;
            driver->move_complete = false;
            driver->move_status = (stop_status == HAL_OK) ? status: HAL_ERROR;
            return;
        }

        driver->profile_current_hz = next_hz;

        // Track maximum configured frequency.
        if (next_hz > driver->profile_peak_hz) {
            driver->profile_peak_hz = next_hz;
        }
    }
}

HAL_StatusTypeDef DRV8711_CalculateProfileFrequency(uint32_t steps_completed, uint32_t total_steps, uint32_t start_hz, uint32_t max_hz, uint32_t acceleration, uint32_t *frequency_hz) {
    // All based on V^2 = Vo^2 + 2*a*s 
    if (frequency_hz == NULL || total_steps == 0U || steps_completed >= total_steps || acceleration == 0U || start_hz < DRV8711_PROFILE_MIN_HZ || start_hz > max_hz || max_hz > DRV8711_PROFILE_MAX_HZ) {
        return HAL_ERROR;
    }

    uint32_t accel_distance = steps_completed;
    uint32_t decel_distance = total_steps - 1U - steps_completed;

    // User the smaller to determine speed limits
    uint32_t ramp_distance = (accel_distance < decel_distance) ? accel_distance : decel_distance;

    // Squared values
    uint32_t start_squared = start_hz * start_hz;
    uint32_t max_squared = max_hz * max_hz;

    uint32_t allowed_increase = max_squared - start_squared;
    uint64_t increase_per_step = 2ULL * acceleration;

    // Clamp to max speed
    if (ramp_distance > allowed_increase / increase_per_step) {
        *frequency_hz = max_hz;
        return HAL_OK;
    }

    uint32_t frequency_squared = start_squared + (uint32_t)(increase_per_step * ramp_distance);
    *frequency_hz = DRV8711_IntegerSqrt(frequency_squared);
    return HAL_OK;
}

HAL_StatusTypeDef DRV8711_MoveProfile(DRV8711_Handle *driver, uint32_t total_steps, uint32_t start_hz, uint32_t max_hz, uint32_t acceleration) {
    if (DRV8711_MotionBlocked(driver)) {
        return HAL_ERROR;
    }
    
    if (driver == NULL || driver->htim == NULL || driver->htim->Instance == NULL) {
        return HAL_ERROR;
    }

    // Validate profile and get initial hz
    uint32_t initial_hz;
    HAL_StatusTypeDef status = DRV8711_CalculateProfileFrequency(0U, total_steps, start_hz, max_hz, acceleration, &initial_hz);
    if (status != HAL_OK) {
        return status;
    }

    // Only start with interrupts enabled
    if (__get_IPSR() != 0U || __get_PRIMASK() != 0U) {
        return HAL_ERROR;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (DRV8711_MotionBlocked(driver)) {
        __set_PRIMASK(primask);
        return HAL_ERROR;
    }

    // Reject overlapping movements
    if (driver->stepping || driver->finite_move_active || driver->profile_active || (driver->htim->Instance->CR1 & TIM_CR1_CEN)) {
        __set_PRIMASK(primask);
        return HAL_BUSY;
    }

    // Config starting frequency
    status = DRV8711_SetStepFrequency(driver, initial_hz);
    if (status != HAL_OK) {
        __set_PRIMASK(primask);
        return status;
    }

    // Store movement profile
    driver->profile_total_steps = total_steps;
    driver->profile_start_hz = start_hz;
    driver->profile_max_hz = max_hz;
    driver->profile_acceleration = acceleration;
    driver->profile_current_hz = initial_hz;
    driver->profile_peak_hz = initial_hz;
    driver->profile_active = true;

    status = DRV8711_MoveSteps(driver, total_steps);
    if (status != HAL_OK) {
        driver->profile_active = false;
        driver->move_complete = false;
        driver->move_status = status;
    }

    __set_PRIMASK(primask);
    return status;
}

void DRV8711_HandleFault(DRV8711_Handle *driver) {
    if (driver == NULL || driver->sleep_port == NULL) {
        return;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    // Latch fault
    driver->fault_latched = true;
    driver->fault_pending = true;
    driver->fault_generation++;
    driver->position_uncertain = true;
    driver->stall_configured = false;
    driver->decay_configured = false;
    if (!driver->stall_latched) {
        driver->stall_state = DRV8711_STALL_UNAVAILABLE;
    }

    // Disable hardware power stage
    HAL_GPIO_WritePin(driver->sleep_port, driver->sleep_pin, GPIO_PIN_RESET);

    // Stop generating STEP pulses
    driver->fault_stop_status = DRV8711_StopStepping(driver);

    // Abort current movement
    driver->finite_move_active = false;
    driver->profile_active = false;
    driver->move_complete = false;
    driver->move_status = HAL_ERROR;

    // Validate config for recovery
    driver->microstep_configured = false;
    driver->current_configured = false;
    driver->step_frequency_configured = false;

    __set_PRIMASK(primask);
}

HAL_StatusTypeDef DRV8711_ServiceFault(DRV8711_Handle *driver, DRV8711_FaultStatus *faults) {
    if (driver == NULL || faults == NULL) {
        return HAL_ERROR;
    }

    if (!driver->fault_pending) {
        return HAL_OK;
    }

    uint32_t generation = driver->fault_generation; 

    // Read and preserve HW fault info
    HAL_StatusTypeDef status = DRV8711_ReadFaultStatus(driver, faults);

    // Clear ENBL while the device stays asleep
    HAL_StatusTypeDef disable_status = DRV8711_Disable(driver);
    if (status != HAL_OK) {
        return status;
    }
    if (disable_status != HAL_OK) {
        return disable_status;
    }
    if (driver->fault_stop_status != HAL_OK) {
        return HAL_ERROR;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    // Don't acknowledge newer fault prematurely
    if (driver->fault_generation == generation) {
        driver->fault_pending = false;
    }

    __set_PRIMASK(primask);
    return HAL_OK;
}

static HAL_StatusTypeDef DRV8711_RecoverInternal(DRV8711_Handle *driver, DRV8711_MicrostepMode mode, uint16_t current_mA, bool recovering_stall) {
    if (driver == NULL || driver->sleep_port == NULL || driver->fault_port == NULL || driver->stall_latched != recovering_stall) {
        return HAL_ERROR;
    }

    if (!driver->fault_latched) {
        return recovering_stall ? HAL_ERROR : HAL_OK;
    }

    if (driver->fault_pending || driver->stepping) {
        return HAL_BUSY;
    }

    HAL_StatusTypeDef status;
    DRV8711_FaultStatus faults;
    uint32_t generation = driver->fault_generation;

    status = DRV8711_Disable(driver);
    if (status != HAL_OK) {
        goto recovery_failed;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    // Reject recovery if another fault comes in
    if (driver->fault_generation != generation) {
        __set_PRIMASK(primask);
        status = HAL_ERROR;
        goto recovery_failed;
    }

    HAL_GPIO_WritePin(driver->sleep_port, driver->sleep_pin, GPIO_PIN_SET);
    __set_PRIMASK(primask);
    HAL_Delay(10);

    // Clear previously latched HW faults
    status = DRV8711_ClearFaults(driver);
    if (status != HAL_OK) {
        goto recovery_failed;
    }

    // Restore microstepping config
    status = DRV8711_SetMicrostepping(driver, mode);
    if (status != HAL_OK) {
        goto recovery_failed;
    }

    // Restore current limit
    status = DRV8711_SetCurrentLimit(driver, current_mA);
    if (status != HAL_OK) {
        goto recovery_failed;
    }

    status = DRV8711_ApplyDecayConfig(driver, driver->decay_config_value);
    if (status != HAL_OK) {
        goto recovery_failed;
    }

    if (driver->stall_config_saved) {
        uint16_t config = driver->stall_config_value;
        uint8_t threshold = (uint8_t)(config & DRV8711_STALL_SDTHR_MASK);
        uint8_t sample_config = (uint8_t)((config & DRV8711_STALL_SDCNT_MASK) >> DRV8711_STALL_SDCNT_SHIFT);
        uint8_t divider_config = (uint8_t)((config & DRV8711_STALL_VDIV_MASK) >> DRV8711_STALL_VDIV_SHIFT);
        status = DRV8711_ConfigureStallDetection(driver, threshold, sample_config, divider_config);
        if (status != HAL_OK) {
            goto recovery_failed;
        }
    }

    // Clear hardware stall history separately.
    status = DRV8711_ClearStall(driver);

    if (status != HAL_OK) {
        goto recovery_failed;
    }

    // Verify final HW fault state
    status = DRV8711_ReadFaultStatus(driver, &faults);
    if (status != HAL_OK) {
        goto recovery_failed;
    }
    if (faults.fault_active || faults.stall_detected) {
        status = HAL_ERROR;
        goto recovery_failed;
    }

    // Final check
    primask = __get_PRIMASK();
    __disable_irq();

    if (driver->fault_generation != generation || HAL_GPIO_ReadPin(driver->fault_port, driver->fault_pin) == GPIO_PIN_RESET) {
        __set_PRIMASK(primask);
        status = HAL_ERROR;
        goto recovery_failed;
    }

    driver->fault_latched = false;
    driver->fault_pending = false;

    driver->stall_latched = false;
    driver->stall_state = DRV8711_STALL_UNAVAILABLE;
    driver->stall_monitor_start_step = 0U;

    __set_PRIMASK(primask);

    return HAL_OK;

    recovery_failed:
        // Return to sleep
        HAL_GPIO_WritePin(driver->sleep_port, driver->sleep_pin, GPIO_PIN_RESET);
        driver->microstep_configured = false;
        driver->current_configured = false;
        driver->step_frequency_configured = false;
        driver->stall_configured = false;
        driver->decay_configured = false;
        driver->stall_state = driver->stall_latched ? DRV8711_STALL_CONFIRMED : DRV8711_STALL_UNAVAILABLE;
        return status;
}

HAL_StatusTypeDef DRV8711_ClearStall(DRV8711_Handle *driver) {
    if (driver == NULL) {
        return HAL_ERROR;
    }

    uint16_t ctrl;
    DRV8711_FaultStatus faults;
    HAL_StatusTypeDef status;

    if (driver->stepping || driver->finite_move_active || driver->profile_active) {
        return HAL_BUSY;
    }

    status = DRV8711_ReadRegister(driver, DRV8711_REG_CTRL, &ctrl);
    if (status != HAL_OK) {
        return status;
    }
    if (ctrl & DRV8711_CTRL_ENBL_MASK) {
        return HAL_BUSY;
    }

    status = DRV8711_ReadFaultStatus(driver, &faults);
    if (status != HAL_OK) {
        return status;
    }
    if (faults.fault_active) {
        return HAL_ERROR;
    }

    if (!(faults.raw_status & DRV8711_STATUS_STDLAT)) {
        return HAL_OK;
    }
    
    status = DRV8711_WriteRegister(driver, DRV8711_REG_STATUS, DRV8711_STATUS_FAULT_MASK);
    if (status != HAL_OK) {
        return status;
    }

    status = DRV8711_ReadFaultStatus(driver, &faults);
    if (status != HAL_OK) {
        return status;
    }

    if ((faults.raw_status & DRV8711_STATUS_STDLAT) || faults.fault_active) {
        return HAL_ERROR;
    }
    return HAL_OK;
}

HAL_StatusTypeDef DRV8711_ConfigureStallDetection(DRV8711_Handle *driver, uint8_t threshold, uint8_t sample_count_config, uint8_t voltage_divider_config) {
    if (driver == NULL || driver->sleep_port == NULL || driver->sleep_pin == 0U || sample_count_config > 3U || voltage_divider_config > 3U) {
        return HAL_ERROR;
    }

    if (driver->stepping || driver->finite_move_active || driver->profile_active || (HAL_GPIO_ReadPin(driver->sleep_port, driver->sleep_pin) == GPIO_PIN_RESET)) {
        return HAL_BUSY;
    }

    uint16_t ctrl;
    uint16_t stall_config;
    uint16_t readback;
    HAL_StatusTypeDef status;

    status = DRV8711_ReadRegister(driver, DRV8711_REG_CTRL, &ctrl);
    if (status != HAL_OK) {
        return status;
    }
    if (ctrl & DRV8711_CTRL_ENBL_MASK) {
        return HAL_BUSY;
    }
    if (ctrl & DRV8711_CTRL_EXSTALL_MASK) {
        return HAL_ERROR;
    }

    stall_config =((uint16_t)threshold & DRV8711_STALL_SDTHR_MASK) | (((uint16_t)sample_count_config << DRV8711_STALL_SDCNT_SHIFT) & DRV8711_STALL_SDCNT_MASK) | (((uint16_t)voltage_divider_config << DRV8711_STALL_VDIV_SHIFT) & DRV8711_STALL_VDIV_MASK);
    driver->stall_configured = false;
    status = DRV8711_WriteRegister(driver, DRV8711_REG_STALL, stall_config);
    if (status != HAL_OK) {
        return status;
    }

    status = DRV8711_ReadRegister(driver, DRV8711_REG_STALL, &readback);
    if (status != HAL_OK) {
        return status;
    }
    if (readback != stall_config) {
        return HAL_ERROR;
    }

    driver->stall_config_value = stall_config;
    driver->stall_configured = true;
    driver->stall_config_saved = true;
    driver->stall_state = DRV8711_STALL_UNAVAILABLE;
    driver->stall_monitor_start_step = 0U;

    return HAL_OK;
}

HAL_StatusTypeDef DRV8711_HandleStall(DRV8711_Handle *driver, const DRV8711_FaultStatus *faults, const DRV8711_StallQualification *qualification) {
    if (driver == NULL || faults == NULL) {
        return HAL_ERROR;
    }

    HAL_StatusTypeDef status = HAL_OK;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    driver->stall_history |= faults->stall_flags;
    if (faults->fault_active) {
        if (!driver->fault_latched) {
            DRV8711_HandleFault(driver);
        }
        status = HAL_ERROR;
        goto done;
    }

    if (driver->stall_latched) {
        driver->stall_state = DRV8711_STALL_CONFIRMED;
        status = HAL_ERROR;
        goto done;
    }

    if (driver->fault_latched) {
        driver->stall_state = DRV8711_STALL_UNAVAILABLE;
        status = HAL_ERROR;
        goto done;
    }

    uint32_t mode = (driver->expected_mode_bits & DRV8711_CTRL_MODE_MASK) >> DRV8711_CTRL_MODE_SHIFT;
    if (!driver->stall_configured || !driver->microstep_configured || !driver->stepping || !driver->profile_active || qualification == NULL || mode == DRV8711_MICROSTEP_FULL || mode > DRV8711_MICROSTEP_256 || (driver->stall_config_value & DRV8711_STALL_SDTHR_MASK) == 0U) {
        driver->stall_state = DRV8711_STALL_UNAVAILABLE;
        driver->stall_monitor_start_step = 0U;
        goto done;
    }

    if (mode != (uint32_t)qualification->mode || qualification->min_frequency_hz == 0U || qualification->max_frequency_hz < qualification->min_frequency_hz || driver->profile_current_hz < qualification->min_frequency_hz || driver->profile_current_hz > qualification->max_frequency_hz) {
        driver->stall_state = DRV8711_STALL_UNAVAILABLE;
        driver->stall_monitor_start_step = 0U;
        goto done;
    }

    if (driver->stall_state == DRV8711_STALL_UNAVAILABLE) {
        driver->stall_monitor_start_step = driver->steps_completed;
        driver->stall_state = DRV8711_STALL_MONITORING;
        goto done;
    }

    if (driver->stall_state == DRV8711_STALL_MONITORING) {
        uint32_t sample_config = (driver->stall_config_value & DRV8711_STALL_SDCNT_MASK) >> DRV8711_STALL_SDCNT_SHIFT;
        uint32_t sample_count = 1U << sample_config;
        uint32_t microstep_ratio = 1U << mode;
        uint32_t required_steps = (sample_count + 1U) * microstep_ratio;
        uint32_t elapsed_steps = driver->steps_completed - driver->stall_monitor_start_step;
        if (elapsed_steps >= required_steps) {
            driver->stall_state = DRV8711_STALL_ARMED;
        }
        goto done;
    }

    if (driver->stall_state == DRV8711_STALL_ARMED) {
        if (faults->raw_status & DRV8711_STATUS_STD) {
            driver->stall_state = DRV8711_STALL_CONFIRMED;
            driver->stall_latched = true;
            driver->position_uncertain = true;
            DRV8711_HandleFault(driver);
            status = HAL_ERROR;
        }
    }

    done:
        __set_PRIMASK(primask);
        return status;
}

HAL_StatusTypeDef DRV8711_RecoverFault(DRV8711_Handle *driver, DRV8711_MicrostepMode mode, uint16_t current_mA) {
    return DRV8711_RecoverInternal(driver, mode, current_mA, false);
}

HAL_StatusTypeDef DRV8711_RecoverStall(DRV8711_Handle *driver, DRV8711_MicrostepMode mode, uint16_t current_mA) {
    return DRV8711_RecoverInternal(driver, mode, current_mA, true);
}

HAL_StatusTypeDef DRV8711_ResetHardware(DRV8711_Handle *driver, DRV8711_FaultStatus *before_reset) {
    if (driver == NULL || before_reset == NULL || driver->reset_port == NULL || driver->reset_pin == 0U || driver->sleep_port == NULL || driver->sleep_pin == 0U) {
        return HAL_ERROR;
    }

    if (driver->stepping || driver->finite_move_active || driver->profile_active) {
        return HAL_BUSY;
    }

    if (driver->fault_latched || driver->stall_latched) {
        return HAL_ERROR;
    }

    // Keep driver asleep.
    HAL_GPIO_WritePin(driver->sleep_port, driver->sleep_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(driver->reset_port, driver->reset_pin, GPIO_PIN_RESET);

    // Capture existing hardware status.
    HAL_StatusTypeDef status = DRV8711_ReadFaultStatus(driver, before_reset);
    if (status != HAL_OK) {
        return status;
    }

    driver->stall_history |= before_reset->stall_flags;

    // Reject electrical faults other than UVLO.
    if ((before_reset->fault_flags & ~DRV8711_STATUS_UVLO) != 0U) {
        return HAL_ERROR;
    }

    // Reject unexplained active FAULT pin.
    if (before_reset->fault_pin_active && before_reset->fault_flags != DRV8711_STATUS_UVLO) {
        return HAL_ERROR;
    }

    // Disable outputs before waking.
    status = DRV8711_Disable(driver);
    if (status != HAL_OK) {
        return status;
    }

    // Invalidate existing configuration.
    driver->microstep_configured = false;
    driver->current_configured = false;
    driver->step_frequency_configured = false;
    driver->stall_configured = false;
    driver->decay_configured = false;

    driver->position_uncertain = true;
    driver->stall_state = DRV8711_STALL_UNAVAILABLE;
    driver->stall_monitor_start_step = 0U;

    // Wake driver.
    HAL_GPIO_WritePin( driver->sleep_port, driver->sleep_pin, GPIO_PIN_SET);
    HAL_Delay(10);

    // Check whether the undervoltage condition has resolved.
    DRV8711_FaultStatus wake_faults = {0};
    status = DRV8711_ReadFaultStatus(driver, &wake_faults);
    if (status != HAL_OK || wake_faults.fault_pin_active || (wake_faults.fault_flags & ~DRV8711_STATUS_UVLO) != 0U) {
        goto reset_failed;
    }

    // Assert RESET.
    HAL_GPIO_WritePin(driver->reset_port, driver->reset_pin, GPIO_PIN_SET);
    HAL_Delay(10);

    // Release RESET.
    HAL_GPIO_WritePin(driver->reset_port, driver->reset_pin, GPIO_PIN_RESET);
    HAL_Delay(10);

    // Verify outputs remain disabled.
    uint16_t ctrl;
    status = DRV8711_ReadRegister(driver, DRV8711_REG_CTRL, &ctrl);
    if (status != HAL_OK || (ctrl & DRV8711_CTRL_ENBL_MASK)) {
        goto reset_failed;
    }

    return HAL_OK;

reset_failed:
    HAL_GPIO_WritePin(driver->sleep_port, driver->sleep_pin, GPIO_PIN_RESET);
    return HAL_ERROR;
}