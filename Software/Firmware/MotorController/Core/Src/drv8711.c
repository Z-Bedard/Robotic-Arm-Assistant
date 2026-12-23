#include "drv8711.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_def.h"
#include "stm32f4xx_hal_gpio.h"
#include <stddef.h>
#include <stdint.h>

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
#define DRV8711_ISGAIN            20U
#define DRV8711_ISGAIN_CONFIG     2U
#define DRV8711_MAX_CURRENT_MA    4000U


HAL_StatusTypeDef DRV8711_Init(DRV8711_Handle *driver) {
    if (driver == NULL || driver->hspi == NULL || driver->cs_port == NULL) {
        return HAL_ERROR;
    }

    HAL_GPIO_WritePin(driver->cs_port, driver->cs_pin, GPIO_PIN_RESET);
    return HAL_OK;
}

static HAL_StatusTypeDef DRV8711_Transfer(DRV8711_Handle *driver, uint16_t tx_data, uint16_t *rx_data) {
    uint8_t tx_buffer[2];
    uint8_t rx_buffer[2];

    tx_buffer[0] = (uint8_t)(tx_data >> 8);
    tx_buffer[1] = (uint8_t)(tx_data & 0xFFU);

    // Select the driver (active HIGH).
    HAL_GPIO_WritePin(driver->cs_port, driver->cs_pin, GPIO_PIN_SET);

    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(driver->hspi, tx_buffer, rx_buffer, 2, DRV8711_TIMEOUT_MS);

    // Deselect the driver.
    HAL_GPIO_WritePin(driver->cs_port, driver->cs_pin, GPIO_PIN_RESET);

    if (status == HAL_OK && rx_data != NULL) {
        *rx_data = ((uint16_t)rx_buffer[0] << 8) | rx_buffer[1];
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

HAL_StatusTypeDef DRV8711_SetMicrostepping(DRV8711_Handle *driver, DRV8711_MicrostepMode mode) {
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

    return HAL_OK;
}

HAL_StatusTypeDef DRV8711_SetCurrentLimit(DRV8711_Handle *driver, uint16_t current_mA) {
    if (current_mA == 0 || current_mA > DRV8711_MAX_CURRENT_MA) {
        return HAL_ERROR;
    }

    uint16_t ctrl;
    uint16_t torque_reg;
    uint16_t readback;

    HAL_StatusTypeDef status;
    status = DRV8711_ReadRegister(driver, DRV8711_REG_CTRL, &ctrl);
    if (status != HAL_OK) {
        return status;
    }

    if (ctrl & DRV8711_CTRL_ENBL_MASK) {
        return HAL_BUSY;
    }

    // Calculate and validate theoretical torque
    uint32_t torque_value = ((uint32_t)current_mA * 256U * DRV8711_ISGAIN * DRV8711_RSENSE_MOHM) / 2750000U;
    if (torque_value == 0U || torque_value > DRV8711_TORQUE_MASK) {
        return HAL_ERROR;
    }

    status = DRV8711_ReadRegister(driver, DRV8711_REG_TORQUE, &torque_reg);
    if (status != HAL_OK) {
        return status;
    }

    ctrl &= ~DRV8711_CTRL_ISGAIN_MASK;
    ctrl &= ~DRV8711_CTRL_RSTEP_MASK;
    ctrl |= (DRV8711_ISGAIN_CONFIG << DRV8711_CTRL_ISGAIN_SHIFT);

    torque_reg &= DRV8711_SMPLTH_MASK;
    torque_reg |= (uint16_t)torque_value;

    // Write updated ctrl
    status = DRV8711_WriteRegister(driver, DRV8711_REG_CTRL, ctrl);
    if (status != HAL_OK) {
        return status;
    }

    // Write updated torque
    status = DRV8711_WriteRegister(driver, DRV8711_REG_TORQUE, torque_reg);
    if (status != HAL_OK) {
        return status;
    }

    // Verify ctrl
    status = DRV8711_ReadRegister(driver, DRV8711_REG_CTRL, &readback);
    if (status != HAL_OK) {
        return status;
    }
    if ((readback & ~DRV8711_CTRL_RSTEP_MASK) != ctrl) {
        return HAL_ERROR;
    }

    // Verify Torque
    status = DRV8711_ReadRegister(driver, DRV8711_REG_TORQUE, &readback);
    if (status != HAL_OK) {
        return status;
    }
    if(readback != torque_reg) {
        return HAL_ERROR;
    }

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
    uint16_t ctrl;
    DRV8711_FaultStatus faults;
    HAL_StatusTypeDef status;

    // Read ctrl reg
    status = DRV8711_ReadRegister(driver, DRV8711_REG_CTRL, &ctrl);
    if (status != HAL_OK) {
        return status;
    }

    // Don't clear faults while outputs are enabled
    if (ctrl & DRV8711_CTRL_ENBL_MASK) {
        return HAL_BUSY;
    }

    // Read fault state
    status = DRV8711_ReadFaultStatus(driver, &faults);
    if (status != HAL_OK) {
        return status;
    }

    // No faults just exit
    if (!faults.fault_active && !faults.stall_detected) {
        return HAL_OK;
    }

    // Clear writeable faults
    status = DRV8711_WriteRegister(driver, DRV8711_REG_STATUS, 0x0000U);
    if (status != HAL_OK) {
        return status;
    }
    
    HAL_Delay(10);

    // Confirm faults cleared
    status = DRV8711_ReadFaultStatus(driver, &faults);
    if (status != HAL_OK) {
        return status;
    }

    if (faults.fault_active || faults.stall_detected) {
        return HAL_ERROR;
    }

    return HAL_OK;
}