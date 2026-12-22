#include "drv8711.h"
#include <stddef.h>

#define DRV8711_READ_BIT   0x8000U
#define DRV8711_DATA_MASK  0x0FFFU
#define DRV8711_ADDR_SHIFT 12U
#define DRV8711_TIMEOUT_MS 10U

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