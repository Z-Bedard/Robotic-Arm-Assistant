#ifndef DRV8711_H
#define DRV8711_H

#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_def.h"
#include <stdint.h>
#include <stdbool.h>

/* Register addresses */

typedef enum {
    DRV8711_REG_CTRL   = 0x00,
    DRV8711_REG_TORQUE = 0x01,
    DRV8711_REG_OFF    = 0x02,
    DRV8711_REG_BLANK  = 0x03,
    DRV8711_REG_DECAY  = 0x04,
    DRV8711_REG_STALL  = 0x05,
    DRV8711_REG_DRIVE  = 0x06,
    DRV8711_REG_STATUS = 0x07
} DRV8711_Register;

typedef enum {
    DRV8711_MICROSTEP_FULL = 0,
    DRV8711_MICROSTEP_2   = 1,
    DRV8711_MICROSTEP_4   = 2,
    DRV8711_MICROSTEP_8   = 3,
    DRV8711_MICROSTEP_16  = 4,
    DRV8711_MICROSTEP_32  = 5,
    DRV8711_MICROSTEP_64  = 6,
    DRV8711_MICROSTEP_128 = 7,
    DRV8711_MICROSTEP_256 = 8
} DRV8711_MicrostepMode;

/* Hardware configuration */

typedef struct {
    SPI_HandleTypeDef *hspi;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
} DRV8711_Handle;

/* Public function declarations */

HAL_StatusTypeDef DRV8711_Init(DRV8711_Handle *driver);
HAL_StatusTypeDef DRV8711_WriteRegister(DRV8711_Handle *driver, DRV8711_Register reg, uint16_t data);
HAL_StatusTypeDef DRV8711_ReadRegister(DRV8711_Handle *driver, DRV8711_Register reg, uint16_t *data);

HAL_StatusTypeDef DRV8711_SetMicrostepping(DRV8711_Handle *driver, DRV8711_MicrostepMode mode);
HAL_StatusTypeDef DRV8711_SetCurrentLimit(DRV8711_Handle *driver, uint16_t current_mA);

#endif