#ifndef DRV8711_H
#define DRV8711_H

#include "stm32f401xe.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_def.h"
#include "stm32f4xx_hal_tim.h"
#include <stdint.h>
#include <stdbool.h>

// Fault values
#define DRV8711_STATUS_OTS       0x0001U
#define DRV8711_STATUS_AOCP      0x0002U
#define DRV8711_STATUS_BOCP      0x0004U
#define DRV8711_STATUS_APDF      0x0008U
#define DRV8711_STATUS_BPDF      0x0010U
#define DRV8711_STATUS_UVLO      0x0020U
#define DRV8711_STATUS_STD       0x0040U
#define DRV8711_STATUS_STDLAT    0x0080U

#define DRV8711_STATUS_FAULT_MASK 0x003FU
#define DRV8711_STATUS_STALL_MASK 0x00C0U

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

typedef enum {
    DRV8711_DIRECTION_FORWARD = 0,
    DRV8711_DIRECTION_REVERSE = 1
} DRV8711_Direction;

/* Hardware configuration */

typedef struct {
    SPI_HandleTypeDef *hspi;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
    GPIO_TypeDef *fault_port;
    uint16_t fault_pin;
    GPIO_TypeDef *dir_port;
    uint16_t dir_pin;
    bool microstep_configured;
    bool current_configured;
    uint16_t expected_mode_bits;
    uint16_t expected_torque_bits;
    TIM_HandleTypeDef *htim;
    uint32_t tim_channel;
    uint32_t timer_clock_hz;
    bool step_frequency_configured;
    volatile bool stepping;
    volatile uint32_t steps_remaining;
    volatile uint32_t steps_completed;
    volatile bool finite_move_active;
    volatile bool move_complete;
    volatile HAL_StatusTypeDef move_status;
    volatile bool profile_active;
    uint32_t profile_total_steps;
    uint32_t profile_start_hz;
    uint32_t profile_max_hz;
    uint32_t profile_acceleration;
    volatile uint32_t profile_current_hz;
    volatile uint32_t profile_peak_hz;
    GPIO_TypeDef *sleep_port;
    uint16_t sleep_pin;
    volatile bool fault_latched;
    volatile bool fault_pending;
    volatile uint32_t fault_generation;
    volatile HAL_StatusTypeDef fault_stop_status;
} DRV8711_Handle;

typedef struct {
    uint16_t raw_status;
    uint16_t fault_flags;
    uint16_t stall_flags;
    bool fault_pin_active;
    bool fault_active;
    bool stall_detected;
} DRV8711_FaultStatus;

/* Public function declarations */

HAL_StatusTypeDef DRV8711_Init(DRV8711_Handle *driver);
HAL_StatusTypeDef DRV8711_WriteRegister(DRV8711_Handle *driver, DRV8711_Register reg, uint16_t data);
HAL_StatusTypeDef DRV8711_ReadRegister(DRV8711_Handle *driver, DRV8711_Register reg, uint16_t *data);

HAL_StatusTypeDef DRV8711_SetMicrostepping(DRV8711_Handle *driver, DRV8711_MicrostepMode mode);
HAL_StatusTypeDef DRV8711_SetCurrentLimit(DRV8711_Handle *driver, uint16_t current_mA);
HAL_StatusTypeDef DRV8711_ReadFaultStatus(DRV8711_Handle *driver, DRV8711_FaultStatus *faults);
HAL_StatusTypeDef DRV8711_ClearFaults(DRV8711_Handle *driver);

HAL_StatusTypeDef DRV8711_Enable(DRV8711_Handle *driver);
HAL_StatusTypeDef DRV8711_Disable(DRV8711_Handle *driver);

HAL_StatusTypeDef DRV8711_SetDirection(DRV8711_Handle *driver, DRV8711_Direction direction);
HAL_StatusTypeDef DRV8711_SetStepFrequency(DRV8711_Handle *driver, uint32_t frequency_hz);
HAL_StatusTypeDef DRV8711_UpdateStepFrequency(DRV8711_Handle *driver, uint32_t frequency_hz);
HAL_StatusTypeDef DRV8711_StartStepping(DRV8711_Handle *driver);
HAL_StatusTypeDef DRV8711_StopStepping(DRV8711_Handle *driver);
HAL_StatusTypeDef DRV8711_MoveSteps(DRV8711_Handle *driver, uint32_t steps);
HAL_StatusTypeDef DRV8711_CalculateProfileFrequency(uint32_t steps_completed, uint32_t total_steps, uint32_t start_hz, uint32_t max_hz, uint32_t acceleration, uint32_t *frequency_hz);
HAL_StatusTypeDef DRV8711_MoveProfile(DRV8711_Handle *driver, uint32_t total_steps, uint32_t start_hz, uint32_t max_hz, uint32_t acceleration);

void DRV8711_StepCallback(DRV8711_Handle *driver);
void DRV8711_HandleFault(DRV8711_Handle *driver);
HAL_StatusTypeDef DRV8711_ServiceFault(DRV8711_Handle *driver, DRV8711_FaultStatus *faults);
HAL_StatusTypeDef DRV8711_RecoverFault(DRV8711_Handle *driver, DRV8711_MicrostepMode mode, uint16_t current_mA);
HAL_StatusTypeDef DRV8711_ClearStall(DRV8711_Handle *driver);

#endif