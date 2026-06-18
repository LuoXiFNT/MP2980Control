/**
 * @file mp2980_i2c_dma_port.h
 * @brief I2C DMA port layer for MP2980 power management IC driver.
 * @author LuoXiFNT
 * @date 2026-06-19
 * @lastModified 2026-06-19
 */

#ifndef MP2980_I2C_DMA_PORT_H
#define MP2980_I2C_DMA_PORT_H

#include <stdint.h>
#include "mp2980.h"
#include "stm32_hal_iic_dma.h"

/** Default 7-bit I2C address of the MP2980. */
#define MP2980_DEFAULT_ADDRESS_7BIT          MP2980_ADDRESS_60H
/** Default output voltage feedback divider ratio. */
#define MP2980_DEFAULT_VOUT_FEEDBACK_RATIO   (10.09f)
/** Default average current sense resistor value in mOhm. */
#define MP2980_DEFAULT_AVG_RSENSE_MOHM       (1.0f)
/** Default output voltage in mV. */
#define MP2980_DEFAULT_OUTPUT_MV             (5000u)

/** Global MP2980 device instance. */
extern mp2980_t mp2980;

/**
 * @brief Initialize the MP2980 with full parameters and register I2C DMA callbacks.
 * @param iic_dma Pointer to the I2C DMA handle.
 * @param dev_addr_7bit 7-bit I2C address of the MP2980.
 * @param vout_feedback_ratio Output voltage feedback divider ratio.
 * @param avg_current_sense_mohm Average current sense resistor in mOhm.
 * @return mp2980_status_t MP2980_OK on success, error code otherwise.
 */
mp2980_status_t MP2980_I2C_DMA_Init(STM32_IIC_DMA_Handle_t *iic_dma,
                                    uint8_t dev_addr_7bit,
                                    float vout_feedback_ratio,
                                    float avg_current_sense_mohm);

/**
 * @brief Initialize the MP2980 with default parameters and set default output voltage.
 * @param iic_dma Pointer to the I2C DMA handle.
 * @return mp2980_status_t MP2980_OK on success, error code otherwise.
 */
mp2980_status_t MP2980_I2C_DMA_InitDefault(STM32_IIC_DMA_Handle_t *iic_dma);

/**
 * @brief Set the MP2980 output voltage.
 * @param vout_mv Desired output voltage in mV.
 * @return mp2980_status_t MP2980_OK on success, error code otherwise.
 */
mp2980_status_t MP2980_I2C_DMA_SetOutputVoltageMv(uint16_t vout_mv);

/**
 * @brief Periodic task to drive the MP2980 asynchronous state machine.
 *        Must be called periodically from the main loop.
 */
void MP2980_I2C_DMA_Task(void);

#endif /* MP2980_I2C_DMA_PORT_H */
