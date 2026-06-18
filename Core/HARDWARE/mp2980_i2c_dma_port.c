/**
 * @file mp2980_i2c_dma_port.c
 * @brief I2C DMA port implementation for MP2980 power management IC driver.
 * @author LuoXiFNT
 * @date 2026-06-19
 * @lastModified 2026-06-19
 */

#include "mp2980_i2c_dma_port.h"

/** Global MP2980 device instance. */
mp2980_t mp2980;

/**
 * @brief I2C write register callback for the MP2980 driver.
 * @param user Pointer to the I2C DMA handle (STM32_IIC_DMA_Handle_t).
 * @param dev_addr_7bit 7-bit I2C device address.
 * @param reg Register address to write.
 * @param data Data byte to write.
 * @return int 0 on success, -1 on failure.
 */
static int MP2980_I2C_DMA_WriteReg(void *user, uint8_t dev_addr_7bit, uint8_t reg, uint8_t data)
{
    STM32_IIC_DMA_Handle_t *iic_dma = (STM32_IIC_DMA_Handle_t *)user;
    uint8_t frame[2];

    if (iic_dma == 0) {
        return -1;
    }

    frame[0] = reg;
    frame[1] = data;

    return (STM32_IIC_DMA_Write(iic_dma,
                                (uint16_t)(dev_addr_7bit << 1u),
                                frame,
                                (uint16_t)sizeof(frame)) != 0u) ? 0 : -1;
}

/**
 * @brief I2C read register callback for the MP2980 driver.
 * @param user Pointer to the I2C DMA handle (STM32_IIC_DMA_Handle_t).
 * @param dev_addr_7bit 7-bit I2C device address.
 * @param reg Register address to read.
 * @param data Pointer to store the read data byte.
 * @return int 0 on success, -1 on failure.
 */
static int MP2980_I2C_DMA_ReadReg(void *user, uint8_t dev_addr_7bit, uint8_t reg, uint8_t *data)
{
    STM32_IIC_DMA_Handle_t *iic_dma = (STM32_IIC_DMA_Handle_t *)user;

    if ((iic_dma == 0) || (data == 0)) {
        return -1;
    }

    return (STM32_IIC_DMA_ReadReg(iic_dma,
                                  (uint16_t)(dev_addr_7bit << 1u),
                                  reg,
                                  data,
                                  1u) != 0u) ? 0 : -1;
}

/**
 * @brief I2C bus idle check callback for the MP2980 driver.
 * @param user Pointer to the I2C DMA handle (STM32_IIC_DMA_Handle_t).
 * @return uint8_t 1 if idle, 0 if busy.
 */
static uint8_t MP2980_I2C_DMA_IsIdle(void *user)
{
    STM32_IIC_DMA_Handle_t *iic_dma = (STM32_IIC_DMA_Handle_t *)user;

    if (iic_dma == 0) {
        return 1u;
    }

    return STM32_IIC_DMA_IsIdle(iic_dma);
}

/* Initialize the MP2980 with full parameters and register I2C DMA callbacks. */
mp2980_status_t MP2980_I2C_DMA_Init(STM32_IIC_DMA_Handle_t *iic_dma,
                                    uint8_t dev_addr_7bit,
                                    float vout_feedback_ratio,
                                    float avg_current_sense_mohm)
{
    mp2980_status_t st;

    st = mp2980_init(&mp2980,
                     dev_addr_7bit,
                     vout_feedback_ratio,
                     MP2980_I2C_DMA_WriteReg,
                     MP2980_I2C_DMA_ReadReg,
                     MP2980_I2C_DMA_IsIdle,
                     iic_dma);
    if (st != MP2980_OK) {
        return st;
    }

    mp2980_set_average_current_sense_resistor(&mp2980, avg_current_sense_mohm);
    return MP2980_OK;
}

/* Initialize the MP2980 with default parameters and set default output voltage. */
mp2980_status_t MP2980_I2C_DMA_InitDefault(STM32_IIC_DMA_Handle_t *iic_dma)
{
    mp2980_status_t st;

    st = MP2980_I2C_DMA_Init(iic_dma,
                             MP2980_DEFAULT_ADDRESS_7BIT,
                             MP2980_DEFAULT_VOUT_FEEDBACK_RATIO,
                             MP2980_DEFAULT_AVG_RSENSE_MOHM);
    if (st != MP2980_OK) {
        return st;
    }

    return MP2980_I2C_DMA_SetOutputVoltageMv(MP2980_DEFAULT_OUTPUT_MV);
}

/* Set the MP2980 output voltage. */
mp2980_status_t MP2980_I2C_DMA_SetOutputVoltageMv(uint16_t vout_mv)
{
    return mp2980_set_output_voltage_mv(&mp2980, vout_mv);
}

/* Periodic task to drive the MP2980 asynchronous state machine. */
void MP2980_I2C_DMA_Task(void)
{
    (void)mp2980_task(&mp2980);
}
