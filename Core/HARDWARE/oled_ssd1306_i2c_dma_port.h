/**
 * @file oled_ssd1306_i2c_dma_port.h
 * @brief I2C DMA port layer for SSD1306 OLED driver.
 * @author LuoXiFNT
 * @date 2026-06-17
 * @lastModified 2026-06-17
 */

#ifndef OLED_SSD1306_I2C_DMA_PORT_H
#define OLED_SSD1306_I2C_DMA_PORT_H

#include <stdint.h>
#include "stm32_hal_iic_dma.h"

#ifndef OLED_SSD1306_I2C_ADDR_7BIT
/** Default 7-bit I2C address for SSD1306 OLED. */
#define OLED_SSD1306_I2C_ADDR_7BIT  0x3CU
#endif

/**
 * @brief Initialize the I2C DMA port for the SSD1306 OLED.
 * @param iic_dma Pointer to the I2C DMA handle.
 * @param oled_addr_7bit 7-bit I2C address of the OLED.
 */
void OLED_SSD1306_I2C_DMA_PortInit(STM32_IIC_DMA_Handle_t *iic_dma,
                                   uint8_t oled_addr_7bit);

/**
 * @brief Check whether the I2C DMA transfer is idle.
 * @return uint8_t 1 if idle, 0 if busy.
 */
uint8_t OLED_SSD1306_I2C_DMA_IsIdle(void);

#endif /* OLED_SSD1306_I2C_DMA_PORT_H */
