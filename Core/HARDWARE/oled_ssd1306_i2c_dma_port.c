/**
 * @file oled_ssd1306_i2c_dma_port.c
 * @brief I2C DMA port implementation for SSD1306 OLED driver.
 * @author LuoXiFNT
 * @date 2026-06-17
 * @lastModified 2026-06-17
 */

#include "oled_ssd1306_i2c_dma_port.h"
#include "oled_ssd1306.h"

/** Pointer to the I2C DMA handle. */
static STM32_IIC_DMA_Handle_t *s_oled_iic_dma = NULL;
/** 8-bit I2C address (7-bit addr shifted left by 1). */
static uint16_t s_oled_addr_8bit = (uint16_t)(OLED_SSD1306_I2C_ADDR_7BIT << 1U);

/**
 * @brief Send command or data to the OLED via I2C DMA.
 * @param ctrl_byte Control byte (OLED_CTRL_CMD or OLED_CTRL_DATA).
 * @param data Pointer to the data buffer.
 * @param size Number of data bytes to send.
 * @return uint8_t 1 on success, 0 on failure.
 */
static uint8_t OLED_SSD1306_I2C_DMA_Send(uint8_t ctrl_byte,
                                         const uint8_t *data,
                                         uint8_t size)
{
    uint8_t frame[2];

    if ((s_oled_iic_dma == NULL) ||
        (data == NULL) ||
        (size == 0U) ||
        (size > 128U))
    {
        return 0U;
    }

    if ((ctrl_byte != OLED_CTRL_CMD) && (ctrl_byte != OLED_CTRL_DATA))
    {
        return 0U;
    }

    if (ctrl_byte == OLED_CTRL_CMD)
    {
        if (size != 1U)
        {
            return 0U;
        }

        frame[0] = ctrl_byte;
        frame[1] = data[0];
        return STM32_IIC_DMA_Write(s_oled_iic_dma,
                                   s_oled_addr_8bit,
                                   frame,
                                   (uint16_t)sizeof(frame));
    }

    return STM32_IIC_DMA_WritePrefixPtr(s_oled_iic_dma,
                                        s_oled_addr_8bit,
                                        ctrl_byte,
                                        data,
                                        size);
}

/* Initialize the I2C DMA port and register the send callback. */
void OLED_SSD1306_I2C_DMA_PortInit(STM32_IIC_DMA_Handle_t *iic_dma,
                                   uint8_t oled_addr_7bit)
{
    s_oled_iic_dma = iic_dma;
    s_oled_addr_8bit = (uint16_t)(oled_addr_7bit << 1U);

    OLED_SetSend(OLED_SSD1306_I2C_DMA_Send);
}

/* Check whether the I2C DMA transfer is idle. */
uint8_t OLED_SSD1306_I2C_DMA_IsIdle(void)
{
    return STM32_IIC_DMA_IsIdle(s_oled_iic_dma);
}
