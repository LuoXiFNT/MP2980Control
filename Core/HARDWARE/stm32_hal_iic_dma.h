/**
 * @file stm32_hal_iic_dma.h
 * @brief I2C DMA driver for STM32 HAL with queued write/read operations.
 * @author LuoXiFNT
 * @date 2026-06-17
 * @lastModified 2026-06-17
 */

#ifndef STM32_HAL_IIC_DMA_H
#define STM32_HAL_IIC_DMA_H

#include <stdint.h>
#include "main.h"

/** Maximum number of queued I2C transactions. */
#define STM32_IIC_DMA_QUEUE_LEN        64U
/** Maximum frame size (prefix byte + data payload). */
#define STM32_IIC_DMA_MAX_FRAME_SIZE   129U
/** Maximum size for write-copy operations. */
#define STM32_IIC_DMA_WRITE_COPY_SIZE  2U
/** Maximum number of I2C DMA instances. */
#define STM32_IIC_DMA_MAX_INSTANCE     4U
/** Timeout in milliseconds for each I2C DMA transfer. */
#define STM32_IIC_DMA_TIMEOUT_MS       100U

/**
 * @brief Operation types for queued I2C DMA nodes.
 */
typedef enum
{
    STM32_IIC_DMA_OP_WRITE_COPY = 0U,       /**< Write data copied into queue buffer. */
    STM32_IIC_DMA_OP_WRITE_PREFIX_PTR,      /**< Write prefix byte + data via pointer (no copy). */
    STM32_IIC_DMA_OP_READ_REG_TX,           /**< Transmit register address (first phase of register read). */
    STM32_IIC_DMA_OP_READ_REG_RX            /**< Receive register data (second phase of register read). */
} STM32_IIC_DMA_Op_t;

/**
 * @brief DMA engine states.
 */
typedef enum
{
    STM32_IIC_DMA_STATE_IDLE = 0U,          /**< No transaction in progress. */
    STM32_IIC_DMA_STATE_TRANSFER,           /**< Transaction in progress. */
    STM32_IIC_DMA_STATE_ABORTING            /**< Aborting current transaction. */
} STM32_IIC_DMA_State_t;

/**
 * @brief A single queued I2C DMA transaction node.
 */
typedef struct
{
    const uint8_t *tx_data;                 /**< Pointer to transmit data (prefix-ptr mode). */
    uint8_t *rx_data;                       /**< Pointer to receive buffer (read operations). */
    uint16_t dev_addr;                      /**< 8-bit I2C device address (7-bit addr << 1). */
    uint16_t size;                          /**< Number of data bytes to transfer. */
    uint8_t tx_copy[STM32_IIC_DMA_WRITE_COPY_SIZE]; /**< Local copy buffer for small writes. */
    uint8_t op;                             /**< Operation type (@ref STM32_IIC_DMA_Op_t). */
    uint8_t prefix;                         /**< Prefix byte (control byte / register address). */
} STM32_IIC_DMA_Node_t;

/**
 * @brief I2C DMA engine handle.
 */
typedef struct
{
    I2C_HandleTypeDef *hi2c;                /**< Pointer to the HAL I2C handle. */
    STM32_IIC_DMA_Node_t queue[STM32_IIC_DMA_QUEUE_LEN]; /**< Circular queue of transaction nodes. */
    uint8_t work_buf[STM32_IIC_DMA_MAX_FRAME_SIZE];      /**< Working buffer for prefix-ptr and read ops. */
    volatile uint16_t head;                 /**< Queue head index (next free slot). */
    volatile uint16_t tail;                 /**< Queue tail index (next pending node). */
    volatile uint32_t start_tick;           /**< System tick when current transaction started. */
    volatile uint8_t state;                 /**< Current engine state (@ref STM32_IIC_DMA_State_t). */
    volatile uint16_t error_count;          /**< Total number of transaction errors. */
} STM32_IIC_DMA_Handle_t;

/**
 * @brief Initialize the I2C DMA engine.
 * @param dma Pointer to the I2C DMA handle.
 * @param hi2c Pointer to the HAL I2C handle.
 */
void STM32_IIC_DMA_Init(STM32_IIC_DMA_Handle_t *dma, I2C_HandleTypeDef *hi2c);

/**
 * @brief Write data to an I2C device (data copied into queue buffer).
 * @param dma Pointer to the I2C DMA handle.
 * @param dev_addr_8bit 8-bit I2C device address (7-bit addr << 1).
 * @param data Pointer to the data buffer.
 * @param size Number of bytes to write.
 * @return uint8_t 1 on success, 0 on failure (queue full or invalid params).
 */
uint8_t STM32_IIC_DMA_Write(STM32_IIC_DMA_Handle_t *dma,
                            uint16_t dev_addr_8bit,
                            const uint8_t *data,
                            uint16_t size);

/**
 * @brief Write data with a prefix byte using a data pointer (no copy).
 * @param dma Pointer to the I2C DMA handle.
 * @param dev_addr_8bit 8-bit I2C device address (7-bit addr << 1).
 * @param prefix Prefix byte (e.g. control byte for OLED, register address).
 * @param data Pointer to the data buffer.
 * @param size Number of data bytes to write (excluding prefix).
 * @return uint8_t 1 on success, 0 on failure.
 */
uint8_t STM32_IIC_DMA_WritePrefixPtr(STM32_IIC_DMA_Handle_t *dma,
                                     uint16_t dev_addr_8bit,
                                     uint8_t prefix,
                                     const uint8_t *data,
                                     uint16_t size);

/**
 * @brief Read register(s) from an I2C device.
 * @param dma Pointer to the I2C DMA handle.
 * @param dev_addr_8bit 8-bit I2C device address (7-bit addr << 1).
 * @param reg Register address to read from.
 * @param data Pointer to the receive buffer.
 * @param size Number of bytes to read.
 * @return uint8_t 1 on success, 0 on failure.
 */
uint8_t STM32_IIC_DMA_ReadReg(STM32_IIC_DMA_Handle_t *dma,
                              uint16_t dev_addr_8bit,
                              uint8_t reg,
                              uint8_t *data,
                              uint16_t size);

/**
 * @brief Check whether the I2C DMA engine is idle.
 * @param dma Pointer to the I2C DMA handle.
 * @return uint8_t 1 if idle, 0 if busy.
 */
uint8_t STM32_IIC_DMA_IsIdle(const STM32_IIC_DMA_Handle_t *dma);

/**
 * @brief Get the total number of transaction errors.
 * @param dma Pointer to the I2C DMA handle.
 * @return uint16_t Error count.
 */
uint16_t STM32_IIC_DMA_GetErrorCount(const STM32_IIC_DMA_Handle_t *dma);

/**
 * @brief Periodic task to handle timeouts and start pending transactions.
 * @param dma Pointer to the I2C DMA handle.
 */
void STM32_IIC_DMA_Task(STM32_IIC_DMA_Handle_t *dma);

/**
 * @brief I2C transmit complete callback (call from HAL TX Cplt ISR).
 * @param hi2c Pointer to the HAL I2C handle.
 */
void STM32_IIC_DMA_TxCpltCallback(I2C_HandleTypeDef *hi2c);

/**
 * @brief I2C receive complete callback (call from HAL RX Cplt ISR).
 * @param hi2c Pointer to the HAL I2C handle.
 */
void STM32_IIC_DMA_RxCpltCallback(I2C_HandleTypeDef *hi2c);

/**
 * @brief I2C error callback (call from HAL Error ISR).
 * @param hi2c Pointer to the HAL I2C handle.
 */
void STM32_IIC_DMA_ErrorCallback(I2C_HandleTypeDef *hi2c);

/**
 * @brief I2C abort complete callback (call from HAL Abort Cplt ISR).
 * @param hi2c Pointer to the HAL I2C handle.
 */
void STM32_IIC_DMA_AbortCpltCallback(I2C_HandleTypeDef *hi2c);

#endif /* STM32_HAL_IIC_DMA_H */
