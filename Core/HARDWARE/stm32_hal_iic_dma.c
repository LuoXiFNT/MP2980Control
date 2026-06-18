/**
 * @file stm32_hal_iic_dma.c
 * @brief I2C DMA driver implementation for STM32 HAL.
 * @author LuoXiFNT
 * @date 2026-06-17
 * @lastModified 2026-06-17
 */

#include "stm32_hal_iic_dma.h"
#include <string.h>

/** Registered I2C DMA handle instances. */
static STM32_IIC_DMA_Handle_t *s_iic_dma_list[STM32_IIC_DMA_MAX_INSTANCE];

/**
 * @brief Push a transaction node into the queue.
 * @param dma Pointer to the I2C DMA handle.
 * @param node Pointer to the transaction node.
 * @return uint8_t 1 on success, 0 if queue is full.
 */
static uint8_t STM32_IIC_DMA_Push(STM32_IIC_DMA_Handle_t *dma,
                                  const STM32_IIC_DMA_Node_t *node);

/**
 * @brief Attempt to start the next pending transaction.
 * @param dma Pointer to the I2C DMA handle.
 */
static void STM32_IIC_DMA_TryStartNext(STM32_IIC_DMA_Handle_t *dma);

/**
 * @brief Finish the current transaction and advance the queue.
 * @param dma Pointer to the I2C DMA handle.
 * @param ok 1 if successful, 0 if error.
 */
static void STM32_IIC_DMA_FinishCurrent(STM32_IIC_DMA_Handle_t *dma, uint8_t ok);

/**
 * @brief Find a DMA handle by its associated HAL I2C handle.
 * @param hi2c Pointer to the HAL I2C handle.
 * @return Pointer to the DMA handle, or NULL if not found.
 */
static STM32_IIC_DMA_Handle_t *STM32_IIC_DMA_FindByHi2c(I2C_HandleTypeDef *hi2c);

/* Initialize the I2C DMA engine and register the instance. */
void STM32_IIC_DMA_Init(STM32_IIC_DMA_Handle_t *dma, I2C_HandleTypeDef *hi2c)
{
    uint8_t i;

    if ((dma == NULL) || (hi2c == NULL))
    {
        return;
    }

    memset(dma, 0, sizeof(*dma));
    dma->hi2c = hi2c;

    for (i = 0U; i < STM32_IIC_DMA_MAX_INSTANCE; i++)
    {
        if ((s_iic_dma_list[i] == NULL) || (s_iic_dma_list[i] == dma))
        {
            s_iic_dma_list[i] = dma;
            break;
        }
    }
}

/* Write data to an I2C device (data copied into queue buffer). */
uint8_t STM32_IIC_DMA_Write(STM32_IIC_DMA_Handle_t *dma,
                            uint16_t dev_addr_8bit,
                            const uint8_t *data,
                            uint16_t size)
{
    STM32_IIC_DMA_Node_t node;

    if ((dma == NULL) || (dma->hi2c == NULL) ||
        (data == NULL) || (size == 0U) ||
        (size > STM32_IIC_DMA_WRITE_COPY_SIZE))
    {
        return 0U;
    }

    memset(&node, 0, sizeof(node));
    node.op = STM32_IIC_DMA_OP_WRITE_COPY;
    node.dev_addr = dev_addr_8bit;
    node.size = size;
    memcpy(node.tx_copy, data, size);

    return STM32_IIC_DMA_Push(dma, &node);
}

/* Write data with a prefix byte using a data pointer (no copy). */
uint8_t STM32_IIC_DMA_WritePrefixPtr(STM32_IIC_DMA_Handle_t *dma,
                                     uint16_t dev_addr_8bit,
                                     uint8_t prefix,
                                     const uint8_t *data,
                                     uint16_t size)
{
    STM32_IIC_DMA_Node_t node;

    if ((dma == NULL) || (dma->hi2c == NULL) ||
        (data == NULL) || (size == 0U) ||
        ((size + 1U) > STM32_IIC_DMA_MAX_FRAME_SIZE))
    {
        return 0U;
    }

    memset(&node, 0, sizeof(node));
    node.op = STM32_IIC_DMA_OP_WRITE_PREFIX_PTR;
    node.dev_addr = dev_addr_8bit;
    node.size = size;
    node.prefix = prefix;
    node.tx_data = data;

    return STM32_IIC_DMA_Push(dma, &node);
}

/* Read register(s) from an I2C device using combined transmit/receive. */
uint8_t STM32_IIC_DMA_ReadReg(STM32_IIC_DMA_Handle_t *dma,
                              uint16_t dev_addr_8bit,
                              uint8_t reg,
                              uint8_t *data,
                              uint16_t size)
{
    STM32_IIC_DMA_Node_t node;

    if ((dma == NULL) || (dma->hi2c == NULL) ||
        (data == NULL) || (size == 0U) ||
        (size > STM32_IIC_DMA_MAX_FRAME_SIZE))
    {
        return 0U;
    }

    memset(&node, 0, sizeof(node));
    node.op = STM32_IIC_DMA_OP_READ_REG_TX;
    node.dev_addr = dev_addr_8bit;
    node.rx_data = data;
    node.size = size;
    node.tx_copy[0] = reg;

    return STM32_IIC_DMA_Push(dma, &node);
}

/* Check whether the I2C DMA engine is idle. */
uint8_t STM32_IIC_DMA_IsIdle(const STM32_IIC_DMA_Handle_t *dma)
{
    if (dma == NULL)
    {
        return 1U;
    }

    return ((dma->state == STM32_IIC_DMA_STATE_IDLE) &&
            (dma->head == dma->tail)) ? 1U : 0U;
}

/* Get the total number of transaction errors. */
uint16_t STM32_IIC_DMA_GetErrorCount(const STM32_IIC_DMA_Handle_t *dma)
{
    if (dma == NULL)
    {
        return 0U;
    }

    return dma->error_count;
}

/* Periodic task to handle timeouts and start pending transactions. */
void STM32_IIC_DMA_Task(STM32_IIC_DMA_Handle_t *dma)
{
    STM32_IIC_DMA_Node_t *node;

    if ((dma == NULL) || (dma->hi2c == NULL))
    {
        return;
    }

    if ((dma->state == STM32_IIC_DMA_STATE_TRANSFER) &&
        ((uint32_t)(HAL_GetTick() - dma->start_tick) > STM32_IIC_DMA_TIMEOUT_MS))
    {
        if (dma->head != dma->tail)
        {
            node = &dma->queue[dma->tail];
            dma->state = STM32_IIC_DMA_STATE_ABORTING;
            dma->start_tick = HAL_GetTick();
            if (HAL_I2C_Master_Abort_IT(dma->hi2c, node->dev_addr) == HAL_OK)
            {
                return;
            }
        }

        STM32_IIC_DMA_FinishCurrent(dma, 0U);
        return;
    }

    if ((dma->state == STM32_IIC_DMA_STATE_ABORTING) &&
        ((uint32_t)(HAL_GetTick() - dma->start_tick) > STM32_IIC_DMA_TIMEOUT_MS))
    {
        STM32_IIC_DMA_FinishCurrent(dma, 0U);
        return;
    }

    STM32_IIC_DMA_TryStartNext(dma);
}

/**
 * @brief Push a transaction node into the circular queue (called from ISR-safe context).
 * @param dma Pointer to the I2C DMA handle.
 * @param node Pointer to the transaction node to enqueue.
 * @return uint8_t 1 on success, 0 if queue is full.
 */
static uint8_t STM32_IIC_DMA_Push(STM32_IIC_DMA_Handle_t *dma,
                                  const STM32_IIC_DMA_Node_t *node)
{
    uint32_t primask;
    uint16_t head;
    uint16_t next;

    primask = __get_PRIMASK();
    __disable_irq();

    head = dma->head;
    next = (uint16_t)((head + 1U) % STM32_IIC_DMA_QUEUE_LEN);

    if (next == dma->tail)
    {
        __set_PRIMASK(primask);
        return 0U;
    }

    dma->queue[head] = *node;
    dma->head = next;

    __set_PRIMASK(primask);

    STM32_IIC_DMA_TryStartNext(dma);
    return 1U;
}

/**
 * @brief Attempt to start the next pending transaction if idle.
 * @param dma Pointer to the I2C DMA handle.
 */
static void STM32_IIC_DMA_TryStartNext(STM32_IIC_DMA_Handle_t *dma)
{
    STM32_IIC_DMA_Node_t *node;
    HAL_StatusTypeDef status;

    if ((dma == NULL) || (dma->hi2c == NULL) ||
        (dma->state != STM32_IIC_DMA_STATE_IDLE) ||
        (dma->head == dma->tail) ||
        (HAL_I2C_GetState(dma->hi2c) != HAL_I2C_STATE_READY))
    {
        return;
    }

    node = &dma->queue[dma->tail];
    dma->state = STM32_IIC_DMA_STATE_TRANSFER;
    dma->start_tick = HAL_GetTick();

    if (node->op == STM32_IIC_DMA_OP_WRITE_COPY)
    {
        status = HAL_I2C_Master_Transmit_DMA(dma->hi2c,
                                             node->dev_addr,
                                             node->tx_copy,
                                             node->size);
    }
    else if (node->op == STM32_IIC_DMA_OP_WRITE_PREFIX_PTR)
    {
        dma->work_buf[0] = node->prefix;
        memcpy(&dma->work_buf[1], node->tx_data, node->size);
        status = HAL_I2C_Master_Transmit_DMA(dma->hi2c,
                                             node->dev_addr,
                                             dma->work_buf,
                                             (uint16_t)(node->size + 1U));
    }
    else if (node->op == STM32_IIC_DMA_OP_READ_REG_TX)
    {
        status = HAL_I2C_Master_Seq_Transmit_DMA(dma->hi2c,
                                                 node->dev_addr,
                                                 node->tx_copy,
                                                 1U,
                                                 I2C_FIRST_FRAME);
    }
    else
    {
        status = HAL_I2C_Master_Seq_Receive_DMA(dma->hi2c,
                                                node->dev_addr,
                                                dma->work_buf,
                                                node->size,
                                                I2C_LAST_FRAME);
    }

    if (status == HAL_OK)
    {
        return;
    }

    dma->state = STM32_IIC_DMA_STATE_IDLE;
    if (status != HAL_BUSY)
    {
        STM32_IIC_DMA_FinishCurrent(dma, 0U);
    }
}

/**
 * @brief Finish the current transaction, advance the queue, and update error count.
 * @param dma Pointer to the I2C DMA handle.
 * @param ok 1 for success, 0 for error (increments error counter).
 */
static void STM32_IIC_DMA_FinishCurrent(STM32_IIC_DMA_Handle_t *dma, uint8_t ok)
{
    if (dma == NULL)
    {
        return;
    }

    if (dma->head != dma->tail)
    {
        dma->tail = (uint16_t)((dma->tail + 1U) % STM32_IIC_DMA_QUEUE_LEN);
    }

    dma->state = STM32_IIC_DMA_STATE_IDLE;

    if (ok == 0U)
    {
        dma->error_count++;
    }
}

/**
 * @brief Find a DMA handle by its associated HAL I2C handle.
 * @param hi2c Pointer to the HAL I2C handle.
 * @return Pointer to the matching DMA handle, or NULL if not found.
 */
static STM32_IIC_DMA_Handle_t *STM32_IIC_DMA_FindByHi2c(I2C_HandleTypeDef *hi2c)
{
    uint8_t i;

    if (hi2c == NULL)
    {
        return NULL;
    }

    for (i = 0U; i < STM32_IIC_DMA_MAX_INSTANCE; i++)
    {
        if ((s_iic_dma_list[i] != NULL) && (s_iic_dma_list[i]->hi2c == hi2c))
        {
            return s_iic_dma_list[i];
        }
    }

    return NULL;
}

/* I2C transmit complete callback. */
void STM32_IIC_DMA_TxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    STM32_IIC_DMA_Handle_t *dma = STM32_IIC_DMA_FindByHi2c(hi2c);
    STM32_IIC_DMA_Node_t *node;

    if (dma == NULL)
    {
        return;
    }

    if ((dma->state != STM32_IIC_DMA_STATE_TRANSFER) || (dma->head == dma->tail))
    {
        return;
    }

    node = &dma->queue[dma->tail];

    if (node->op == STM32_IIC_DMA_OP_READ_REG_TX)
    {
        node->op = STM32_IIC_DMA_OP_READ_REG_RX;
        dma->state = STM32_IIC_DMA_STATE_IDLE;
        return;
    }

    STM32_IIC_DMA_FinishCurrent(dma, 1U);
}

/* I2C receive complete callback. */
void STM32_IIC_DMA_RxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    STM32_IIC_DMA_Handle_t *dma = STM32_IIC_DMA_FindByHi2c(hi2c);
    STM32_IIC_DMA_Node_t *node;

    if ((dma == NULL) ||
        (dma->state != STM32_IIC_DMA_STATE_TRANSFER) ||
        (dma->head == dma->tail))
    {
        return;
    }

    node = &dma->queue[dma->tail];

    if ((node->rx_data != NULL) && (node->size > 0U) &&
        (node->size <= STM32_IIC_DMA_MAX_FRAME_SIZE))
    {
        memcpy(node->rx_data, dma->work_buf, node->size);
    }

    STM32_IIC_DMA_FinishCurrent(dma, 1U);
}

/* I2C error callback. */
void STM32_IIC_DMA_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    STM32_IIC_DMA_Handle_t *dma = STM32_IIC_DMA_FindByHi2c(hi2c);

    if ((dma == NULL) || (dma->state == STM32_IIC_DMA_STATE_IDLE))
    {
        return;
    }

    STM32_IIC_DMA_FinishCurrent(dma, 0U);
}

/* I2C abort complete callback. */
void STM32_IIC_DMA_AbortCpltCallback(I2C_HandleTypeDef *hi2c)
{
    STM32_IIC_DMA_Handle_t *dma = STM32_IIC_DMA_FindByHi2c(hi2c);

    if ((dma == NULL) || (dma->state != STM32_IIC_DMA_STATE_ABORTING))
    {
        return;
    }

    STM32_IIC_DMA_FinishCurrent(dma, 0U);
}
