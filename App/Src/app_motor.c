#include "app_motor.h"
#include "app_chassis.h"
#include "app_config.h"
#include "board.h"
#include "cmsis_os.h"
#include "log.h"
#include <string.h>

/* 电机串口单次接收的原始数据块 */
typedef struct
{
  uint16_t len;
  uint8_t data[64];
}MotorRxChunk_t;

/* 电机通信消息队列 */
static osMessageQueueId_t motor_rx_queue;   /* 原始数据队列 */
static osMessageQueueId_t motor_ack_queue;  /* 完整应答队列 */

/* 串口接收回调累计丢弃的数据块数量 */
static volatile uint32_t motor_rx_drop_count = 0U;

/* 电机接收任务句柄 */
static osThreadId_t MotorRxTaskHandle;

/* 电机接收任务属性 */
static const osThreadAttr_t MotorRxTask_attributes = {
  .name = "MotorRxTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t)osPriorityNormal,
};

/* 私有函数声明 */
static void MotorUartRxCallback(uint8_t *data, uint16_t len);
static void StartMotorRxTask(void *argument);

/**
 * @brief 初始化电机通信模块的RTOS资源
 * @return true 初始化成功，false 队列或任务创建失败
 * @note 在调度器启动前调用一次，DMA接收由电机接收任务启动
 */
bool App_Motor_Init(void)
{
    /* 创建电机原始数据队列 */
    motor_rx_queue = osMessageQueueNew(8U, sizeof(MotorRxChunk_t), NULL);
    if(motor_rx_queue == NULL)
    {
        return false;
    }

    /* 创建电机完整应答队列 */
    motor_ack_queue = osMessageQueueNew(8U, sizeof(X42S_Response_t), NULL);
    if(motor_ack_queue == NULL)
    {
        return false;
    }

    /* 注册电机串口接收回调 */
    BSP_USART_SetRxCallback(motor_uart, MotorUartRxCallback);

    /* 创建电机接收任务 */
    MotorRxTaskHandle = osThreadNew(StartMotorRxTask, NULL, &MotorRxTask_attributes);
    if(MotorRxTaskHandle == NULL)
    {
        return false;
    }

    return true;
}

/* 电机接收任务，启动电机串口DMA接收，逐字节解析原始数据块，并将完整应答送入应答队列 */
static void StartMotorRxTask(void *argument)
{
    /* 接收从原始数据队列取出的数据 */
    MotorRxChunk_t message;
    HAL_StatusTypeDef status;
    uint16_t i;

    X42S_Parser_t parser;
    X42S_Response_t response;

    X42S_ParserInit(&parser);
    /* 任务运行后再启动DMA，确保调度器和队列已经运行 */
    status = BSP_USART_StartReceiveToIdle(motor_uart);
    /* 电机串口的DMA接收启动*/
    Log_Printf("Motor RX DMA start:%d\r\n", (int)status);

    for (;;)
    {
        /* 从原始数据队列取出数据 */
        if (osMessageQueueGet(motor_rx_queue,&message,NULL,osKernelGetTickFreq()) == osOK)
        {
          for (i = 0U; i < message.len; i++)
          {
            /* 解析原始数据块 */
            if (X42S_ParseByte(&parser,message.data[i],&response))
            {
                /* 解析成功，将完整应答消息放到motor_ack_queue队列 */
                if(osMessageQueuePut(motor_ack_queue, &response, 0U, 0U) != osOK)
                {
                    /* 队列满，解析好的回复放不进队列 */
                    Log_Printf("Motor ACK queue put FAIL\r\n");
                }
                if(response.function == X42S_FUNC_READ_POS)
                {
#if APP_LOG_MOTOR_POS
                    /* 收到0x36读位置的回复。addr是电机地址(1,2,3,4)，pos 是累计位置，65536 为一圈 */
                    Log_Printf("Motor POS addr:%u pos:%ld\r\n", (unsigned int)response.address,(long)response.position);
#endif
                }
                else
                {
                    /* 收到使能（F3）或调速（F6）命令的确认 */
                    Log_Printf("Motor ACK addr:%u function:0x%02X status:0x%02X\r\n", (unsigned int)response.address, (unsigned int)response.function, (unsigned int)response.status);
                }
            }
          }
        }
        else
        {
            /* 1 秒内没收到任何数据时打印的诊断信息，不是错误。
             * state 0x22 表示串口正在接收；
             * remaining:64 表示 DMA 缓冲区里还剩 64 字节没用，也就是没收到东西；
             * error 是串口错误码，全 0 表示正常
            */
            Log_Printf("RX state:0x%02X remaining:%lu error:0x%08lX\r\n",
                   (unsigned int)motor_uart->huart->RxState,
                   (unsigned long)__HAL_DMA_GET_COUNTER(motor_uart->huart->hdmarx),
                   (unsigned long)HAL_UART_GetError(motor_uart->huart));
            /* 和上一条一起打印。
             * restart 是重新启动 DMA 接收的返回值；
             * dropped 是累计丢掉的数据包数，一直是 0 才正常
            */
            Log_Printf("RX restart:%d dropped:%lu\r\n",
                   (int)motor_uart->rx_restart_status,
                   (unsigned long)motor_rx_drop_count);
        }
    }
}

/* 电机串口接收回调函数，在串口接收缓冲区复用前，将本批有效字节复制到原始数据队列，供接收任务解析。 */
static void MotorUartRxCallback(uint8_t *data, uint16_t len)
{
    MotorRxChunk_t message = {0};

    if(data == NULL || len == 0U || len > sizeof(message.data) || motor_rx_queue == NULL)
    {
        motor_rx_drop_count++;
        return;
    }

    message.len = len;
    memcpy(message.data, data, len);
    /* 将数据块放到原始数据队列 */
    if(osMessageQueuePut(motor_rx_queue, &message, 0U, 0U) != osOK)
    {
        motor_rx_drop_count++;
    }
}

/**
 * @brief 等待指定电机和功能码的应答
 * @param address       电机通信地址
 * @param function      目标应答功能码
 * @param timeout_ticks 等待超时时间，单位为内核节拍
 * @param out           接收匹配的完整应答
 * @return HAL_OK       应答成功
 *         HAL_ERROR    参数、队列操作或电机应答异常
 *         HAL_TIMEOUT  等待应答超时
 * @note 不匹配的消息会被丢弃，且不会重新计算超时期限
 */
static HAL_StatusTypeDef Motor_WaitResponse(uint8_t address, uint8_t function, uint32_t timeout_ticks, X42S_Response_t *out)
{
    X42S_Response_t response;
    osStatus_t queue_status;
    uint32_t start_tick;
    uint32_t elapsed;
    if(motor_ack_queue == NULL || address == 0U || timeout_ticks == 0u || out == NULL)
    {
        return HAL_ERROR;
    }
    /* 记录本次应答的起始时刻 */
    start_tick = osKernelGetTickCount();

    for(;;)
    {
        /* 只等待剩余时间，避免无关应答反复延长超时期限 */
        elapsed = osKernelGetTickCount() - start_tick;
        if(elapsed >= timeout_ticks)
        {
            return HAL_TIMEOUT;
        }

        queue_status = osMessageQueueGet(motor_ack_queue, &response, NULL, timeout_ticks - elapsed);

        if(queue_status != osOK)
        {
            return (queue_status == osErrorTimeout) ? HAL_TIMEOUT : HAL_ERROR;
        }

        if(response.address != address || response.function != function)
        {
            continue;
        }

        *out = response;
        return (response.status == X42S_STATUS_OK) ? HAL_OK : HAL_ERROR;
    }
}

/* 等待电机控制命令（F3/F6）的确认应答，仅返回执行状态，不向调用者提供完整应答数据 */
static HAL_StatusTypeDef Motor_WaitAck(uint8_t address, uint8_t function, uint32_t timeout_ticks)
{
    X42S_Response_t response;

    return Motor_WaitResponse(address, function, timeout_ticks, &response);
}

/**
 * @brief 读取单台电机的实时编码器位置
 * @param motor         电机对象
 * @param timeout_ticks 等待应答的超时时间，单位为内核节拍
 * @param position      输出编码器累计计数，65536 个计数对应一圈
 * @return HAL 状态码，HAL_OK 表示读取成功
 * @note 读取失败时不修改 position 指向的内容
 */
static HAL_StatusTypeDef Motor_ReadPosition(BSP_X42S_t motor, uint32_t timeout_ticks, int32_t *position)
{
    X42S_Response_t response;
    HAL_StatusTypeDef status;

    if(motor == NULL || position == NULL)
    {
        return HAL_ERROR;
    }

    /* 清除队列中残留的应答，不能排除仍在传输中的旧应答 */
    osMessageQueueReset(motor_ack_queue);
    /* 发出请求 */
    status = BSP_X42S_RequestPosition(motor);
    if(status != HAL_OK)
    {
        return status;
    }

    status = Motor_WaitResponse(motor->address, X42S_FUNC_READ_POS, timeout_ticks, &response);
    if(status == HAL_OK)
    {
        *position = response.position;
    }

    return status;
}

/**
 * @brief 依次读取底盘四台电机的当前位置
 * @param pos 用于存放四台电机累计位置的数组
 * @return HAL_OK 全部读取成功，其他值表示读取失败
 * @note 仅在全部读取成功后使用整组位置数据
 */
HAL_StatusTypeDef App_Motor_ReadAllPositions(int32_t pos[4])
{
    /* 保存当前电机的位置读取结果 */
    HAL_StatusTypeDef status;
    uint8_t i;

    for(i = 0U; i < 4U; i++)
    {
        /* 读取电机位置 */
        status = Motor_ReadPosition(app_chassis.motor[i], MOTOR_ACK_TIMEOUT_MS, &pos[i]);
        if(status != HAL_OK)
        {
            Log_Printf("Motor %u read pos FAIL:%d\r\n", (unsigned int)app_chassis.motor[i]->address, (int)status);
            return status;
        }
    }
    return HAL_OK;
}

/**
 * @brief 依次设置四台底盘电机使能或失能
 * @param enabled true：使能，false：失能
 * @return 全部成功返回 HAL_OK，其他值表示操作异常
 */
HAL_StatusTypeDef App_Motor_SetAllEnabled(bool enabled)
{
    HAL_StatusTypeDef result = HAL_OK;  /* 四台电机的综合操作结果 */
    HAL_StatusTypeDef status;           /* 当前电机的操作结果 */
    BSP_X42S_t motor;
    uint8_t i;

    for(i = 0U; i < 4U; i++)
    {
        motor = app_chassis.motor[i];

        /* 清除旧应答，发送当前电机的使能或失能命令 */
        osMessageQueueReset(motor_ack_queue);
        status = BSP_X42S_Enable(motor, enabled);

        if(status == HAL_OK)
        {
            status = Motor_WaitAck(motor->address, X42S_FUNC_ENABLE, MOTOR_ACK_TIMEOUT_MS);
        }

        /* 记录所有失败，保留首次错误作为整体结果 */
        if(status != HAL_OK)
        {
            Log_Printf("Motor %u %s FAIL:%d\r\n", (unsigned int)motor->address,
                      (enabled ? "enable" : "disable"), (int)status);

            if(result == HAL_OK)
            {
                result = status;
            }
        }
        osDelay(10U);
    }
    return result;
}

/**
 * @brief 逐台发送四轮目标转速，并等待每台电机的确认应答
 * @param rpm           四轮目标转速，单位为 rpm
 * @param stop_on_error true 表示首次失败后退出循环，false 表示继续尝试剩余电机
 * @return 全部成功返回 HAL_OK，否则返回首次失败的状态码
 * @note 发送零速停车命令时必须使用false，避免单台失败影响其他电机停车
 */
static HAL_StatusTypeDef Motor_SendWheelRpm(const int16_t rpm[4], bool stop_on_error)
{
    HAL_StatusTypeDef result = HAL_OK;
    HAL_StatusTypeDef status;
    BSP_X42S_t motor;
    uint8_t i;

    for(i = 0U; i < 4U; i++)
    {
        motor = app_chassis.motor[i];

        /* 清除旧应答，发送当前车轮的目标转速 */
        osMessageQueueReset(motor_ack_queue);
        status = App_Chassis_SetOneWheelRpm(i, rpm[i]);

        if(status == HAL_OK)
        {
            status = Motor_WaitAck(motor->address, X42S_FUNC_SPEED, MOTOR_ACK_TIMEOUT_MS);
        }
        /* 记录所有失败，保留首次错误作为整体结果 */
        if(status != HAL_OK)
        {
            Log_Printf("Motor %u speed FAIL:%d\r\n", (unsigned int)motor->address, (int)status);
            if(result == HAL_OK)
            {
                result = status;
            }
            /* 停车时不提前退出，继续尝试剩余电机 */
            if(stop_on_error)
            {
                break;
            }
        }
        osDelay(10U);
    }
    return result;
}

/**
 * @brief 向全部底盘电机发送零速命令并检查应答
 * @return HAL_OK 全部成功，否则返回首次失败的状态码
 * @note 单台电机操作失败时，仍继续尝试其余电机
 */
HAL_StatusTypeDef App_Motor_Stop(void)
{
    const int16_t zero_rpm[4] = {0};

    return Motor_SendWheelRpm(zero_rpm, false);
}

/**
 * @brief 流水线发送四轮目标转速，并统一收集电机应答
 * @param rpm 四轮目标转速，单位为 rpm
 * @retval HAL_OK      四台电机均返回成功应答
 * @retval HAL_TIMEOUT 在规定时间内未收齐全部应答，或底层发送超时
 * @retval HAL_ERROR   应答收集器初始化失败、收到错误应答或底层发送错误
 * @note 按固定时间间隔依次发送命令，不逐台等待应答
 * @note 按电机地址匹配应答，允许应答乱序到达
 * @note 发送与应答收集共用同一个超时计时起点
 * @note 发送失败时直接返回底层状态码，部分电机可能已执行新命令
 */
static HAL_StatusTypeDef Motor_SendWheelRpmFast(const int16_t rpm[4])
{
    X42S_AckSet_t acks;
    X42S_Response_t response;
    uint8_t address[4];
    uint32_t start_tick;
    uint32_t elapsed;
    HAL_StatusTypeDef status;
    uint8_t i;

    /* 获取四台电机的通信地址，用于后续应答匹配 */
    for(i = 0U; i < 4U; i++)
    {
        address[i] = app_chassis.motor[i]->address;
    }

    /* 初始化应答收集器，指定目标电机地址及调速功能码 */
    if(!X42S_AckSet_Init(&acks, address, X42S_FUNC_SPEED))
    {
        return HAL_ERROR;
    }

    /* 送前统一清除旧应答，避免发送过程中丢弃已收到的有效应答 */
    osMessageQueueReset(motor_ack_queue);

    /* 记录本轮命令发送及应答收集的起始时刻 */
    start_tick = osKernelGetTickCount();

    /* 依次发送四轮速度命令，发送期间不阻塞等待单台电机应答 */
    for(i = 0U; i < 4U; i++)
    {
        status = App_Chassis_SetOneWheelRpm(i, rpm[i]);
        if(status != HAL_OK)
        {
            Log_Printf("Motor %u fast send FAIL:%d\r\n", (unsigned int)address[i], (int)status);
            return status;
        }
        osDelay(MOTOR_SEND_GAP_MS);
    }

    /* 按电机地址收集应答，直到全部收齐或达到超时期限 */
    while(!X42S_AckSet_Complete(&acks))
    {
        elapsed = osKernelGetTickCount() - start_tick;

        /* 根据已消耗的时间计算剩余等待时间，避免重复等待导致超时延长 */
        if(elapsed >= MOTOR_ACK_TIMEOUT_MS)
        {
            Log_Printf("Motor fast ack timeout ok:0x%02X err:0x%02X\r\n",
                       (unsigned int)acks.ok_mask, (unsigned int)acks.err_mask);
            return HAL_TIMEOUT;
        }

        if(osMessageQueueGet(motor_ack_queue, &response, NULL, MOTOR_ACK_TIMEOUT_MS - elapsed) == osOK)
        {
            X42S_AckSet_Feed(&acks, &response);
        }
    }

    /* 应答全部收齐后，检查是否存在电机执行失败的情况 */
    if(!X42S_AckSet_AllOk(&acks))
    {
        Log_Printf("Motor fast ack error ok:0x%02X err:0x%02X\r\n",
                   (unsigned int)acks.ok_mask, (unsigned int)acks.err_mask);
        return HAL_ERROR;
    }
#if APP_LOG_MOTOR_SEND_TIME
    Log_Printf("Fast send %lu ms\r\n", (unsigned long)(osKernelGetTickCount() - start_tick));
#endif
    return HAL_OK;
}

/**
 * @brief 设置底盘四轮目标转速并检查电机应答
 * @param rpm 四轮目标转速数组，单位为 rpm
 * @retval HAL_OK 全部成功，是否返回相应的错误状态码
 * @note 根据MOTOR_FAST_SEND配置选择速度命令发送方式
 * @note 零速停车应使用，App_Motor_Stop()
 */
HAL_StatusTypeDef App_Motor_SetWheelRpm(const int16_t rpm[4])
{
#if MOTOR_FAST_SEND
    return Motor_SendWheelRpmFast(rpm);
#else
    return Motor_SendWheelRpm(rpm, true);
#endif
}
