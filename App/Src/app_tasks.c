#include "app_tasks.h"
#include "board.h"
#include "cmsis_os.h"
#include "log.h"
#include "app_chassis.h"
#include "app_config.h"
#include "app_imu.h"
#include "odometry.h"
#include "app_status.h"
#include <stdbool.h>
#include <string.h>
#include "heading.h"

typedef struct
{
  uint16_t len;
  uint8_t data[64];
}MotorRxChunk_t;

static osMessageQueueId_t motor_rx_queue;
static osMessageQueueId_t motor_ack_queue;          /* 保存电机应答消息的队列 */
static volatile uint32_t motor_rx_drop_count = 0U;  /* 接收回调累计丢弃的数据块数量 */
static osThreadId_t MotorRxTaskHandle;
static const osThreadAttr_t MotorRxTask_attributes = {
  .name = "MotorRxTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
static void MotorUartRxCallback(uint8_t *data, uint16_t len);
static void StartMotorRxTask(void *argument);

/* 初始化日志和电机接收队列，注册串口接收回调，并创建电机接收任务 */
void App_RTOS_Init(void)
{
    if(!Log_Init())
    {
        Error_Handler();
        return;
    }
    /* 创建存放原始电机数据块队列 */
    motor_rx_queue = osMessageQueueNew(8U, sizeof(MotorRxChunk_t), NULL);

    if (motor_rx_queue == NULL)
    {
        Error_Handler();
        return;
    }

    /* 创建电机应答数据队列 */
    motor_ack_queue = osMessageQueueNew(8U, sizeof(X42S_Response_t), NULL);
    if(motor_ack_queue == NULL)
    {
        Error_Handler();
        return;
    }
    /* 注册接收回调函数 */
    BSP_USART_SetRxCallback(motor_uart, MotorUartRxCallback);
    /* 创建电机接收任务 */
    MotorRxTaskHandle = osThreadNew(StartMotorRxTask, NULL, &MotorRxTask_attributes);

    if (MotorRxTaskHandle == NULL)
    {
        Error_Handler();
        return;
    }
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
    /* 任务运行后再启动 DMA，确保调度器和队列已经运行 */
    status = BSP_USART_StartReceiveToIdle(motor_uart);
    /* 电机串口的DMA接收启动*/
    Log_Printf("Motor RX DMA start:%d\r\n", (int)status);

    for (;;)
    {
        if (osMessageQueueGet(motor_rx_queue,&message,NULL,osKernelGetTickFreq()) == osOK)
        {
          for (i = 0U; i < message.len; i++)
          {
            if (X42S_ParseByte(&parser,message.data[i],&response))
            {
                /* 将电机的应答消息放到motor_ack_queue队列 */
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
                    Log_Printf("Motor ACK addr:%u function:0x%02X status:0x%02X\r\n",
                        (unsigned int)response.address,
                        (unsigned int)response.function,
                        (unsigned int)response.status); 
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
                   (unsigned long)__HAL_DMA_GET_COUNTER(
                       motor_uart->huart->hdmarx),
                   (unsigned long)HAL_UART_GetError(
                       motor_uart->huart));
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

/* ---- 直线里程计测试参数 ---- */
#define MOTOR_ACK_TIMEOUT_MS    200U        /* 等待单条电机应答的上限 */
#define IMU_MAX_AGE_MS          100U        /* IMU 航向超过这个时间没更新就认为失效 */

#define ODOM_PERIOD_MS          20U         /* 里程计更新周期 */
#define ODOM_LOG_EVERY          10U         /* 每10个周期（200ms）打印一次位姿 */

/* 三种测试的运动分量和超时由 ODOM_TEST_MODE 决定 */
#if ODOM_TEST_MODE == ODOM_TEST_MODE_FORWARD
#define ODOM_TEST_CMD_FORWARD   60          /* 前进转速，约250mm/s */
#define ODOM_TEST_CMD_LEFT      0
#define ODOM_TEST_CMD_TURN      0
#define ODOM_TEST_TIMEOUT_MS    8000U       /* 正常约4s走完，超时强制停车 */
#elif ODOM_TEST_MODE == ODOM_TEST_MODE_STRAFE
#define ODOM_TEST_CMD_FORWARD   0
#define ODOM_TEST_CMD_LEFT      60          /* 向左横移，理想速度约250mm/s */
#define ODOM_TEST_CMD_TURN      0
#define ODOM_TEST_TIMEOUT_MS    8000U
#else
#define ODOM_TEST_CMD_FORWARD   0
#define ODOM_TEST_CMD_LEFT      0
#define ODOM_TEST_CMD_TURN      60          /* 原地左转，理想约67度/秒，转一圈约5.4s */
#define ODOM_TEST_TIMEOUT_MS    9000U
#endif
#define ODOM_TEST_TARGET_MM     1000.0f     /* 前进、横移走到这个距离就停 */
#define ODOM_TEST_TARGET_RAD    6.2831853f  /* 原地旋转转到这个角度就停：360° */
#define RAD_TO_DECIDEG          572.957795f /* 弧度换算成0.1度 */

/**
 * @brief 依次控制四台底盘电机使能或失能
 * @param enable 1 表示使能，0 表示失能
 * @return 全部成功返回 HAL_OK，否则返回首次失败的状态码
 * @note 单台电机操作失败时仍继续尝试剩余电机
 */
static HAL_StatusTypeDef Motor_SetEnableAll(uint8_t enable)
{
    HAL_StatusTypeDef result = HAL_OK;
    HAL_StatusTypeDef status;
    BSP_X42S_t motor;
    uint8_t i;

    for(i = 0U; i < 4U; i++)
    {
        motor = app_chassis.motor[i];

        /* 清除旧应答，发送当前电机的使能或失能命令 */
        osMessageQueueReset(motor_ack_queue);
        status = BSP_X42S_Enable(motor, enable);

        if(status == HAL_OK)
        {
            status = Motor_WaitAck(motor->address, X42S_FUNC_ENABLE, MOTOR_ACK_TIMEOUT_MS);
        }
        /* 记录所有失败，保留首次错误作为整体结果 */
        if(status != HAL_OK)
        {
            Log_Printf("Motor %u %s FAIL:%d\r\n", (unsigned int)motor->address,
                      (enable != 0U) ? "enable" : "disable", (int)status);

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
static HAL_StatusTypeDef Chassis_SendWheelRpm(const int16_t rpm[4], bool stop_on_error)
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

/*
 * 流水线发送四轮转速：四条命令之间只隔 MOTOR_SEND_GAP_MS，发完以后再一起收四个应答
 * 和 Chassis_SendWheelRpm 的区别：不再“发一台、等一台应答、再延时 10 ms”，省下的是每台之间的等待
 * 命令内容和应答格式都和原来一样，没有用新的电机协议功能；仍然检查每台电机的应答
 * rpm[4]:四台电机的目标转速
 * 返回 HAL_OK：四台都返回了成功应答；HAL_TIMEOUT：超时没收齐；HAL_ERROR：有电机返回了错误应答或者发送失败
 * 失败时有些电机可能已经收到了新命令，调用者必须当作故障处理（停车）
 */
static HAL_StatusTypeDef Chassis_SendWheelRpmFast(const int16_t rpm[4])
{
    X42S_AckSet_t acks;
    X42S_Response_t response;
    uint8_t address[4];
    uint32_t start_tick;
    uint32_t elapsed;
    HAL_StatusTypeDef status;
    uint8_t i;

    for(i = 0U; i < 4U; i++)
    {
        address[i] = app_chassis.motor[i]->address;
    }

    if(!X42S_AckSet_Init(&acks, address, X42S_FUNC_SPEED))
    {
        return HAL_ERROR;
    }

    /* 只清一次队列：之后收到的应答都当作是这一批命令的 */
    osMessageQueueReset(motor_ack_queue);
    start_tick = osKernelGetTickCount();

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

    /* 收应答：按地址对号入座，直到四台都回了话或者超时 */
    while(!X42S_AckSet_Complete(&acks))
    {
        elapsed = osKernelGetTickCount() - start_tick;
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

/* 发车和航向修正用这个：按 MOTOR_FAST_SEND 选择流水线发送或者逐台发送；停车不用它，停车始终逐台发送 */
#if MOTOR_FAST_SEND
#define Chassis_ApplyWheelRpm(rpm)  Chassis_SendWheelRpmFast(rpm)
#else
#define Chassis_ApplyWheelRpm(rpm)  Chassis_SendWheelRpm((rpm), true)
#endif


/* 
 * 依次读取四个电机的当前位置，并将读取结果分别保存到pos[0]~pos[3]中
 */
static HAL_StatusTypeDef Motor_ReadAllPositions(int32_t pos[4])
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

/* 
 * 在机器人停止运动时，再读取一次四个电机的编码器位置和IMU航向角，计算这段时间四个轮子实际移动的距离(编码器计数差值)，然后更新机器人的里程计数据。
 * odom:里程计对象，保存机器人的位置、姿态等信息,last_pose[4]:保存上一次读取的四个电机编码器位置。
 */
static HAL_StatusTypeDef Chassis_OdomStep(Odom_t *odom, int32_t last_pose[4])
{
    /* 保存当前四个电机的编码器位置 */
    int32_t now_pos[4];
    /* 保存四个电机本次运动的计数增量 */
    int32_t delta[4];
    /* 保存IMU当前航向角，单位为弧度 */
    float yaw_rad;
    /* 保存函数执行状态 */
    HAL_StatusTypeDef status;
    uint8_t i;
    /* 读取四个电机当前的编码器位置 */
    status = Motor_ReadAllPositions(now_pos);
    if(status != HAL_OK)
    {
        return status;
    }
    /* 获取IMU航向角 */
    if(!App_Imu_GetYawRad(&yaw_rad, IMU_MAX_AGE_MS))
    {
        Log_Printf("IMU yaw stale\r\n");
        return HAL_ERROR;
    }
    /* 计算四个轮子的编码器增量 */
    for(i = 0U; i < 4U; i++)
    {
        /* 先计算编码器位置变化量 */
        /* 然后统一四个轮子的前进方向 */
        delta[i] = App_Chassis_ToForwardCount(i, Odom_CountDelta(now_pos[i], last_pose[i]));
        /* 更新上一次的位置记录 */
        last_pose[i] = now_pos[i];
    }
    /* 更新里程计 */
    Odom_Update(odom, delta, yaw_rad);
    return HAL_OK;
}

/* 打印位姿：坐标取整到mm，角度单位0.1度，避免在控制任务里格式化浮点数 */
static void Odom_LogPose(const char *tag, const Odom_t *odom)
{
    Log_Printf("Odom %s x:%ld y:%ld th:%ld enc_th:%ld\r\n", tag, 
              (long)odom->pose.x_mm, (long)odom->pose.y_mm,
              (long)(odom->total_theta_rad * RAD_TO_DECIDEG),
              (long)(odom->total_enc_theta_rad * RAD_TO_DECIDEG));
}
/* 测试是否已经达到目标：前进看x、横移看y，原地旋转看IMU累计转角 */
static bool Odom_TestReached(const Odom_t *odom)
{
#if ODOM_TEST_MODE == ODOM_TEST_MODE_FORWARD
    return odom->pose.x_mm >= ODOM_TEST_TARGET_MM;
#elif ODOM_TEST_MODE == ODOM_TEST_MODE_STRAFE
     return odom->pose.y_mm >= ODOM_TEST_TARGET_MM;
#else
    return odom->total_theta_rad >= ODOM_TEST_TARGET_RAD;
#endif
}
/*
 * 航向保持：根据当前航向算出转向分量，只有取整后的值变了才重新计算并发送四轮转速
 * 为什么不每个周期都发送：Chassis_SendWheelRpm要逐台发送并等应答，一遍至少44ms
 * 每个20ms周期都发会吧里程计周期拖慢；而1rpm的分辨率下转向分量大多数周期并不变化
 * odom：里程计对象（读取当前场地航向），target_rad：目标航向，
 * turn_rpm：上一次发送出去的转向分量（输入输出：发送成功后更新）
 * wheel_rpm：四轮目标转速（输入输出：发送成功后更新）
 * 返回 HAL_OK 表示发送成功，HAL_ERROR 表示计算或发送失败，HAL_TIMEOUT 表示等待电机应答超时
 *
*/
static HAL_StatusTypeDef Chassis_HoldHeading(const Odom_t *odom, float target_rad, int16_t *turn_rpm, int16_t wheel_rpm[4])
{
#if HEADING_HOLD_ENABLE
    static const Heading_Config_t heading_cfg = {
        HEADING_KP_RPM_PER_DEG * 57.2957795f,  /* 每度换成弧度 */
        HEADING_MAX_TURN_RPM,
        HEADING_DEADBAND_DEG * 0.01745329252f,  /* 度换成弧度 */
        HEADING_ABORT_DEG * 0.01745329252f      /* 度换成弧度 */
    };
    int16_t new_turn;
    int16_t new_rpm[4];
    HAL_StatusTypeDef status;

    if(!Heading_Calc(&heading_cfg, target_rad, odom->pose.theta_rad, &new_turn))
    {
        Log_Printf("Heading error too large or invalid\r\n");
        return HAL_ERROR;
    }
    /* 转向分量没变就什么都不做 */
    if(new_turn == *turn_rpm)
    {
        return HAL_OK;
    }
    /* 转向分量叠加到前进、横移分量上，重新算四轮转速 */
    status = App_Chassis_CalcWheelRpm(ODOM_TEST_CMD_FORWARD, ODOM_TEST_CMD_LEFT, new_turn, new_rpm);
    if(status != HAL_OK)
    {
        return status;
    }
    status = Chassis_ApplyWheelRpm(new_rpm);
    if(status != HAL_OK)
    {
        return status;
    }

    /* 全部发送成功才更新记录，失败时保留旧值，调用者会停车 */
    *turn_rpm = new_turn;
    memcpy(wheel_rpm, new_rpm, sizeof(new_rpm));
    return HAL_OK;
#else
    (void)odom; (void)target_rad; (void)turn_rpm; (void)wheel_rpm;
    return HAL_OK;
#endif
}
/* 把当前位姿和测试结果发布给UI任务，由UI任务画到OLED上 */
static void Odom_Report(App_OdomTestState_t state, const Odom_t *odom, HAL_StatusTypeDef result, uint32_t cycles, uint32_t overruns)
{
    App_OdomReport_t report;

    report.state = state;
    report.x_mm = (int32_t)odom->pose.x_mm;
    report.y_mm = (int32_t)odom->pose.y_mm;
    report.th_decideg = (int32_t)(odom->total_theta_rad * RAD_TO_DECIDEG);
    report.enc_th_decideg = (int32_t)(odom->total_enc_theta_rad * RAD_TO_DECIDEG);
    report.result = (int32_t)result;
    report.cycles = cycles;
    report.overruns = overruns;

    App_Status_PublishOdom(&report);
}
/* 底盘里程计测试控制任务
 * 初始化底盘和里程计,等待电机和IMU准备就绪,获取四个电机的初始位置,控制机器人直线向前运动,
 * 周期性读取电机位置计算机器人实际移动距离,达到目标距离或发生异常时停车,最后输出里程计测试结果
*/
void App_ControlTask(void *argument)
{
    static const Odom_Config_t odom_cfg = {
        CHASSIS_WHEEL_DIAMETER_MM,
        CHASSIS_WHEELBASE_MM / 2.0f,
        CHASSIS_TRACK_MM / 2.0f,
        CHASSIS_COUNTS_PER_REV,
        CHASSIS_SCALE_X,
        CHASSIS_SCALE_Y
    };
    /* 定义机器人初始位姿 */
    const Odom_Pose_t origin = {0.0f, 0.0f, 0.0f};
    /* 四个电机的停车转速 */
    const int16_t zero_rpm[4] = {0, 0, 0, 0};
    /* 保存运动学计算得到的四轮目标转速 */
    int16_t wheel_rpm[4] = {0, 0, 0, 0};
    /* 当前已经发出去的转向分量，用于判断是否需要重新计算 */
    int16_t turn_rpm = 0;
    /* 航向保持的目标航向：发车时的航向，也就是里程计原点的航向 */
    float target_heading_rad = 0.0f;
    /* 保存上一次读取的四个电机位置 */
    int32_t last_pos[4] = {0, 0, 0, 0};
    /* 里程计对象，保存配置和机器人位姿等信息 */
    Odom_t odom;
    /* IMU获取的航向角 */
    float yaw_rad = 0.0f;
    /* 测试开始时的系统时间 */
    uint32_t start_tick;
    /* 下一次周期执行的目标时间 */
    uint32_t next_tick;
    /* 里程计更新次数 */
    uint32_t cycles = 0U;
    /* 周期执行超时次数 */
    uint32_t overruns = 0U;
    /* 保存初始化和运动阶段的执行结果 */
    HAL_StatusTypeDef status = HAL_OK;
    /* 保存四轮零速命令的发送与应答结果 */
    HAL_StatusTypeDef stop_status;
    /* 保存四轮失能命令的发送与应答结果 */
    HAL_StatusTypeDef disable_status;
    /* 保存最终报告使用的综合结果 */
    HAL_StatusTypeDef final_status;
    /* 标记是否已经开始运动 */
    bool moving = false;

    (void)argument;
    memset(&odom, 0, sizeof(odom));
    /* 初始化底盘 */
    App_Chassis_Init();

    /* 等待电机上电、IMU 开始出数据 */
    osDelay(2000);
    /* 初始化里程计 */
    if(!Odom_Init(&odom, &odom_cfg))
    {
        Log_Printf("Odom init FAIL\r\n");
        status = HAL_ERROR;
    }

    /* 检查IMU航向角，没有有效航向就不发车 */
    if(status == HAL_OK && !App_Imu_GetYawRad(&yaw_rad, IMU_MAX_AGE_MS))
    {
        Log_Printf("IMU yaw not ready, test aborted\r\n");
        status = HAL_ERROR;
    }
    /* 使能电机 */
    if(status == HAL_OK)
    {
        status = Motor_SetEnableAll(1U);
    }
    /* 读取四个电机当前的编码器位置 */
    if(status == HAL_OK)
    {
        status = Motor_ReadAllPositions(last_pos);
    }
    /* 设置初始位姿并计算四轮转速 */
    if(status == HAL_OK)
    {
        /* 设置里程计初始位姿 */
        Odom_SetPose(&odom, origin, yaw_rad);
        target_heading_rad = origin.theta_rad;
        /* 计算四个轮子的目标转速 */
        status = App_Chassis_CalcWheelRpm(ODOM_TEST_CMD_FORWARD, ODOM_TEST_CMD_LEFT, ODOM_TEST_CMD_TURN, wheel_rpm);
    }
    /* 启动机器人 */
    if(status == HAL_OK)
    {
        Log_Printf("Odom test start: mode %d\r\n", (int)ODOM_TEST_MODE);
        moving = true;
        Odom_Report(APP_ODOM_TEST_RUN, &odom, HAL_OK, 0U, 0U);
        /* 将四个轮子的目标转速发送给电机 */
        status = Chassis_ApplyWheelRpm(wheel_rpm);
    }

    /* 固定周期更新里程计：走够距离、超时或通信失败都会退出 */
    start_tick = osKernelGetTickCount();
    next_tick = start_tick;
    while(status == HAL_OK)
    {
        next_tick += ODOM_PERIOD_MS;
        if(osDelayUntil(next_tick) != osOK)
        {
            /* 上一周期耗时超过 ODOM_PERIOD_MS，记一次超时 */
            overruns++;
        }
        /* 更新里程计 */
        status = Chassis_OdomStep(&odom, last_pos);
        if(status != HAL_OK)
        {
            break;
        }
        /* 记录更新次数 */
        cycles++;
        /* 航向保持：前进、横移测试才需要；原地旋转测试本来就在转，不能保持航向 */
#if ODOM_TEST_MODE != ODOM_TEST_MODE_SPIN
        status = Chassis_HoldHeading(&odom, target_heading_rad, &turn_rpm, wheel_rpm);
        if(status != HAL_OK)
        {
            break;
        }
#endif
        /* 定期打印机器人位姿 */
        if((cycles % ODOM_LOG_EVERY) == 0U)
        {
            Odom_LogPose("run", &odom);
            Odom_Report(APP_ODOM_TEST_RUN, &odom, HAL_OK, cycles, overruns);
        }
        /* 判断是否达到目标距离 */
        if(Odom_TestReached(&odom))
        {
            break;
        }
        /* 判断是否超时 */
        if((osKernelGetTickCount() - start_tick) >= ODOM_TEST_TIMEOUT_MS)
        {
            Log_Printf("Odom test timeout\r\n");
            status = HAL_TIMEOUT;
        }
    }

    /* 不论成功失败都停车：每台都尝试，不因单台失败中断 */
    stop_status = Chassis_SendWheelRpm(zero_rpm, false);

    if(moving)
    {
        /* 等待后尝试记录最终位姿；固定延时不代表已经确认停稳 */
        osDelay(200);
        if(Chassis_OdomStep(&odom, last_pos) == HAL_OK)
        {
            Odom_LogPose("final", &odom);
        }
    }
    /* 尝试让四台电机失能，并保存发送与应答结果 */
    disable_status = Motor_SetEnableAll(0U);

    /* 按初始化与运动、零速命令、失能命令的顺序保留首个失败 */
    final_status = status;
    if(final_status == HAL_OK)
    {
        final_status = stop_status;
    }
    if(final_status == HAL_OK)
    {
        final_status = disable_status;
    }

    /* 分别记录各阶段结果，避免综合结果掩盖后续异常 */
    Log_Printf("Odom phases run:%d stop:%d disable:%d\r\n", (int)status, (int)stop_status, (int)disable_status);
    Log_Printf("Odom test result:%d cycles:%lu overruns:%lu\r\n", (int)final_status, (unsigned long)cycles, (unsigned long)overruns);

    /* 完成零速和失能命令处理后，再发布最终结果 */
    Odom_Report(APP_ODOM_TEST_DONE, &odom, final_status, cycles, overruns);

    for(;;)
    {
        osDelay(1000);
    }
}
