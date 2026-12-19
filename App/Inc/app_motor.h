#ifndef APP_MOTOR_H
#define APP_MOTOR_H

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

/* 初始化电机通信队列，串口接收回调及电机接收任务 */
bool App_Motor_Init(void);

/* 控制四台底盘电机使能或失能，1使能，0失能 */
HAL_StatusTypeDef App_Motor_SetAllEnabled(bool enabled);

/* 设置四轮目标转速并检查应答，轮序为左前、右前、左后、右后 */
HAL_StatusTypeDef App_Motor_SetWheelRpm(const int16_t rpm[4]);

/* 逐台发送零速命令，单台失败时仍继续尝试其余电机 */
HAL_StatusTypeDef App_Motor_Stop(void);

/* 依次读取四台电机的编码器累计位置，仅在全部成功时使用整组结果 */
HAL_StatusTypeDef App_Motor_ReadAllPositions(int32_t pos[4]);

#endif /* APP_MOTOR_H */
