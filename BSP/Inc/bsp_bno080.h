#ifndef __BSP_BNO080_H__
#define __BSP_BNO080_H__

#include "main.h"
#include <stdbool.h>

#define BNO080_MAX_PACKET_SIZE      128
#define BNO080_READ_CHUNK_SIZE      32

#define BNO080_CHANNEL_COMMAND      0
#define BNO080_CHANNEL_EXECUTABLE   1
#define BNO080_CHANNEL_CONTROL      2
#define BNO080_CHANNEL_REPORTS      3
#define BNO080_CHANNEL_WAKE_REPORTS 4
#define BNO080_CHANNEL_GYRO         5

#define BNO080_REPORTID_ACCELEROMETER 0x01          /* 加速度计ID */
#define BNO080_REPORTID_GYROSCOPE     0x02          /* 陀螺仪ID */
#define BNO080_REPORTID_ROTATION_VECTOR 0x05        /* 旋转向量ID */
#define BNO080_REPORTID_GAME_ROTATION_VECTOR 0x08   /* 不使用磁力计 */

#define BNO080_Q_POINT_ACCELEROMETER  8             /* 加速度计Q格式小数点位置 */
#define BNO080_Q_POINT_GYROSCOPE      9             /* 陀螺仪Q格式小数点位置 */
#define BNO080_Q_POINT_ROTATION_VECTOR 14           /* 旋转向量Q格式小数点位置 */

/* 接收统计：用来测量实际上报速率、丢包和包拼接情况（只用于诊断，不影响数据路径） */
typedef struct
{
    volatile uint32_t int_count;        /* INT下降沿次数：只在中断里面累加（单写者） */
    uint32_t rx_count;                  /* 成功解析的旋转向量上报个数 */
    uint32_t i2c_error_count;           /* I2C传输返回错误（NACK、超时等），是fail_count的一部分 */
    uint32_t empty_count;               /* 读到长度字段小于4的空包，是fail_count的一部分 */
    uint32_t spurious_count;            /* 读包前INT脚已经是高电平，标志却是置为的：只统计，不改变读包行为 */
    uint32_t fail_count;                /* 读包失败次数：I2C出错，或者标志位后读到空包 */
    uint32_t seq_gap_count;             /* 序号缺口累计：IMU产生了但主机没收到的上报个数 */
    uint32_t long_packet_count;         /* 比已见过的最短包更长的包个数：说明多个上报备拼进了同一个包 */
    uint16_t min_length;                /* 已经见过的最短SHTP包长度(含4字节包头) */
    uint16_t max_length;                /* 已经见过的最长SHTP包长度(含4字节包头) */
    uint8_t  last_seq;                  /* 上一个上报的序号 */
    uint8_t  seq_valid;                 /* last_seq是否有效（收到第一个上报之前为0）*/
}BNO080_Stats_t;

/* BNO080对象 */
struct bsp_bno080
{
    I2C_HandleTypeDef  *hi2c;
    uint8_t             addr;          /* 7位I2C地址：0x4B或0x4A */

    GPIO_TypeDef        *rst_port;
    uint16_t            rst_pin;
    GPIO_TypeDef        *int_port;
    uint16_t            int_pin;

    /* SHTP协议缓冲区 */
    uint8_t             shtp_header[4];
    uint8_t             shtp_data[BNO080_MAX_PACKET_SIZE]; /* 暂存从BNO080读取出来的SHTP数据 */
    uint8_t             sequence_number[6]; /* 每个通道独立的包序列号 */

    volatile uint8_t    data_ready_flag;    /* INT中断置位, 任务读取后清零 */
    BNO080_Stats_t      stats;              /* 接收统计 */
    uint8_t             is_initialized;

    /* 解析后的传感器数据（已转换为浮点） */
    float               quat_i, quat_j, quat_k, quat_real;
    uint8_t             quat_accuracy;
    float               accel_x, accel_y, accel_z;
    uint8_t             accel_accuracy;
    float               gyro_x, gyro_y, gyro_z;
    uint8_t             gyro_accuracy;
};
typedef struct bsp_bno080 *BSP_BNO080_t;

/* 初始化BNO080对象：硬件复位 + 软复位 + 验证通信 */
bool BSP_BNO080_Init(BSP_BNO080_t bno, I2C_HandleTypeDef *hi2c, uint8_t addr,
                      GPIO_TypeDef *rst_port, uint16_t rst_pin,
                      GPIO_TypeDef *int_port, uint16_t int_pin);

/* 在HAL_GPIO_EXTI_Callback里调用，仅置位data_ready_flag，不做I2C操作 */
void BSP_BNO080_INT_Callback(BSP_BNO080_t bno);
/* 检查是否有新数据：若有则读包并解析，返回true；否则返回false */
bool BSP_BNO080_DataAvailable(BSP_BNO080_t bno);

/* 使能对应传感器上报，interval_ms为上报间隔(毫秒) */
void BSP_BNO080_EnableRotationVector(BSP_BNO080_t bno, uint16_t interval_ms);
void BSP_BNO080_EnableAccelerometer(BSP_BNO080_t bno, uint16_t interval_ms);
void BSP_BNO080_EnableGyro(BSP_BNO080_t bno, uint16_t interval_ms);

/* 使能不使用磁力计的旋转向量，interval_ms 单位为毫秒 */
void BSP_BNO080_EnableGameRotationVector(BSP_BNO080_t bno, uint16_t interval_ms);

/* 取出接收统计的一份拷贝：计数都是累计值，求速率请用两次读数相减
 * 注意：seq_gap_count只在只使能一种旋转向量上报时有意义（两种上报的序号各自独立）
*/
void BSP_BNO080_GetStats(BSP_BNO080_t bno, BNO080_Stats_t *out);

/* 读取已解析好的传感器数据(浮点值) */
void BSP_BNO080_GetQuaternion(BSP_BNO080_t bno, float *i, float *j, float *k, float *real);
void BSP_BNO080_GetAccel(BSP_BNO080_t bno, float *x, float *y, float *z);
void BSP_BNO080_GetGyro(BSP_BNO080_t bno, float *x, float *y, float *z);

/* 检查四元数是否有效，并计算绕Z轴的航向角，单位：度 */
bool BSP_BNO080_GetYaw(BSP_BNO080_t bno, float *yaw_deg);

#endif /* __BSP_BNO080_H__ */
