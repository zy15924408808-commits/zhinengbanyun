#ifndef APP_IMU_H
#define APP_IMU_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_bno080.h"

/* 发布最新航向角（传感器任务调度），输入单位为度 */
void App_Imu_PublishYawDeg(float yaw_deg);

/* 读取最新航向角，单位为弧度：从未发布过或超过 max_age_ms 没有更新时返回 false */
bool App_Imu_GetYawRad(float *yaw_rad, uint32_t max_age_ms);

/* 每秒打印一行 IMU 接收统计（受APP_LOG_IMU_STATS控制）
 * 放在传感器任务的循环里反复调用，函数内部自己判断是否已满1秒
 * read_ms：这次循环里读包用了多少毫秒，没有读包传0;用来统计一秒内的最大读包耗时。
 * 只能由传感器任务调用（内部有静态状态，没有加锁）
*/
void App_Imu_LogStats(BSP_BNO080_t imu, uint32_t read_ms);

#endif /* APP_IMU_H */
