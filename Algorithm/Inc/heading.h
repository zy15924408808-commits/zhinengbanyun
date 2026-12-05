#ifndef HEADING_H
#define HEADING_H

#include <stdbool.h>
#include <stdint.h>

/* 航向保持控制器参数（比例控制+死区） */
typedef struct
{
    float kp_rpm_per_rad;       /* 比例增益：航向误差每1rad，输出多少rpm的转向分量 */
    int16_t max_turn_rpm;       /* 修正量允许的最大绝对值 */
    float deadband_rad;         /* 死区：误差绝对值小于它时输出0，不能为负：为0表示不要死区 */
    float abort_rad;            /* 航向误差绝对值超过它就认为出了问题(传感器异常、符号反了、被撞)，不在修正 */
}Heading_Config_t;

/*
 * 根据目标航向和当前航向，计算需要叠加的转向分量
 * 输出正数表示左转（逆时针），和App_Chassis_CalcWheelRpm的turn_rpm约定一致
 * target_rad、current_rad：弧度，逆时针为正，要求绝对值不超过100rad（里程计输出的航向角本来就在+-π内）
 * 死区的作用：误差在死区内时输出0、否则误差卡在“四舍五入刚好变成1rpm”的边界上时，输出会在0和+-1之间来回跳，每跳一次调用者就要重发一遍四个轮子
 * 返回false：参数非法（含NaN、无穷大），或者航向误差超过abort_rad：此时*turn_rpm一定被置0
 * 调用者必须把它当作故障处理（停车）,不能当作“不需要修正”
 */
bool Heading_Calc(const Heading_Config_t *cfg, float target_rad, float current_rad, int16_t *turn_rpm);


#endif /* HEADING_H */
