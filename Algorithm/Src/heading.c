#include "heading.h"
#include "odometry.h"
#include <math.h>
#include <stddef.h>

#define HEADING_ANGLE_LIMIT_RAD 100.0f  /* 输入角度的合理范围，超出就拒绝：防止 Odom_WrapAngle 在极大数值上循环过久 */
#define HEADING_KP_LIMIT        1.0e6f  /* 增益上限，防止 kp * 0得到NaN */

bool Heading_Calc(const Heading_Config_t *cfg, float target_rad, float current_rad, int16_t *turn_rpm)
{
    float error;
    float output;
    float limit;

    if(turn_rpm == NULL)
    {
        return false;
    }
    /* 先把输出置0：之后任何一条失败路径都不会留下旧值 */
    *turn_rpm = 0;

    /* 所有比较都写成“满足合法条件才通过”,这样 NaN（和任何比较都为 false）会被自然拒绝 */
    if(cfg == NULL || !(cfg->kp_rpm_per_rad > 0.0f && cfg->kp_rpm_per_rad < HEADING_KP_LIMIT) || 
        cfg->max_turn_rpm <= 0 || !(cfg->deadband_rad >= 0.0f) ||
        !(cfg->abort_rad > cfg->deadband_rad) || 
        !(fabsf(target_rad) <= HEADING_ANGLE_LIMIT_RAD) || 
        !(fabsf(current_rad) <= HEADING_ANGLE_LIMIT_RAD))
    {
        return false;
    }

    /* 目标减当前，规范到(-π,π]：走最短的路，跨±180°时不会反向绕远路 */
    error = Odom_WrapAngle(target_rad - current_rad);

    /* 误差大到离谱：传感器可能坏了、符号可能反了、车可能被撞，放弃修正并让调用者停车 */
    if(fabsf(error) > cfg->abort_rad)
    {
        return false;
    }

    /* 死区：误差足够小就不修正，输出保持 0 */
    if(fabsf(error) < cfg->deadband_rad)
    {
        return true;
    
    }

    output = cfg->kp_rpm_per_rad * error;

    /* 限幅 */
    limit = (float)cfg->max_turn_rpm;
    if(output > limit)
    {
        output = limit;
    }
    else if(output < -limit)
    {
        output = -limit;
    }

    /* 四舍五入到整数 rpm：电机速度命令的分辨率就是1rpm */
    /*turn_rpm修正量*/
    *turn_rpm = (int16_t)((output >= 0.0f) ? (output +0.5f) : (output - 0.5f));

    return true;
}
