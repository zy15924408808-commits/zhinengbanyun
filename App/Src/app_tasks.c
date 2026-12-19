#include "app_tasks.h"
#include "app_motor.h"
#include "board.h"
#include "cmsis_os.h"
#include "log.h"
#include "app_chassis.h"
#include "app_config.h"
#include "app_imu.h"
#include "odometry.h"
#include "app_status.h"
#include "heading.h"
#include <stdbool.h>
#include <string.h>

/* 初始化应用层所需的公共服务及各功能模块 */
void App_Init(void)
{
    if(!Log_Init())
    {
        Error_Handler();
        return;
    }

    if(!App_Motor_Init())
    {
        Error_Handler();
        return;
    }
}

/* ---- 直线里程计测试参数 ---- */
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
    status = App_Motor_ReadAllPositions(now_pos);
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

/**
 * @brief 根据当前航向与目标航向的偏差，动态修正四轮目标转速
 * @param odom       里程计对象，提供当前航向角
 * @param target_rad 目标航向角，单位为rad
 * @param turn_rpm   上一次成功发送的转向分量，单位为rpm
 * @param wheel_rpm  四轮目标转速数组，单位为rpm
 * @return HAL_OK 无需调整或调整成功，其他值表示计算或通信异常
 * @note 仅在转向分量发生变化时重新计算并发送四轮转速，
 *       减少重复通信对底盘控制周期的影响
 * @note 速度命令发送成功后，才更新转向分量及四轮目标转速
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
    status = App_Motor_SetWheelRpm(new_rpm);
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
        status = App_Motor_SetAllEnabled(true);
    }

    /* 读取四个电机当前的编码器位置 */
    if(status == HAL_OK)
    {
        status = App_Motor_ReadAllPositions(last_pos);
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
        status = App_Motor_SetWheelRpm(wheel_rpm);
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

    /* 发送四轮零速命令，并保存停车操作结果 */
    stop_status = App_Motor_Stop();

    if(moving)
    {
        /* 等待后尝试记录最终位姿；固定延时不代表已经确认停稳 */
        osDelay(200);
        if(Chassis_OdomStep(&odom, last_pos) == HAL_OK)
        {
            Odom_LogPose("final", &odom);
        }
    }

    /* 无论零速命令是否成功，均尝试让全部电机失能 */
    disable_status = App_Motor_SetAllEnabled(false);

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
