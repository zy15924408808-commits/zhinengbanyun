#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* ---- 底盘几何参数（2026-11-17 实测），单位 mm -- -- */
/* 有效轮径:外径实测77mm，临时值79.9mm(2026-11-19在实验室地面用1m直线标定)，比赛场地需要重新标定 */
#define CHASSIS_WHEEL_DIAMETER_MM   79.9f       /* 麦轮直径 */
#define CHASSIS_WHEELBASE_MM        206.0f      /* 前后轮轴心距离 */
#define CHASSIS_TRACK_MM            220.0f      /* 左右轮中心距离 */
#define CHASSIS_COUNTS_PER_REV      65536.0f    /* X42S Emm固件一圈的计数 */

/* ---- 距离修正系数：实际距离 / 里程计距离(实验室地面标定，比赛场地需要重新标定) ---- */
#define CHASSIS_SCALE_X             1.0f        /* 前进：残差约0.8%,暂不修正 */
#define CHASSIS_SCALE_Y             0.944f      /* 横移：2026-11-21三次测试，卷尺/OLED=0.944f*/

/* ---- 里程计测试模式：只改 ODOM_TEST_MODE 这一行 ---- */
#define ODOM_TEST_MODE_FORWARD      0           /* 前进1m */
#define ODOM_TEST_MODE_STRAFE       1           /* 向左横移1m */
#define ODOM_TEST_MODE_SPIN         2           /* 原地左转360° */
#define ODOM_TEST_MODE              ODOM_TEST_MODE_FORWARD

/* ---- IMU 上报和轮询：测量实验时一次只改一个数 ---- */
#define IMU_REPORT_INTERVAL_MS      20         /* BNO080上报间隔，单位ms */
#define IMU_POLL_PERIOD_MS          5         /* 传感器任务轮询周期，单位ms */

/* ---- 航向保持：前进、横移时用 IMU 航向修正转向 ---- */
#define HEADING_HOLD_ENABLE         1           /* 1打开航向保持，0关闭（用来和不保持的结果做对比） */
#define HEADING_KP_RPM_PER_DEG      1.0f        /* 比例增益：航向每偏1度，叠加多少rpm的转向分量 */
#define HEADING_MAX_TURN_RPM        6           /* 转向分量绝对值上限（rpm），测试速度是60rpm，所以最多占10% */
#define HEADING_DEADBAND_DEG        0.7f        /* 死区：航向误差绝对值小于它时输出0，不能为负：为0表示不要死区 */
#define HEADING_ABORT_DEG           15.0f       /* 航向误差绝对值超过它就认为出了问题(传感器异常、符号反了、被撞)，不在修正 */

/* ---- 电机通信参数 ---- */
#define MOTOR_FAST_SEND             1           /* 1：流水线发送，0：逐台发送 */
#define MOTOR_SEND_GAP_MS           2U          /* 流水线发送命令间隔，单位ms */
#define MOTOR_ACK_TIMEOUT_MS        200U        /* 电机应答超时时间，单位ms */
#define APP_LOG_MOTOR_SEND_TIME     0           /* 电机流水线发送耗时日志开关 */

/* ---- 日志开关：1 打开，0 关闭 ---- */
#define APP_LOG_IMU                 0           /* 每次 IMU 变更都打印四元数和航向 */
#define APP_LOG_MOTOR_POS           0           /* 每次收到 0x36 应答都打印位置 */
#define APP_LOG_IMU_STATS           1           /* 每秒打印一行 IMU 接收统计 */

#endif  /* APP_CONFIG_H */
