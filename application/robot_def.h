/**
 * @file robot_def.h
 * @brief DMC02 四舵轮底盘的 CAN 接线、舵向量程与 PID 参数。
 * 角度 rad，速度 rad/s，力矩 N·m。轮子朝车头为零，从车顶看逆时针为正。
 */
#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#include <stdint.h>

/* 正式底盘接线。轮位索引 0..3 依次为左前、右前、右后、左后。 */
#define CHASSIS_DRIVE_CAN       (&hcan1)    /* M3508 / C620 */
#define CHASSIS_STEER_CAN       (&hcan2)    /* DM4310 */
#define CHASSIS_METER_CAN       (&hcan3)    /* ICI 800 W 超电板 */

/* C620 编号 1..4，全部使用 0x200 组控，反馈 ID = 0x200 + 编号。 */
#define DRIVE_C620_FIRST_ID     1u
/* DM 调试助手内设置 ESC_ID = 0x01..0x04、MST_ID = 0x11..0x14。 */
#define STEER_DM_CAN_ID         0x01u
#define STEER_DM_MST_ID         0x11u
#define SUPERCAP_STATUS_ID      0x2C7u
#define SUPERCAP_MOTOR_POWER_ID 0x2C9u

/* C620 speed PI: error in rotor deg/s, dt in seconds, output in raw current counts. */
#define DRIVE_SPEED_KP             1.2f
#define DRIVE_SPEED_KI             0.2f
#define DRIVE_SPEED_DEADBAND       5.0f
#define DRIVE_INTEGRAL_LIMIT_RAW   3000.0f
#define DRIVE_CURRENT_LIMIT_RAW    8800
#define DRIVE_RX_TIMEOUT_MS        10u

/* 与电机寄存器 PMAX/VMAX/TMAX 一致（DM-J4310P-2EC：±12.5 / ±30 / ±10）。 */
#define STEER_P_MAX_RAD         12.5f
#define STEER_V_MAX_RAD_S       30.0f
#define STEER_T_MAX_NM          10.0f
#define STEER_KP_MAX            5.0f
#define STEER_KD_MAX            5.0f

/* 应用层最终力矩限幅（保护机械/电机；可小于 T_MAX）。 */
#define STEER_TORQUE_LIMIT_NM   8.0f

// /* 目标角度软限位：默认 ±π。如果机械只能 ±90°，改成 1.5707963f。 */
// #define STEER_TARGET_LIMIT_RAD  10.0f

/* ========================================================================== */
/*                              串级 PID 参数                                 */
/* ========================================================================== */
/* 外环：角度误差(rad) -> 目标速度(rad/s)。 */
#define STEER_ANGLE_PID_KP         85.0f
#define STEER_ANGLE_PID_KI         0.0f
#define STEER_ANGLE_PID_KD         0.1f
#define STEER_ANGLE_PID_MAX_OUT    8.0f   /* rad/s，和目标速度上限一致 */
#define STEER_ANGLE_PID_I_LIMIT    2.0f
#define STEER_ANGLE_PID_DEADBAND   0.005f  /* rad */

/* 内环：速度误差(rad/s) -> 力矩(Nm)。 */
#define STEER_SPEED_PID_KP         0.65f
#define STEER_SPEED_PID_KI         0.95f
#define STEER_SPEED_PID_KD         0.0f
#define STEER_SPEED_PID_MAX_OUT    4.0f    /* Nm */
#define STEER_SPEED_PID_I_LIMIT    3.0f
#define STEER_SPEED_PID_DEADBAND   0.02f   /* rad/s */


#endif /* ROBOT_DEF_H */
