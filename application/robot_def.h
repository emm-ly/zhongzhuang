/**
 * @file robot_def.h
 * @brief 单路舵向（DM-J4310，MIT 纯力矩）参数定义
 *
 * 当前只做一路舵轮：
 *   DM4310 舵向，MIT 模式，p_des=v_des=Kp=Kd=0，只发 t_ff。
 *   遥控器解析、目标角、串级 PID 全部放在 chassis.c 里。
 *
 * 坐标/单位：
 *   - 角度 rad，速度 rad/s，力矩 Nm；
 *   - 轮系 0 角度 = 轮子朝车头正前方；
 *   - 正角度 = 逆时针（从车顶看）。
 */
#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#include <stdint.h>

/* ========================================================================== */
/*                             DM-J4310 舵向配置                              */
/* ========================================================================== */
/* 达妙调试助手里：CAN ID = ESC_ID（接收 ID），MST ID = 反馈 ID。
 * 当前只接一路，默认 1 号电机，反馈 0x11。 */
#define STEER_DM_CAN_ID         1
#define STEER_DM_MST_ID         0x11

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
