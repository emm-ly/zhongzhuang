#include "bsp_init.h"
#include "robot.h"
#include "robot_def.h"
#include "robot_task.h"
#include "chassis.h"

/* 四舵轮底盘：四个 3508 驱动、四个 4310 舵向，CAN3 接功率遥测。
 * 上电前请确认 robot_def.h 里的 CAN ID / MST ID / 方向 / 零点 / PID。 */
#ifndef ROBOT_DEF_PARAM_WARNING
#define ROBOT_DEF_PARAM_WARNING
#pragma message("check robot_def.h: steer CAN ID / MST ID / direction / zero offset / PID")
#endif

/**
 * @brief 机器人初始化：BSP -> 舵向（含遥控器）-> FreeRTOS 任务。
 *
 * 调用顺序：
 *   1. BSPInit()      DWT + RTT；
 *   2. ChassisInit()  遥控器、驱动和舵向电机、功率管理；
 *   3. OSTaskInit()   创建任务，并在最后创建 DM 电机控制任务。
 *
 * @note 必须在 osKernelStart() 之前调用；内部关闭中断，不能使用 HAL_Delay。
 */
void RobotInit(void)
{
    /* 初始化期间关闭中断；需要延时时只能用 DWT_Delay，不能用 HAL_Delay。 */
    __disable_irq();

    BSPInit();     /* DWT + RTT */
    ChassisInit(); /* 遥控器、驱动 PI、舵向 PID、功率计 */

    OSTaskInit();  /* 创建 FreeRTOS 任务，并创建 DM 电机控制任务 */

    __enable_irq();
}

/**
 * @brief 机器人主任务，建议 500Hz 调用。
 * @note 直接执行舵向控制：读遥控器 -> 串级 PID -> MIT 纯力矩。
 */
void RobotTask(void)
{
    ChassisTask();
}
