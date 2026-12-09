/* 注意：本文件只应被 robot.c 包含，任务创建集中在这里。 */
#pragma once

#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

#include "robot.h"
#include "motor_task.h"
#include "chassis_power.h"
#include "daemon.h"
#include "dmmotor.h"
#include "bsp_log.h"
#include "bsp_can.h"
#include "bsp_dwt.h"

osThreadId motorTaskHandle;
osThreadId robotTaskHandle;
osThreadId daemonTaskHandle;

void StartMOTORTASK(void const *argument);
void StartROBOTTASK(void const *argument);
void StartDAEMONTASK(void const *argument);

/**
 * @brief 创建 FreeRTOS 任务，并创建 DM 电机控制任务。
 *
 * 四个驱动轮和四个舵向共用底盘命令：
 *   - Motor Task 1kHz：3508 速度 PI、支路限功率、CAN1 组控
 *   - Robot Task 500Hz：遥控器解析 + 舵向串级 PID（全部在 chassis.c）
 *   - Daemon Task 100Hz：掉线检测 + FDCAN bus-off 恢复
 *   - DM Task 500Hz：DM_MOTOR_TASK_DELAY_MS = 2ms，发送 MIT 帧
 */
void OSTaskInit(void)
{
    osThreadDef(motortask, StartMOTORTASK, osPriorityAboveNormal, 0, 512);
    motorTaskHandle = osThreadCreate(osThread(motortask), NULL);

    osThreadDef(robottask, StartROBOTTASK, osPriorityNormal, 0, 1024);
    robotTaskHandle = osThreadCreate(osThread(robottask), NULL);

    osThreadDef(daemontask, StartDAEMONTASK, osPriorityNormal, 0, 256);
    daemonTaskHandle = osThreadCreate(osThread(daemontask), NULL);

    /* 必须在所有 DMMotorInit() 之后调用。 */
    DMMotorControlInit();
}

/**
 * @brief 电机控制任务，1kHz。
 * @param argument 未使用
 * @note 锁存同一拍的四轮给定，在 CAN 打包前统一计算功率。
 */
__attribute__((noreturn)) void StartMOTORTASK(void const *argument)
{
    (void)argument;
    LOGINFO("[rtos] motor task start (1kHz)");
    for (;;)
    {
        float start = DWT_GetTimeline_ms();
        ChassisPowerPrepare();
        MotorControlTask();
        float dt = DWT_GetTimeline_ms() - start;
        if (dt > 2.0f)
            LOGWARNING("[rtos] motor task delay %d ms", (int)dt);
        osDelay(1);
    }
}

/**
 * @brief 机器人主任务，500Hz。
 * @param argument 未使用
 * @note 每拍调用 RobotTask()：读遥控器 + 舵向串级 PID + 力矩下发。
 */
__attribute__((noreturn)) void StartROBOTTASK(void const *argument)
{
    (void)argument;
    LOGINFO("[rtos] robot task start (500Hz)");
    for (;;)
    {
        float start = DWT_GetTimeline_ms();
        RobotTask();
        float dt = DWT_GetTimeline_ms() - start;
        if (dt > 3.0f)
            LOGWARNING("[rtos] robot task delay %d ms", (int)dt);
        osDelay(2);
    }
}

/**
 * @brief 守护任务，100Hz。
 * @param argument 未使用
 * @note 每拍调用 DaemonTask() 做模块掉线检测，并调用
 *       CANBusOffRecovery() 处理 FDCAN bus-off 自动恢复。
 */
__attribute__((noreturn)) void StartDAEMONTASK(void const *argument)
{
    (void)argument;
    LOGINFO("[rtos] daemon task start (100Hz)");
    for (;;)
    {
        DaemonTask();
        CANBusOffRecovery();
        osDelay(10);
    }
}
