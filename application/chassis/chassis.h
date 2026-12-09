#ifndef CHASSIS_H
#define CHASSIS_H

#include <stdint.h>
#include "robot_def.h"

/**
 * @brief 初始化遥控器、四路驱动 PI、四路舵向 PID 和功率计。
 * @note 必须在 DMMotorControlInit() 之前调用。
 */
void ChassisInit(void);

/**
 * @brief 舵向控制任务，建议 500Hz 调用。
 * @note 读取遥控器，计算轮速与舵向力矩，提交同一拍的底盘命令。
 */
void ChassisTask(void);

#endif /* CHASSIS_H */
