#ifndef CHASSIS_H
#define CHASSIS_H

#include <stdint.h>
#include "robot_def.h"

/**
 * @brief 初始化单路舵向：遥控器 + DM4310 MIT 纯力矩 + 角度/速度串级 PID。
 * @note 必须在 DMMotorControlInit() 之前调用。
 */
void ChassisInit(void);

/**
 * @brief 舵向控制任务，建议 500Hz 调用。
 * @note 内部直接读遥控器，完成目标角限幅、串级 PID、力矩限幅和 MIT 纯力矩下发。
 */
void ChassisTask(void);

#endif /* CHASSIS_H */
