#ifndef ROBOT_H
#define ROBOT_H

/**
 * @brief 机器人初始化。main() 在启动 FreeRTOS 调度器之前调用一次。
 */
void RobotInit(void);

/**
 * @brief 机器人主任务。由 FreeRTOS 任务以 500Hz 调用。
 */
void RobotTask(void);

#endif /* ROBOT_H */
