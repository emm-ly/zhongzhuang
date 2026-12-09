# 底盘应用层

轮位顺序为 LF、RF、RB、LB。上电时注册 CAN1 上的四个 C620、CAN2 上的四个 DM4310 和 CAN3 上的超电板遥测。

| 入口 | 职责 |
| --- | --- |
| `RobotInit` | 初始化 BSP、遥控器、电机、功率表和 FreeRTOS 任务 |
| `ChassisTask` | 根据遥控输入和舵轮实际角度计算四路轮速与舵向力矩，写入同一条底盘命令 |
| `ChassisPowerPrepare` | 电机任务每拍锁存命令、设置驱动 PI 给定和使能状态 |
| `DJIMotorControl` | 按各自的新反馈更新四个速度 PI，调用功率限制后发送 CAN1 组控帧 |
| `apply_power` | 计算四驱支路功率，约束电流，并向各舵向任务提交受保护的力矩 |
| `DMMotorTask` | 各自向 CAN2 发送 MIT 纯力矩帧 |

接线表、共享模型参数、Ozone 变量和构建命令见项目首页。[正式底盘模板](../README.md)
