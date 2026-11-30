# application

当前只做**一路舵向**：DM-J4310 + MIT 纯力矩 + 串级 PID。

所有控制都在 `chassis.c` 里，**没有 cmd 模块，也没有发布/订阅**：

```text
遥控器 -> 目标角度 -> 角度环 -> 目标速度 -> 速度环 -> t_ff -> DMMotorSetTorque()
```

```text
application/
├── robot_def.h              # 4310 ID / 方向 / 零点 / PID / 限幅
├── robot.c / robot.h        # RobotInit / RobotTask
├── robot_task.h             # FreeRTOS 任务
└── chassis/
    ├── chassis.c            # 遥控器解析 + 目标角 + 串级 PID + 力矩下发
    └── chassis.h            # ChassisInit / ChassisTask / 调试变量
```

## 入口

`main.c` 已经接好：

```c
RobotInit();       // 启动调度器之前
MX_FREERTOS_Init();
osKernelStart();
```

`RobotTask()` 由 `robot_task.h` 里的 500Hz 任务调用：

```c
void RobotTask(void)
{
    ChassisTask();   // 读遥控器 -> 串级 PID -> DMMotorSetTorque()
}
```

## 加下一路 / 3508

1. 在 `chassis.c` 里再初始化一台 4310（换 CAN ID / MST ID / 方向 / 零点），
   或者按数组扩展；
2. 3508 用 `DJIMotorInit()`，轮速换算公式见 `../docs/PORTING_NOTES.md`；
3. 把新的 `.c` 文件加进 `Makefile` 的 `C_SOURCES`；
4. 把头文件目录加进 `C_INCLUDES`（`-Iapplication/xxx`）。

## 调参

全部在 `../application/robot_def.h`：

- `STEER_*`：4310 舵向参数、限幅、PID；
- 调试变量：`chassis_dbg_*`（Ozone Watch）。

更完整的 API / 单位 / 舵轮公式见：

```text
../docs/PORTING_NOTES.md
```
