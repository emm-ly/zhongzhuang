# 移植笔记：4310 舵向 + 3508 轮向

本文保留早期移植时的接口、接线和参考公式。正式版的接线、轮序、运行模式与参数见项目首页。[正式底盘模板](../README.md)

---

## 1. 电机 ID / CAN 方案（之前确认的方案）

全部挂 **FDCAN1，1Mbps**：

| 功能 | 电机 | 接收 ID（ESC/控制） | 反馈 ID（MST） | 控制帧 |
| ---- | ---- | ------------------- | -------------- | ------ |
| 舵向 LF | DM-J4310 | 1 | 0x11 | POSVEL `0x101` |
| 舵向 RF | DM-J4310 | 2 | 0x12 | POSVEL `0x102` |
| 舵向 LB | DM-J4310 | 3 | 0x13 | POSVEL `0x103` |
| 舵向 RB | DM-J4310 | 4 | 0x14 | POSVEL `0x104` |
| 轮向 LF | M3508 + C620 | 1 | 0x201 | 电流帧 `0x200` |
| 轮向 RF | M3508 + C620 | 2 | 0x202 | 电流帧 `0x200` |
| 轮向 LB | M3508 + C620 | 3 | 0x203 | 电流帧 `0x200` |
| 轮向 RB | M3508 + C620 | 4 | 0x204 | 电流帧 `0x200` |

- 达妙助手里 **CAN ID = ESC_ID（接收 ID）**，**MST ID = 反馈 ID**。
- DM 与 DJI 的 ID 不冲突：DM 反馈 0x11~0x14，3508 反馈 0x201~0x204。
- 所有 DM 寄存器读写都用广播 ID `0x7FF`，驱动已经封装好。

### CAN 负载建议

当前只接 **1 台 4310**：MIT 控制 500Hz + 反馈 500Hz ≈ 1000 帧/秒，1Mbps 很轻松。

下面是以后 **4 个 4310 + 4 个 3508 同挂 FDCAN1** 的规划：

| 帧 | 频率 | 帧/秒 |
| -- | ---- | ----- |
| 3508 反馈（C620 固定 1kHz） | 4 × 1kHz | 4000 |
| 3508 控制 `0x200` | 500Hz | 500 |
| 4310 控制（MIT/POSVEL） | 4 × 200Hz | 800 |
| 4310 反馈 | 4 × 200Hz | 800 |
| **合计** | | **约 6100 帧/秒** |

1Mbps 经典 CAN 8 字节帧理论上限约 8000~9000 帧/秒，4+4 时约 72%。
再加云台/发射时，建议把新增设备分到 FDCAN2，或降低 DM 任务频率。

---

## 2. DM-J4310（舵向）

### 2.1 驱动支持 MIT 纯力矩 / POSVEL

`modules/motor/DMmotor` 支持：

- `DM_NATIVE_MODE_MIT`（1）：MIT 模式；
  - `DMMotorSetTorque()`：**纯力矩**，p_des=v_des=Kp=Kd=0，只发 t_ff；
  - `DMMotorSetRef()`：旧的 MIT 速度模式，v_des=pid_ref，Kd=2；
- `DM_NATIVE_MODE_POSVEL`（2）：位置速度模式，`DMMotorSetRef()` 是**目标位置 rad**；
- `DM_NATIVE_MODE_VEL`（3）：速度模式；
- `DM_NATIVE_MODE_POSCUR`（4）：力位混控。

本工程当前使用 **MIT 纯力矩**：

```c
steer->native_mode = DM_NATIVE_MODE_MIT;
DMMotorSetTorque(steer, t_ff);   // 只发 t_ff，p/v/Kp/Kd 都是 0
```

MIT 纯力矩帧（手册）：

```text
p_des=0, v_des=0, Kp=0, Kd=0
D[0..1] = 0x7FFF
D[2..3] = 0x7FF0
D[4] = 0x00, D[5] = 0x00
D[6..7] = t_ff 的 12 位映射
```

`t_ff=1Nm`（T_MAX=10Nm）时为 `7F FF 7F F0 00 00 08 CC`，与达妙助手一致。

启动时，`DMMotorTask` 会先读回 `CTRL_MODE`（寄存器 0x0A），不是目标模式就
失能 → 写模式 → 存 flash → 读回确认 → 使能。所以即使电机上次被设成 POSVEL，
本次也会可靠回到 MIT。之后每 `DM_MOTOR_TASK_DELAY_MS`（默认 **2ms**，单路）
发一帧。

> 4 个 4310 + 4 个 3508 同挂 FDCAN1 时，建议把 `DM_MOTOR_TASK_DELAY_MS`
> 改成 5ms（200Hz），降低总线负载。

### 2.2 初始化示例

```c
#include "dmmotor.h"

Motor_Init_Config_s cfg = {0};
cfg.can_init_config.can_handle = &hcan1;
cfg.can_init_config.tx_id      = 1;     // 达妙 CAN ID / ESC_ID
cfg.can_init_config.rx_id      = 0x11;  // 达妙 MST ID

DMMotorInstance *steer = DMMotorInit(&cfg);
steer->native_mode       = DM_NATIVE_MODE_MIT;
steer->p_max             = 12.5f;  // 与电机 PMAX 一致
steer->v_max             = 30.0f;  // 与电机 VMAX 一致
steer->t_max             = 10.0f;  // 与电机 TMAX 一致
DMMotorSetTorque(steer, 0.0f);     // 上电先 0 力矩
```

所有 `DMMotorInit()` 完成后，**必须调用一次**：

```c
DMMotorControlInit();
```

它会为 `dm_motor_instance[]` 里的每台电机创建一个控制任务（最多 4 台，
`DM_MOTOR_CNT = 4`）。建议放在创建其他 FreeRTOS 任务的同一个初始化函数里，
调度器启动前调用。

### 2.3 使用

```c
// MIT 纯力矩（本工程当前使用）：t_ff 单位 Nm
DMMotorSetTorque(steer, torque_nm);

// MIT 速度模式（旧逻辑）：rad/s
// DMMotorSetRef(steer, speed_rad_s);

// POSVEL：目标位置 rad
// DMMotorSetRef(steer, target_rad);

DMMotorEnable(steer);
DMMotorStop(steer);
DMMotorSwitchMode(steer, DM_NATIVE_MODE_MIT); // 运行中切模式，会写 flash
```

- `DMMotorSetTorque()` 写 `torque_ref` 并切到 `DM_CONTROL_TORQUE`；
  `DMMotorSetRef()` 写 `pid_ref` 并切回 `DM_CONTROL_REF`。
- 实际 CAN 帧都由 `DMMotorTask` 周期发送。
- MIT 纯力矩：`p_des=v_des=Kp=Kd=0`，只发 `t_ff`。
- **注意**：MIT 是全 0 原始帧对应 `-T_MAX` 力矩，所以 `DMMotorStop()` 现在
  发的是物理 0 力矩帧（p/v/Kp/Kd/t 都映射到 0），不是 `memset(0)`。
- `DMMotorSetTorque()` 带 `DM_TORQUE_CMD_TIMEOUT_MS`（默认 100ms）超时：
  上层超过 100ms 没再调用，驱动自动把 `t_ff` 置 0，防止任务卡死一直出力。
- POSVEL 下 `DMMotorStop()` 会保持当前位置（速度 0），不会回零。
- POSVEL 目标位置要按“当前电机读数 + 角度增量”计算，保证走最短路径：

```c
float delta = wrap_pi(target_wheel_angle - current_wheel_angle);
DMMotorSetRef(steer, steer->measure.position + dir * delta);
```

其中 `dir = +1/-1` 是舵向电机安装方向。

### 2.4 零点和方向

- 推荐：轮子摆正，用达妙调试助手对每台 4310 点“保存零点”，
  这样代码里 `position = 0` 就是“轮子朝前”。
- 也可以不保存零点，记录轮子朝前时的 `measure.position`，作为偏置。
- 方向：手动转轮子，观察 `measure.position` 增大还是减小；
  与轮系角度方向相反时，把所有角度/增量取反（`dir = -1`）。

---

## 3. M3508（轮向）

### 3.1 初始化示例

```c
#include "dji_motor.h"

Motor_Init_Config_s cfg = {
    .can_init_config = {
        .can_handle = &hcan1,
        .tx_id      = 1,          // C620 电调 ID，1~4
    },
    .controller_param_init_config = {
        .speed_PID = {
            .Kp = 12.0f,
            .Ki = 0.0f,
            .Kd = 0.0f,
            .IntegralLimit = 3000.0f,
            .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit |
                       PID_Derivative_On_Measurement,
            .MaxOut = 16000.0f,
            .MaxOut_ = -16000.0f,
        },
        .current_PID = {
            .Kp = 0.5f,
            .Ki = 0.0f,
            .Kd = 0.0f,
            .IntegralLimit = 3000.0f,
            .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit |
                       PID_Derivative_On_Measurement,
            .MaxOut = 4000.0f,
            .MaxOut_ = -4000.0f,
        },
    },
    .controller_setting_init_config = {
        .angle_feedback_source = MOTOR_FEED,
        .speed_feedback_source = MOTOR_FEED,
        .outer_loop_type       = SPEED_LOOP,
        .close_loop_type       = SPEED_LOOP | CURRENT_LOOP,
        .motor_reverse_flag    = MOTOR_DIRECTION_NORMAL,
        .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
    },
    .motor_type = M3508,
};

DJIMotorInstance *drive = DJIMotorInit(&cfg);
```

`DJIMotorInit()` 会自动设置反馈 ID（`0x200 + ID`）、加入 0x200 发送组、
注册 daemon、并使能电机。

### 3.2 单位换算

C620 反馈的 `measure.speed_aps` 是**转子角速度 deg/s**，不是轮速：

```text
wheel_mps  ->  rotor_deg_s:
    rotor_deg_s = wheel_mps * REDUCTION * 360 / (2π * R)

REDUCTION = 19.0   （M3508 减速比）
R         = 0.06   （轮子半径，米，按实车改）
```

即：

```c
#define WHEEL_MPS_TO_ROTOR_DEG_S (19.0f * 360.0f / (2.0f * PI * 0.06f))
DJIMotorSetRef(drive, wheel_mps * dir * WHEEL_MPS_TO_ROTOR_DEG_S);
```

`dir = +1/-1` 是轮向电机安装方向。停车时 `DJIMotorStop(drive)` 会把该路
电流指令置 0。

### 3.3 控制任务

`DJIMotorControl()` 负责速度环 + 电流环并发送 0x200。需要周期调用：

```c
void MotorControlTask(void);   // modules/motor/motor_task.h
```

建议 500Hz~1kHz。8 个电机同挂 FDCAN1 时，500Hz 更稳妥。

---

## 4. 舵轮运动学参考

坐标系：**x 向前，y 向左，wz 逆时针为正**。

轮组中心坐标 `(x_i, y_i)`，LF/RF/LB/RB：

```text
x = { +B/2, +B/2, -B/2, -B/2 }   B = 轴距
y = { +T/2, -T/2, +T/2, -T/2 }   T = 轮距
```

### 4.1 逆运动学

```text
vx_i = vx - wz * y_i
vy_i = vy + wz * x_i

speed_i = sqrt(vx_i² + vy_i²)
angle_i = atan2(vy_i, vx_i)
```

### 4.2 舵向掉头优化（带回差）

```text
err = wrap_pi(angle_i - current_i)

if (!reversed && |err| > (90° + hyst)) reversed = true;
if ( reversed && |wrap_pi(angle_i + π - current_i)| > (90° + hyst))
    reversed = false;

if (reversed) {
    angle_i = wrap_pi(angle_i + π);
    speed_i = -speed_i;
}
```

- `hyst` 取 5°~10°，防止在 90° 附近抖动。
- 轮速为负表示“舵向不动、轮子反转”，是正常现象。
- 目标轮速很小时（例如 < 0.02m/s）保持当前舵向、轮速 0，避免静止乱摆。

### 4.3 舵向到位判断

```text
每个轮子 |wrap_pi(target_i - current_i)| < 阈值
```

- 阈值 2° 左右：用于状态显示/允许驱动。
- 阈值 15° 左右：转向还没到位时先不给轮速，防止斜着蹭地。
- 注意：轮子掉头 180° 时，舵向误差会先很大，等它转到位再驱动。

### 4.4 反算底盘速度（可选）

```text
vx_est = avg(speed_i * cos(angle_i))
vy_est = avg(speed_i * sin(angle_i))

wz_est = Σ[x_i*(vy_i - vy_est) - y_i*(vx_i - vx_est)]
       / Σ(x_i² + y_i²)
```

---

## 5. 其它可复用模块

### 5.1 遥控器（DT7 / DBUS，UART5）

```c
#include "remote_control.h"
RC_ctrl_t *rc = RemoteControlInit(&huart5);
// rc[TEMP].rc.rocker_l_ / rocker_l1 / rocker_r_ / rocker_r1
// rc[TEMP].rc.switch_left / switch_right
// RemoteControlIsOnline()
```

### 5.2 发布-订阅

> 当前单路舵向工程**没有使用**发布/订阅，遥控器解析和控制在 `chassis.c` 里
> 直接完成。下面只是以后多应用解耦时的参考。

```c
#include "message_center.h"

Publisher_t *pub = PubRegister("chassis_cmd", sizeof(MyCmd_t));
Subscriber_t *sub = SubRegister("chassis_cmd", sizeof(MyCmd_t));

PubPushMessage(pub, &cmd);
SubGetMessage(sub, &cmd);
```

### 5.3 daemon（掉线检测）

电机模块在收到反馈时会自动 `DaemonReload()`；`DaemonTask()` 需要 100Hz 调用。
用 `DaemonIsOnline(motor->daemon)` 判断电机是否在线。

### 5.4 其它

- `bsp/bsp_init.h`：`BSPInit()`（DWT + RTT）
- `bsp/can/bsp_can.h`：`CANRegister()` / `CANTransmit()`
- `modules/imu` + `BMI088`：IMU 姿态，需要自己 `INS_Init()` 并创建 1kHz 任务
- `modules/super_cap` / `power_meter` / `referee`：功率/裁判系统，按需初始化
- `modules/oled` / `bluetooth` / `can_comm`：按需

> `modules/referee` 和 `modules/master_machine` 引用了旧 application 的
> `gimbal_mode_e`、`shoot_mode_e`、`Chassis_Power_Data_s` 等类型，当前**没有**
> 加进 Makefile。要使用时先补类型，再把源文件加回 `C_SOURCES`。

---

## 6. 移植时改过的底层文件

| 文件 | 改动 |
| ---- | ---- |
| `modules/motor/DMmotor/dmmotor.h` | `posvel_vel_limit` 字段；`DMMotorSetTorque()` 纯力矩接口；`DM_MOTOR_TASK_DELAY_MS` 默认 2ms；POSVEL 默认速度上限 |
| `modules/motor/DMmotor/dmmotor.c` | 新增 MIT 纯力矩（p/v/Kp/Kd=0，只发 t_ff）；`DMMotorStop()` 改发物理 0 力矩帧；上电总是读回/切换到目标模式（MIT 也能从 POSVEL 切回）；POSVEL 停止保持；按模式限幅；寄存器响应不再当反馈；首帧反馈前不发位置帧；越界保护 |
| `modules/motor/DJImotor/dji_motor.c` | 停车 `memset` 越界修复（16u → 2u） |
| `bsp/can/bsp_can.c` | 过滤器数量判断 `>` → `>=` |

这些改动不依赖具体应用，保留即可。

---

## 7. 上电前检查

1. 4 台 4310：CAN ID 1~4，MST ID 0x11~0x14，1Mbps；
   （当前工程只接了 1 台：ID=1，MST=0x11）
2. 4 个 C620：ID 1~4，1Mbps；
3. 4310 零点/方向；
4. 3508 安装方向；
5. 舵轮机械零位（轮子朝前）；
6. 遥控器 UART5、DBUS；
7. 架空轮子，先小电流/小速度验证方向，再落地。
