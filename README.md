# robot —— 单路舵轮：DM4310 + MIT 纯力矩

从 `D:\AAA_Robot\2026_zzu_sentry-main` 移植底层后，先实现**一路舵向**：

- 舵向电机：**DM-J4310**，CAN ID=1，MST ID=0x11；
- 控制模式：**MIT 纯力矩**；
- MIT 帧固定 `p_des=0, v_des=0, Kp=0, Kd=0`，只把 `t_ff` 发出去；
- 应用层串级 PID：**角度环 → 速度环 → 力矩**；
- 轮向 3508 还没有写，代码里也还没有初始化；
- 已用 `arm-none-eabi-gcc` 编译链接通过，**未上机**。

---

## 1. 代码结构

```text
application/
├── robot_def.h              # ★ 4310 ID / 方向 / 零点 / PID / 限幅
├── robot.c / robot.h        # RobotInit / RobotTask
├── robot_task.h             # FreeRTOS 任务（motor 1kHz / robot 500Hz / daemon 100Hz）
└── chassis/
    ├── chassis.c            # 遥控器解析 + 目标角 + 串级 PID + DMMotorSetTorque()
    └── chassis.h            # ChassisInit / ChassisTask / 调试变量
```

没有 `cmd` 模块，也没有发布/订阅；控制链路全部在 `chassis.c` 里。

底层仍保留：`bsp/`、`modules/`、`Core/`、`Drivers/`、`Middlewares/`、`USB_DEVICE/`。

---

## 2. 控制链

```text
遥控器右摇杆 / 回中
        │
        ▼
  目标角度 target_wheel(rad)
        │  Δ = wrap(target_wheel - current_wheel)
        ▼
  角度环 PID  (Kp=8, Kd=0.15)  ──► 目标速度 speed_ref(rad/s)
        │
        ▼
  速度环 PID  (Kp=1.2, Ki=0.05) ──► 力矩 torque(Nm)
        │
        ▼
  DMMotorSetTorque(motor, torque)
        │
        ▼
  DM4310 MIT 帧：p_des=v_des=Kp=Kd=0，t_ff=torque
```

- 角度/速度/力矩单位：rad、rad/s、Nm。
- 轮系角度 0 = 轮子朝车头正前方；正方向逆时针。
- 角度误差用 `WrapPi()` 折到 ±π；目标电机位置用
  `pos + STEER_DIR * Δ`，避免多圈/越界跳变。
- 力矩最终限幅 `±STEER_TORQUE_LIMIT_NM`（默认 8Nm）。
- 目标角度软限位 `±STEER_TARGET_LIMIT_RAD`（默认 ±π）。
- 纯力矩命令超时：上层超过 100ms 没再调用 `DMMotorSetTorque()`，驱动自动
  把 `t_ff` 置 0（`DM_TORQUE_CMD_TIMEOUT_MS`）。

---

## 3. DM4310 MIT 纯力矩帧

手册 MIT 帧：

```text
D[0] D[1] : p_des[15:0]
D[2] D[3] : v_des[11:0] | Kp[11:8]
D[4]      : Kp[7:0]
D[5] D[6] : Kd[11:0] | t_ff[11:8]
D[7]      : t_ff[7:0]
```

本工程固定 `p_des=0, v_des=0, Kp=0, Kd=0`，只填 `t_ff`。

以 `T_MAX=10Nm` 为例，`t_ff=1Nm` 时原始帧就是：

```text
7F FF 7F F0 00 00 08 CC
```

和达妙调试助手里的手动发送帧一致。驱动里用
`DMMotorSetTorque(motor, torque)` 设置力矩，`DMMotorTask` 负责按
`DM_MOTOR_TASK_DELAY_MS=2ms` 周期发送。

> 注意：MIT 的映射是线性的，**全 0 原始帧不是 0 力矩**（t_ff 全 0 对应 -10Nm）。
> 驱动在 `DMMotorStop()` 时发的是物理 0 力矩帧，不是 `memset(0)`。

---

## 4. 遥控器映射

| 操作 | 行为 |
| ---- | ---- |
| 左拨杆 上 | 急停：力矩 0，PID 复位 |
| 左拨杆 中/下 | 允许运行 |
| 右拨杆 上 | 目标角度强制回 0 |
| 右拨杆 中/下 | 右摇杆左右控制目标角度，默认满偏 ±90° |
| 遥控器离线 | 力矩 0 |

- 方向反了改 `STEER_RC_SIGN`（+1/-1）。
- 角度范围改 `STEER_CMD_MAX_RAD`。
- 遥控器仍是 UART5 / DBUS。

---

## 5. 首次上电/调试

1. **DM4310 ID**
   - 达妙助手里设 CAN ID=1、MST ID=0x11、1Mbps；
   - 代码启动时会读模式，不是 MIT 就切到 MIT 并存 flash。
2. **零点**
   - 推荐轮子摆正，在助手里“保存零点”，`STEER_ZERO_OFFSET_RAD` 保持 0；
   - 或者把摆正时的 `position` 填进 `STEER_ZERO_OFFSET_RAD`。
3. **方向**
   - 手动转轮子，看 `measure.position` 增大/减小；
   - 与轮系角度方向相反时，`STEER_DIR` 改成 `-1`。
4. **架空测试**
   - 上电先别装轮子/架空；
   - 左拨杆中/下，右摇杆慢慢给角度；
   - Ozone 看 `chassis_dbg_angle_rad / target / error / torque_cmd`。
5. **调 PID**
   - 先只给角度环 P，能回中不抖；
   - 再加角度环 D 抑制超调；
   - 速度环 P 从小到大，最后加一点 I 消静差；
   - 力矩限幅先 3~5Nm，确认机械/供电没问题再加大。

### 调试变量（Ozone Watch）

```c
chassis_dbg_angle_rad        // 当前轮系角度 rad
chassis_dbg_target_rad       // 目标轮系角度 rad
chassis_dbg_speed_ref_rad_s  // 角度环输出（目标速度）
chassis_dbg_torque_cmd_nm    // 下发 t_ff
chassis_dbg_error_rad        // 角度误差（±π）
chassis_dbg_online           // 反馈在线
chassis_dbg_enabled          // 闭环中
diag_tx_buf32[2]             // DM 最近一帧原始 8 字节
diag_can_id                  // DM 当前发送 ID
```

---

## 6. 主要调参入口（`application/robot_def.h`）

| 宏 | 默认 | 说明 |
| -- | ---- | ---- |
| `STEER_DM_CAN_ID` / `STEER_DM_MST_ID` | 1 / 0x11 | 达妙 CAN ID / 反馈 ID |
| `STEER_DIR` | +1 | 舵向安装方向 |
| `STEER_ZERO_OFFSET_RAD` | 0 | 轮子朝前时的电机读数 |
| `STEER_P_MAX_RAD` / `V_MAX` / `T_MAX` | 12.5 / 30 / 10 | 与电机 PMAX/VMAX/TMAX 一致 |
| `STEER_TORQUE_LIMIT_NM` | 8 | 最终力矩限幅 |
| `STEER_TARGET_LIMIT_RAD` | π | 目标角度软限位 |
| `STEER_CMD_MAX_RAD` | π/2 | 摇杆满偏目标角 |
| `STEER_RC_SIGN` | +1 | 摇杆方向 |
| `STEER_ANGLE_PID_*` | 8 / 0 / 0.15 | 角度环 |
| `STEER_SPEED_PID_*` | 1.2 / 0.05 / 0 | 速度环 |

> `STEER_ANGLE_PID_MAX_OUT` 同时是目标速度上限（默认 12rad/s），
> `STEER_SPEED_PID_MAX_OUT` 同时是力矩上限（默认 8Nm）。

---

## 7. 任务与频率

| 任务 | 频率 | 说明 |
| ---- | ---- | ---- |
| Motor Task | 1kHz | 给以后 3508 预留；当前没有注册 DJI 电机 |
| Robot Task | 500Hz | `ChassisTask()`：遥控器 + 串级 PID |
| Daemon Task | 100Hz | 掉线检测 + FDCAN bus-off 恢复 |
| DM Task | 500Hz | `DM_MOTOR_TASK_DELAY_MS=2ms`，发 MIT 帧 |

`DMMotorControlInit()` 在 `OSTaskInit()` 里、所有 `DMMotorInit()` 之后调用。

---

## 8. 编译

```bash
mingw32-make -j8
# 或
make -j8 GCC_PATH=/c/msys64/mingw64/bin
```

输出 `build/robot.elf / .hex / .bin`。

如果环境里 make 派生 shell 受限，可以直接：

```bash
python tools/verify_build.py --jobs 8
```

它读取 Makefile 的源文件/头文件列表，直接调用 `arm-none-eabi-gcc` 编译并链接。
本工程当前已经用这种方式编译链接通过。

烧录：

```bash
mingw32-make download_jlink     # JFlash，路径见 Makefile 的 JFLASH
```

---

## 9. 当前限制 / 下一步

- 只有**一路舵向**，还没有 3508 轮向、四轮运动学、小陀螺；
- 没有 IMU / 视觉 / 裁判系统；
- 纯力矩 MIT 没有使用电机内部的位置/速度环，全部依赖应用层串级 PID，
  所以 PID 和机械负载强相关，必须按实车调；
- 力矩限幅默认 8Nm，先小后大；
- `modules/referee`、`modules/master_machine` 仍保留源码但未加入 Makefile
  （引用了旧 application 的类型）；
- 其它模块（IMU、super_cap、power_meter 等）已编译但未 Init。

---

## 10. 参考

- 达妙 DM-J4310P-2EC 说明书：`docs/DM-J4310P-2EC减速电机说明书V1.1  定稿(2).pdf`
- 调试工具截图：`docs/4310_dm_tool.png`
- 更完整的 4310/3508 API、单位换算、舵轮公式：`docs/PORTING_NOTES.md`
- 旧工程：`D:\AAA_Robot\2026_zzu_sentry-main`（MIT License，见 `LICENSE`）
