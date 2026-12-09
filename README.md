# DMC02 四舵轮底盘功率控制

四台 M3508 各自运行单速度环 PI，共用一组功率模型参数和一个 C620 支路预算。四台 DM4310 独立供电，按各自的舵向角度环、速度环输出 MIT 力矩。ICI 800 W 超电板测量四个 C620 的合计功率。上电后由 UART5 遥控器给定底盘运动，左拨杆上档急停。

## 接线

轮序固定为 LF 左前、RF 右前、RB 右后、LB 左后。三路 FDCAN 外设均使用经典 CAN、11 位标准帧、1 Mbit/s。

| DMC02 接口 | RX / TX 引脚 | 设备与标准帧 ID |
| --- | --- | --- |
| CAN1 | PD0 / PD1 | 四个 C620 编号 1、2、3、4。主控发 `0x200`，四个有符号电流码依轮序排列，反馈 `0x201`～`0x204` |
| CAN2 | PB5 / PB6 | 四个 4310 的 ESC_ID 为 `0x01`～`0x04`，MST_ID 为 `0x11`～`0x14`。常规 MIT 力矩指令发到各自的 ESC_ID |
| CAN3 | PD12 / PD13 | ICI 超电板。主控接收 `0x2C7` 状态和 `0x2C9` 电机侧功率 |

超电板 CN3 接母线输入，CN1 接 C620 支路（2 脚 VBUS、1 脚 MOTOR_GND），支路回流经过 R55。CAN 通信座 CN6 的 1 脚是 CAN_L，2 脚是 CAN_H。保持 4310 独立供电。`0x2C9` 前四字节为小端无符号电压（mV），后四字节为小端有符号功率（0.01 W）。本模板使用接收遥测的方式，超电额外额度和裁判输入初始为零。[设备与 ID 配置](application/robot_def.h) · [CubeMX 工程](robot.ioc) · [功率帧解码](modules/power_meter/power_meter.c)

## 驱动 PI

四台 3508 使用独立的积分和历史状态。每台电机收到新的有效反馈时，用目标转子速度与反馈速度之差计算 PI。速度误差单位为度/秒，积分时间单位为秒，PI 直接输出 C620 电流码。当前参数为 **Kp = 1.2、Ki = 0.2、Kd = 0**。进入 5 度/秒死区后保留积分输出，积分限幅 ±3000，电流指令限幅 ±8800。C620 电流码 16384 对应 20 A。[PI 参数](application/robot_def.h) · [驱动注册](application/chassis/chassis.c) · [PI 实现](modules/algorithm/controller.c)

电机任务在 CAN1 打包前执行整车功率限制。内部抗饱和使用包含本拍积分增量的候选输出。下游功率限幅时，只回退使饱和进一步加重的本拍积分增量。两帧反馈之间保留原始 PI 请求，每次用最新功率预算重新限幅。失能或联锁触发时清除积分，恢复时从新反馈开始计算。[电机驱动](modules/motor/DJImotor/dji_motor.c) · [限幅与下发](application/chassis/chassis_power.c)

## 四驱支路统一模型

模型采用港科 RM2024-PowerModule 的形式，可对照原包中 `Mecanum_and_Omni/PowerController.cpp` 的 `estimatedPower`。这里统一使用转子侧单位。四台电机可以有不同的转速、电流和转向。

```text
τᵢ = Kt × Iᵢ
P  = K3 + Σ(τᵢ × ωᵢ) + K1 × Σ|ωᵢ| + K2 × Σ(τᵢ²)    i = LF、RF、RB、LB
```

**标定完成后，在一个文件里填一组系数即可。** 下表保留原正式工程的临时初值。K1、K2 和 K3 待四个 C620 接在同一支路后标定，单轮报告中的静耗只对应那次接线。[共享参数与功率预算](application/chassis/power_config.h)

| 配置项 | 模板初值 | 含义 |
| --- | ---: | --- |
| `SHARED_POWER_KT` | 0.01562 | 固定转子力矩常数，N·m/A |
| `SHARED_POWER_K1` | 0.005 | 绝对转速损耗，W/(rad/s) |
| `SHARED_POWER_K2` | 800 | 力矩平方损耗，W/(N·m)²，支持填 0 |
| `SHARED_POWER_IDLE_W` | 5 | K3，整条支路的静态截距，求和时只计一次 |
| `SHARED_POWER_METER_ZERO_W` | 0 | 独立测得的功率板零偏，W，与拟合时的零偏设置一致 |

若拟合表达式的铜损项为 `R × ΣIᵢ²`，则这里填 `K2 = R / Kt²`。四个减速比配置用于从轮速换算驱动转子给定，当前均为 20.3175。使用已经按转子侧拟合的参数时，模型无需再乘减速比。

### 限功率与保护

1. 本地默认上限为 45 W，预留 4 W 余量。每个新的有效功率帧可通过功率反馈 PI 进一步收紧可用预算。将来可通过 `ChassisPowerSetSources()` 接入裁判功率、缓冲能量和超电可用额度。
2. 使用每轮实际转子速度和请求电流计算四驱总需求。预计超预算时，求一个公共电流比例 `s ∈ [0,1]`，四个驱动电流同比例缩小，保留方向和力矩比例。机械项随 `s` 变化，铜损随 `s²` 变化，K2 为零时使用线性解。在线预测保留有符号机械功率。限幅求解仅给正机械功率分配预算，制动回馈与负的测量截距均不增加可用额度。[功率模型与求解](application/chassis/power_model.c)
3. 正常限功率时，4310 继续执行舵向闭环。急停、遥控失联、任一驱动或舵向离线、CAN 总线故障、底盘命令超过 15 ms、功率或状态帧超过 120 ms、ADC 状态异常，都会使整车驱动电流与舵向力矩归零。3508 单路反馈超时为 10 ms。实测功率达到上限的 125% 触发卸载，降至 90% 或以下且联锁条件满足后才恢复。[运行时联锁](application/chassis/chassis_power.c)

## 编译、烧录和调试

在 VS Code 打开工程根目录，将 Arm GCC、MinGW Make 和 SEGGER 的 `JLink.exe` 加入 PATH。在终端执行以下命令。第一行编译，第二行通过 SWD 烧录并复位 STM32H723VG。

```powershell
mingw32-make -j24
mingw32-make download_jlink
```

CubeMX 生成 `Makefile`，项目的 `GNUmakefile` 补充应用层编译和 J-Link 目标。调试符号在 `build/robot.elf`，固件在 `build/robot.hex`。在 Ozone 或 GDB 展开 `chassis_power_status` 即可查看同一拍的结果。

| 变量 | 含义 |
| --- | --- |
| `rotor_rpm[4]`、`feedback_raw[4]` | 各 C620 返回的原始转子 rpm 和电流码 |
| `requested_raw[4]`、`applied_raw[4]`、`scale` | 限制前与实际打包的电流码，以及四驱公共比例 |
| `meter_raw_w`、`measured_w`、`meter_age_ms` | 超电板原始功率、扣零偏后的实测功率和帧龄；首次功率帧到达前的帧龄为 −1（电机任务运行后） |
| `requested_model_w`、`applied_model_w`、`feedback_model_w` | 分别用请求电流、实际下发整数电流码、实测电流计算的支路功率 |
| `limit_w`、`model_budget_w`、`meter_valid`、`motors_online`、`ready`、`tripped` | 总预算、余量和反馈修正后的预算、遥测与八台电机状态、联锁就绪和超功率卸载标志 |
