# CAR 舵轮解算说明与 45° 公式对比

> 参考代码：
> `D:\keil\CAR\chassis2\chassis_control\chassis_control\application\chassis.c`
>
> 图片公式：
> `V1 = sqrt((Vy1 - Vw1 cos45)^2 + (Vx1 - Vw1 sin45)^2)` 等四组。

---

## 0. 先给结论

CAR 的代码用的是**通用四舵轮逆运动学**：

```text
每个轮子的速度 = 底盘平动速度 + 偏航角速度 × 轮位
```

然后对每个轮子求：

```text
舵向角 = atan2(Vy_i, Vx_i)
轮速   = sqrt(Vx_i^2 + Vy_i^2)
```

图片里的公式是它的**45° 特例**：

- 假设四个轮子都在 45° 对角线上；
- 假设四个轮子到旋转中心的距离相同；
- 用 `Vw_i = ω × R_i` 表示偏航产生的轮心线速度；
- 用 `±Vw_i sin45°`、`±Vw_i cos45°` 表示这个线速度在 x/y 上的分量。

所以：

- **正方形底盘、轮子在四个角、旋转中心在几何中心**：两者等价；
- **长方形底盘（比如 350×300）**：45° 公式是近似，CAR 的 `wheel_pos_x/y` 结构更通用；
- CAR 还多了 180° 换向、零速处理、驱动斜坡、舵向串级 PID 等工程逻辑。

---

## 1. CAR 代码的整体结构

CAR 把底盘控制拆成两部分：

### 1.1 驱动任务 `chassis_task()`

负责 4 个 M3508：

```c
chassis_move_set(&rc_snapshot);   // 目标轮速 + 加速斜坡
pid_calculate(&chassis_pid);      // 3508 速度环
CAN_cmd_motor_group(0x200, ...);  // 发电流
```

### 1.2 舵向任务 `GM_chassis_task()`

负责 4 个 GM6020：

```c
remote_ch01_to_vector(...);       // 摇杆 -> 平动方向/速度
chassis_kinematics_normal(...);   // 舵轮逆解 -> 每轮目标角/速度
180° 换向优化
舵向角度环 -> 速度环 -> 电压
CAN_cmd_motor_group(0x1FF, ...);
```

核心解算在 `chassis_kinematics_normal()`。

---

## 2. CAR 的舵轮逆解

### 2.1 轮位定义

```c
/* 顺序：LF, RF, LB, RB
 * x 向前，y 向左
 */
static const float wheel_pos_x[4] = {+1.0f, +1.0f, -1.0f, -1.0f};
static const float wheel_pos_y[4] = {+1.0f, -1.0f, +1.0f, -1.0f};
```

对应：

| 序号 | 轮子 | x | y |
|---|---|---|---|
| 0 | LF 左前 | +1 | +1 |
| 1 | RF 右前 | +1 | -1 |
| 2 | LB 左后 | -1 | +1 |
| 3 | RB 右后 | -1 | -1 |

注意：CAR 的顺序是 **LF/RF/LB/RB**，不是 LF/RF/RB/LB。移植时不要照抄下标。

### 2.2 输入速度

```c
float dir_rad = dir_deg * DEG2RAD;
float vx = speed_ratio * cosf(dir_rad);
float vy = speed_ratio * sinf(dir_rad);
float wzn = wz * WZ_TO_WHEEL_SCALE;
```

这里 `vx, vy` 是归一化平动速度，`speed_ratio` 是 0~1；`wzn` 是归一化偏航角速度。

`WZ_TO_WHEEL_SCALE = 0.5f` 是一个调参系数，把 `wz` 映射到和 `vx/vy` 同一量纲。

### 2.3 每个轮子的速度矢量

```c
wx = vx - wzn * wheel_pos_y[i];
wy = vy + wzn * wheel_pos_x[i];
```

这是：

```text
Vx_i = Vx - ω * y_i
Vy_i = Vy + ω * x_i
```

也就是：

```text
v_i = v_center + ω × r_i
```

其中 `ω × r` 在二维上是：

```text
(-ω * y_i, +ω * x_i)
```

### 2.4 舵向角和轮速

```c
steer_target_deg[i] = atan2f(wy, wx) * RAD2DEG;

mag = sqrtf(wx * wx + wy * wy);
drive_target_mag[i] = (mag > 1.0f) ? 1.0f : mag;
```

- `atan2f(wy, wx)`：从 +x 轴逆时针到速度矢量的角度；
- `sqrt`：轮心线速度幅值；
- 限幅到 1：归一化轮速不超过最大轮速。

### 2.5 数值例子

#### 前进

```text
vx = 1, vy = 0, wz = 0
```

四个轮子：

```text
wx = 1, wy = 0  -> 角度 0°，速度 1
```

四个舵轮都朝 0°。

#### 右移

假设 y 向左为正，右移就是 `vy = -1`：

```text
四个轮子 wx = 0, wy = -1 -> 角度 -90°
```

四个舵轮都朝 -90°。

#### 原地逆时针

```text
vx = 0, vy = 0, wzn = 1
```

CAR 顺序：

| 轮子 | wx | wy | 角度 |
|---|---|---|---|
| LF | -1 | +1 | 135° |
| RF | +1 | +1 | 45° |
| LB | -1 | -1 | -135° |
| RB | +1 | -1 | -45° |

这四个方向就是四个轮子绕中心逆时针旋转时的切线方向。

---

## 3. CAR 的 180° 换向

舵轮可以“正着走”，也可以“反着走 180°”。CAR 用：

```c
direct_error_deg = wrap_angle_180(
    steer_target_deg[i] - steer_angle_deg[i]
);

if (drive_direction_cmd[i] == 1) {
    if (fabsf(direct_error_deg) > 95.0f)
        drive_direction_cmd[i] = -1;
} else {
    if (fabsf(direct_error_deg) < 85.0f)
        drive_direction_cmd[i] = 1;
}
```

- 误差超过 95°：翻成反向；
- 误差回到 85° 以内：翻回正向；
- 95/85 是滞环，防止在 90° 附近来回抖。

翻转后：

```c
angle_error_deg = direct_error_deg;

if (drive_direction_cmd[i] == -1) {
    if (angle_error_deg > 0.0f)
        angle_error_deg -= 180.0f;
    else
        angle_error_deg += 180.0f;
}

optimized_steer_target_deg[i] =
    wrap_angle_180(steer_angle_deg[i] + angle_error_deg);
```

驱动目标同时乘上 `drive_direction_cmd[i]`，所以：

```text
舵向转 180°  <->  轮速取反
```

两者必须同一拍生效。

---

## 4. 图片里的公式是什么

图片公式：

```text
V1 = sqrt((Vy1 - Vw1 cos45)^2 + (Vx1 - Vw1 sin45)^2)
V2 = sqrt((Vy2 - Vw2 cos45)^2 + (Vx2 + Vw2 sin45)^2)
V3 = sqrt((Vy3 + Vw3 cos45)^2 + (Vx3 + Vw3 sin45)^2)
V4 = sqrt((Vy4 + Vw4 cos45)^2 + (Vx4 - Vw4 sin45)^2)

θ1 = atan((Vy1 - Vw1 cos45) / (Vx1 - Vw1 sin45))
θ2 = atan((Vy2 - Vw2 cos45) / (Vx2 + Vw2 sin45))
θ3 = atan((Vy3 + Vw3 cos45) / (Vx3 + Vw3 sin45))
θ4 = atan((Vy4 + Vw4 cos45) / (Vx4 - Vw4 sin45))
```

### 4.1 符号含义

- `Vx_i, Vy_i`：第 i 个轮子处的**平动速度分量**；
- `Vw_i`：第 i 个轮子处由偏航产生的**线速度**：

  ```text
  Vw_i = ω * R_i
  ```

  `R_i` 是轮子到旋转中心的距离；
- `Vw_i sin45`、`Vw_i cos45`：这个偏航线速度在 x/y 方向的分量。

### 4.2 四个轮子的符号表

图片等价于：

| 轮子 | x 方向修正 | y 方向修正 |
|---|---|---|
| 1 | `-Vw1 sin45` | `-Vw1 cos45` |
| 2 | `+Vw2 sin45` | `-Vw2 cos45` |
| 3 | `+Vw3 sin45` | `+Vw3 cos45` |
| 4 | `-Vw4 sin45` | `+Vw4 cos45` |

也就是说：

```text
Vx_i' = Vx_i + sx_i * Vw_i * sin45
Vy_i' = Vy_i + sy_i * Vw_i * cos45
```

其中 `sx_i/sy_i` 就是上表的正负号。

然后：

```text
V_i = sqrt(Vx_i'^2 + Vy_i'^2)
θ_i = atan2(Vy_i', Vx_i')
```

### 4.3 它和 CAR 的关系

CAR 的公式：

```text
Vx_i = Vx - ω * y_i
Vy_i = Vy + ω * x_i
```

如果轮子在 45° 对角线上：

```text
x_i = R_i * cos45
y_i = R_i * sin45
```

并且：

```text
Vw_i = ω * R_i
```

那么：

```text
ω * y_i = Vw_i * sin45
ω * x_i = Vw_i * cos45
```

所以 CAR 的公式就退化成图片的 `±Vw sin45`、`±Vw cos45` 形式。

区别只是：

- 图片把 45° 固定死了；
- CAR 用 `wheel_pos_x/y` 表示轮位，可以表达不同轮位；
- 图片用 `Vw_i`，CAR 用 `wzn * wheel_pos`；
- 图片用 `tan^-1` 比值，CAR 用 `atan2`；
- 图片没有 180° 换向、零速处理，CAR 有。

---

## 5. 图片公式和 CAR 的逐项对比

| 项目 | CAR 代码 | 图片公式 |
|---|---|---|
| 几何假设 | 每个轮子独立 `(x_i, y_i)` | 固定 45°，四个角 |
| 偏航项 | `wzn * wheel_pos_y/x` | `Vw_i cos45 / sin45` |
| 轮位半径 | `wheel_pos` ±1，可不同 | 默认四个轮子同半径 |
| 角度计算 | `atan2f(wy, wx)` | `tan^-1(Vy/Vx)` |
| 象限处理 | `atan2` 自动处理 | `tan^-1` 需要自己判象限 |
| 零速保护 | 有（死区/保持/回零） | 无 |
| 180° 换向 | 有，95/85 滞环 | 无 |
| 驱动斜坡 | 有 | 无 |
| 舵向串级 PID | 有 | 无 |
| 非正方形底盘 | 可以，只要轮位/比例正确 | 有近似误差 |
| 参数数量 | 多（轮位、比例、PID） | 少（主要 Vw） |
| 计算量 | 每轮 `atan2 + hypot` | 每轮 `atan2 + hypot`，三角函数可预计算 |

---

## 6. 图片方法的优势

1. **简单直观**  
   只有 `Vw`、`sin45`、`cos45`，四个轮子公式对称，容易手算和调试。

2. **参数少**  
   不需要为每个轮子单独存 `x_i/y_i`，只需要知道四个角的符号。

3. **对正方形底盘是精确的**  
   轴距 = 轮距、轮子在四个角、旋转中心在几何中心时，45° 就是实际对角线角度。

4. **计算量小**  
   `sin45 = cos45 = 0.7071` 是常数，可以预计算；每轮只剩加法和 `atan2/hypot`。

5. **物理解释清楚**  
   平动速度 + 偏航切向速度，两个矢量相加，容易理解。

---

## 7. 图片方法的局限

1. **只适合 45° 布局**  
   你的目标底盘是 350×300，实际角点角度：

   ```text
   atan2(175, 150) ≈ 49.4°
   ```

   不是 45°。纯平移时没影响，因为 `Vw=0`；但原地转或平移+自转时，角度会有约 4.4° 误差。

2. **四个轮子默认同半径**  
   图片公式里 `Vw_i` 可以每个轮子不同，但 `sin45/cos45` 固定；如果旋转中心不在几何中心，四个轮子的实际方位角不再是 45°。

3. **`tan^-1` 不如 `atan2`**  
   图片写的是比值，实际代码必须用 `atan2(Vy, Vx)`，否则：

   - `Vx=0` 会除零；
   - 第二、三象限角度会错 180°。

4. **没有 180° 换向**  
   图片只给 `θ`，没有“翻 180° + 轮速取反”的逻辑，实际舵轮需要补。

5. **没有零速处理**  
   `Vx=Vy=Vw=0` 时 `atan2(0,0)` 没有意义，需要保持当前角或回零。

6. **没有单位/减速比**  
   `V_i` 是轮心线速度，最终要换算成电机 rpm；图片没有这部分。

---

## 8. CAR 代码的优点和局限

### 优点

- 公式是通用舵轮逆解，结构正确；
- 轮位独立，能表达长方形底盘；
- 180° 换向有 95/85 滞环；
- 舵向角度+速度串级 PID；
- 驱动有加速斜坡；
- 有掉线急停、标定、`steer_limp` 等安全逻辑。

### 局限

1. **归一化模型，不是物理单位**  
   `WZ_TO_WHEEL_SCALE = 0.5` 是手调系数，不是由轴距/轮距算出来的；严格做法是用 m/s、rad/s、m。

2. **普通模式没有等舵向到位就驱动**  
   `all_steer_ready` 只用于小陀螺模式；普通模式下 3508 可能在舵向还没到位时就开始转，轮胎会横搓。建议普通模式也等舵向到位，或按 `cos(角度误差)` 缩放驱动。

3. **`STEER_MAX_ANGLE_DEG=90` 没有参与解算**  
   如果机械只能 ±90°，180° 换向会顶限位；如果机械能连续转，则没问题。

4. **`steer_limp` 只停舵向，不停驱动**  
   标定时要确保驱动任务也是 OFF/急停状态。

5. **`DRIVE_MAX_RPM` 和注释不一致**  
   注释写 3508 空载约 469 rpm，代码是 1500；要确认 `speed_rpm` 是转子 rpm 还是输出轴 rpm。

---

## 9. 对目标工程 `gongcheng_new_chassis` 的含义

目标工程的 `MecanumCalculate()` 本质上是图片公式的代码版：

```c
float theta = atan(1.0 / 1.0);   // 45°
theta_lf = atan2(
    -chassis_vy - rv * LF_CENTER * cos(theta),
     chassis_vx + rv * LF_CENTER * sin(theta)
);
```

它和图片公式是同一类：

- 固定 45°；
- 用 `rv * LF_CENTER` 当 `Vw`；
- 用 `cos/sin45` 分解。

但它有一个明显的量纲问题：

```c
#define LF_CENTER ((HALF_TRACK_WIDTH + ...) * DEGREE_2_RAD)
```

`HALF_TRACK_WIDTH` 是长度，乘 `DEGREE_2_RAD` 后不是长度，所以 `rv * LF_CENTER` 不是 `ωR`。

正确写法应该是：

```text
Vw_i = ω * R_i
```

其中 `R_i` 是轮子到旋转中心的实际距离，不能再乘 `DEGREE_2_RAD`。

---

## 10. 实现建议

### 10.1 用 `atan2f` 和 `hypotf`

```c
float angle = atan2f(vy_i, vx_i);
float speed = hypotf(vx_i, vy_i);
```

不要用：

```c
atanf(vy_i / vx_i)
```

### 10.2 180° 换向

```c
float err = WrapPi(angle - current);

if (!reverse && fabsf(err) > 95.0f * DEG2RAD)
    reverse = 1;
else if (reverse && fabsf(err) < 85.0f * DEG2RAD)
    reverse = 0;

float drive_sign = 1.0f;
if (reverse) {
    angle = WrapPi(angle + PI);
    drive_sign = -1.0f;
}
```

### 10.3 零速

```c
if (speed < 0.02f) {
    drive = 0;
    /* 保持当前舵向，或按需求回 0° */
}
```

### 10.4 单位统一

推荐直接用物理单位：

```text
vx, vy: m/s
wz: rad/s
x_i, y_i: m
V_i: m/s
```

最后再：

```text
motor_rpm = V_i / R_wheel * 60 / (2π) * gear_ratio
```

如果使用归一化：

```text
vx_norm = vx / V_MAX
wz_norm = wz * R_ref / V_MAX
```

不要混用 `mm`、`rad`、归一化比例。

### 10.5 验证顺序

1. 前进：四轮 0°；
2. 右移：四轮 ±90°；
3. 原地逆时针：LF/RB 与 RF/LB 方向相反；
4. 斜向 + 自转：检查四个轮子速度幅值是否按轮位变化；
5. 180° 换向：确认舵向翻 180° 时轮速同步取反。

---

## 11. 一句话总结

- **CAR**：通用四舵轮逆解，`V_i = V_center + ω × r_i`，再做 `atan2/hypot`、180° 换向、串级 PID；工程结构正确。
- **图片**：同一个公式在“四个轮子都在 45° 角、同半径”下的特例；简单、快，但只对正方形/45° 布局精确。
- **目标工程**：用的是图片这一类 45° 公式，但 `LF_CENTER` 把长度乘了 `DEGREE_2_RAD`，量纲错了；移植时建议按 CAR 的通用形式重写，或者至少把 `Vw` 改成 `ω * R`。

