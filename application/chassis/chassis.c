/**
 * @file chassis.c
 * @brief 45° 四舵轮解算 + 单路 LF 舵向：DM-J4310 + MIT 纯力矩 + 串级 PID
 *
 * 所有控制都放在这个文件里，不走发布/订阅：
 *   摇杆 -> 45° 逆解 -> 目标角度/轮速
 *        -> 角度环 -> 目标速度(rad/s) -> 速度环 -> t_ff(Nm) -> DMMotorSetTorque()
 *
 * MIT 帧固定 p_des=0、v_des=0、Kp=0、Kd=0，只把 t_ff 发出去。
 * 所以电机本身不做位置/速度闭环，全部由这里的串级 PID 完成。
 *
 * 安全：
 *   - 遥控器离线 / 左拨杆上急停 / 电机离线 -> 力矩 0
 *   - 目标角度软限位 ±STEER_TARGET_LIMIT_RAD
 *   - 力矩限幅 ±STEER_TORQUE_LIMIT_NM
 */
#include "chassis.h"
#include "robot_def.h"

#include "bsp_can.h"
#include "dmmotor.h"
#include "dji_motor.h"
#include "daemon.h"
#include "general_def.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "usart.h"
#include "remote_control.h"

#include <math.h>
// #define STEER_ABS_LIMIT_RAD    (PI / 1.0f)  // 目标角限幅：默认 ±π（180°）；只能 ±90° 就改成 PI/2

/* ================= 45° 舵轮解算 ，暂时按45度解算================= */
#define SWERVE_WHEEL_NUM       4
#define SWERVE_45_SIN          0.70710678f  /* sin45 */
#define SWERVE_45_COS          0.70710678f  /* cos45 */
/* 180° 换向滞环：95° 进入，85° 退出，防止在 90° 附近抖 */
#define SWERVE_180_ENTER_RAD   (95.0f * PI / 180.0f)
#define SWERVE_180_EXIT_RAD    (85.0f * PI / 180.0f)
/* 小于这个归一化速度就认为停车 */
#define SWERVE_ZERO_SPEED      0.04f

/* 指令有效/无效滞环：超过 ENTER 才进入控制，低于 EXIT 才退出。
 * 防止松手时残余小矢量让 atan2 方向乱跳。 */
#define SWERVE_CMD_ENTER        0.18f       //119后进行解算
#define SWERVE_CMD_EXIT         0.12f       //出死区后的摇杆噪声
// 3508转速
#define vmax 0.3f // m/s     R=0.0769    减速比=20.3175
#define SWERVE_DRIVE_SCALE     vmax / 0.0769f * RAD_2_DEGREE * 20.3175f
#define SWERVE_DRIVE_MAX       (SWERVE_DRIVE_SCALE * 1.414f)    // 极限速度
// 前馈……
#define STEER_SPEED_FF_KV  0.58f   // 根据你的实测值填入（如果刚才除以了，就填算出来的那个值）
#define STEER_SPEED_FF_KA  0.0f    // 先设为0，不加加速度前馈

static DMMotorInstance *steer_motor[4];
static DJIMotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb;
static RC_ctrl_t *rc_data;

static PIDInstance angle_pid[4]; /* 角度环：rad -> rad/s */
static PIDInstance speed_pid[4]; /* 速度环：rad/s -> Nm */

/* 松杆停车时的 X 型：每个轮子固定在自己那条对角线上（与 SwerveCalculate 的 sx/sy 对应），
 * 0=LF, 1=RF, 2=RB, 3=LB；45° 线与 135° 线各由一对对角轮共用。
 * 注意：不能"四轮都就近选 45/135 线"，那样相邻两轮会停成平行线，X 就散了。 */
// static const float stand_angel[2] = { PI/4, 3*PI/4 };
static const float stand_line[SWERVE_WHEEL_NUM] = {
    3.0f * PI / 4,   /* 1 RF : 135° 线 */
    PI / 4,          /* 0 LF : 45°  线 */
    3.0f * PI / 4,   /* 3 LB : 135° 线 */
    PI / 4           /* 2 RB : 45°  线 */
};
static int8_t swerve_reverse[SWERVE_WHEEL_NUM] = {0, 0, 0, 0};  /* 四路 180° 换向状态：0=正向，1=反向 */
static const int8_t steer_dir[4] = {-1, -1, -1, -1};       //机械位置
static const float steer_zero[4] = {0.0f, 0.0f, 0.0f, 0.0f};    //零点位置

static uint8_t control_started;   /* 是否已经锁存初始角度 */
static uint8_t remote_was_online; /* 遥控器掉线日志只打一次 */
static float target_wheel_rad[4];    /* 累加出来的目标轮系角度 */
static float target_wheel_speed[4];  /* M3508 speed_aps 给定，单位：度/秒 */

/* ---------------- 小工具 ---------------- */
/**
 * @brief 清空 PID 的积分、微分和输出历史。
 * @param pid PID 实例
 * @note 在停机、急停、重新使能时调用，防止旧积分/旧微分造成力矩冲击。
 */
static void ResetPID(PIDInstance *pid)
{
    pid->Iout = 0.0f;
    pid->ITerm = 0.0f;
    pid->Last_Err = 0.0f;
    pid->Last_Measure = 0.0f;
    pid->Last_Output = 0.0f;
    pid->Last_Dout = 0.0f;
    pid->Output = 0.0f;
}

/**
 * @brief 判断舵向 DM4310 是否可用。
 * @return 1=至少收到过一帧反馈且 daemon 在线；0=不可用
 * @note daemon 上电初值 temp_count=reload_count，会“假在线”约 100ms，
 *       因此额外检查 reload_cnt > 0，确认真的收到过反馈。
 */
static uint8_t SteerOnline(uint8_t i)
{
    if (steer_motor[i] == NULL)
        return 0;
    if (steer_motor[i]->motor_daemon->reload_cnt == 0)
        return 0;
    return DaemonIsOnline(steer_motor[i]->motor_daemon);
}
// 全部舵向电机在线
static uint8_t AllSteerOnline(void)
{
    for (int i=0;i<4;i++)
    {
        if(SteerOnline(i) != 1) return 0;
    }
    return 1;
}

/**
 * @brief 把电机绝对位置换算成轮子电机绝对角度。
 */
static float WheelAngle(uint8_t i)
{
    if (steer_motor[i] == NULL)
        return 0.0f;
    return (float)steer_dir[i] * (steer_motor[i]->measure.continuous_position - steer_zero[i]);
}

/**
 * @brief 直接读取遥控器，得到本拍是否允许运行。
 * @return 1=允许运行；0=遥控器离线或左拨杆急停
 *
 * 拨杆定义：
 *   - 左拨杆 上：急停；
 *   - 右摇杆左右：原始值直接累加到 target_wheel_rad。
 */
static uint8_t ReadRemoteCommand(void)
{
    if (rc_data == NULL)
        return 0;

    if (!RemoteControlIsOnline())
    {
        if (remote_was_online)
            LOGWARNING("[chassis] remote lost, steer torque = 0");
        remote_was_online = 0;
        return 0;
    }
    remote_was_online = 1;

    /* 左上 = 急停。 */
    if (switch_is_up(rc_data[TEMP].rc.switch_left))
        return 0;

    return 1;
}

/**
 * @brief 初始化单路舵向：遥控器、DM4310（MIT 纯力矩）、串级 PID。
 *
 * 初始化内容：
 *   1. RemoteControlInit：UART5 / DBUS；
 *   2. DMMotorInit：CAN ID/MST ID，MIT 模式，PMAX/VMAX/TMAX；
 *   3. 上电先给 0 力矩；
 *   4. 角度环 + 速度环 PID。
 *
 * @note 必须在 DMMotorControlInit() 之前调用；本函数只初始化，不创建任务。
 */
void ChassisInit(void)
{
    /* ---------- 遥控器 ---------- */
    rc_data = RemoteControlInit(&huart5);
    remote_was_online = 1;

    /* ---------- 串级 PID ---------- */
        PID_Init_Config_s angle_cfg = {
            .Kp = STEER_ANGLE_PID_KP,
            .Ki = STEER_ANGLE_PID_KI,
            .Kd = STEER_ANGLE_PID_KD,
            .MaxOut = STEER_ANGLE_PID_MAX_OUT,     // 输出目标速度
            .MaxOut_ = -STEER_ANGLE_PID_MAX_OUT,
            .DeadBand = STEER_ANGLE_PID_DEADBAND,
            .Improve = PID_Integral_Limit | PID_Derivative_On_Measurement |
                    PID_DerivativeFilter,
            .IntegralLimit = STEER_ANGLE_PID_I_LIMIT,
            .Derivative_LPF_RC = 0.02f,
            .Output_LPF_RC = 0.0f,
        };
        
        PID_Init_Config_s speed_cfg = {
            .Kp = STEER_SPEED_PID_KP,
            .Ki = STEER_SPEED_PID_KI,
            .Kd = STEER_SPEED_PID_KD,
            .MaxOut = STEER_SPEED_PID_MAX_OUT,     // 输出力矩
            .MaxOut_ = -STEER_SPEED_PID_MAX_OUT,
            .DeadBand = STEER_SPEED_PID_DEADBAND,
            .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral |
                    PID_Derivative_On_Measurement,
            .IntegralLimit = STEER_SPEED_PID_I_LIMIT,
            .Output_LPF_RC = 0.0f,
        };
        
    // 舵向电机初始化
    for (int i = 0; i < 4; i++)
    {
        Motor_Init_Config_s cfg = {
            .can_init_config = {
                .can_handle = &hcan1,
                .tx_id = STEER_DM_CAN_ID + i,
                .rx_id = STEER_DM_MST_ID + i,
            },
        };
        steer_motor[i] = DMMotorInit(&cfg);
        if (steer_motor[i] == NULL) return;
        steer_motor[i]->native_mode = DM_NATIVE_MODE_MIT;
        steer_motor[i]->p_max = STEER_P_MAX_RAD;
        steer_motor[i]->v_max = STEER_V_MAX_RAD_S;
        steer_motor[i]->t_max = STEER_T_MAX_NM;
        steer_motor[i]->kp_max = STEER_KP_MAX;
        steer_motor[i]->kd_max = STEER_KD_MAX;

        /* 上电先给 0 力矩；DMMotorTask 会先切到 MIT 并使能。 */
        DMMotorSetTorque(steer_motor[i], 0.0f);
        PIDInit(&angle_pid[i], &angle_cfg);
        PIDInit(&speed_pid[i], &speed_cfg);
        target_wheel_rad[i] = WheelAngle(i);
    }
    control_started = 0;
    // 轮向电机
    //m3508电机
    Motor_Init_Config_s chassis_motor_config = {
        .can_init_config.can_handle = &hcan2,

        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 6, // 4.5
                .Ki = 0,  // 0
                .Kd = 0.02,  // 0.005
                .IntegralLimit = 3000,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .DeadBand = 5,
                .MaxOut = 18000,       // 输出电流
                .MaxOut_ = -18000,
            },
            .current_PID = {
                .Kp = 0.5, // 0.4
                .Ki = 0,   // 0
                .Kd = 0,
                .IntegralLimit = 3000,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 8800,
                .MaxOut_ = -8800,
                .DeadBand = 0.15,
            },
        },

        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
        },


        .motor_type = M3508,
    };

    chassis_motor_config.can_init_config.tx_id = 1;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    motor_lf = DJIMotorInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 2;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    motor_rf = DJIMotorInit(&chassis_motor_config);
    
    chassis_motor_config.can_init_config.tx_id = 3;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    motor_rb = DJIMotorInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 4;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    motor_lb = DJIMotorInit(&chassis_motor_config);
}

/**
 * @brief 45° 简化四舵轮逆解 + 180° 换向
 *
 * 45° 模型（归一化，轮位在 ±1 的对角线上）：
 *
 *   Vx_i = vx + sx_i * wz * sin45
 *   Vy_i = vy + sy_i * wz * cos45
 *
 *   theta_i = atan2(Vy_i, Vx_i)
 *   speed_i = sqrt(Vx_i^2 + Vy_i^2)
 *
 * 其中：
 *   - vx: 向前为正
 *   - vy: 向右为正
 *   - wz: 逆时针/顺时针按实车方向调，满杆约 1.0
 *   - sx/sy: 四个轮子的轮位符号
 *
 * 轮位顺序：0=LF, 1=RF, 2=RB, 3=LB
 *
 * 180° 换向：
 *   - 目标角和当前角差超过 95°，翻成反向；
 *   - 反向状态误差回到 85° 以内，再翻回正向；
 *   - 翻转时舵向加 π，同时驱动速度取反。
 *
 * @param vx          归一化前后速度
 * @param vy          归一化左右速度（右正）
 * @param wz          归一化偏航角速度
 * @param current     四个轮子的当前角度 rad；当前工程只用 current[0]
 * @param theta_out   输出：四个轮子的目标舵向角 rad
 * @param speed_out   输出：四个轮子的带符号速度（归一化）
 */
static void SwerveCalculate(float vx, float vy, float wz,
                          const float current[SWERVE_WHEEL_NUM],
                          float theta_out[SWERVE_WHEEL_NUM],
                          float speed_out[SWERVE_WHEEL_NUM])
{
    /* 轮位符号：LF, RF, RB, LB */
    static const int8_t sx[SWERVE_WHEEL_NUM] = {+1, +1, -1, -1};
    static const int8_t sy[SWERVE_WHEEL_NUM] = {-1, +1, +1, -1};
    uint8_t i;

    for (i = 0; i < SWERVE_WHEEL_NUM; i++)
    {
        /* 平动速度 + 偏航产生的切向速度 */
        float vxi = vx - (float)sy[i] * wz * SWERVE_45_COS;
        float vyi = vy + (float)sx[i] * wz * SWERVE_45_SIN;

        float speed = sqrtf(vxi * vxi + vyi * vyi);
        float angle = atan2f(vyi, vxi);

        /* 零速时不要用 atan2(0,0)，保持当前舵向，驱动给 0 */
        if (speed < SWERVE_ZERO_SPEED)
        {
            theta_out[i] = current[i];
            speed_out[i] = 0.0f;
            continue;
        }
        
        /* 就近表示 */
        // 舵轮抄近道，3508反转/正传
        // 计算出舵轮目标位置和当前位置的误差
        float err_fwd = WrapPi(angle - current[i], PI);
        // 3508处理
        if (swerve_reverse[i] == 0) {
            if (fabsf(err_fwd) > SWERVE_180_ENTER_RAD) { // 误差绝对值>95度 3508、舵轮反向->小
                swerve_reverse[i] = 1;
            }
        } else {
            if (fabsf(err_fwd) < SWERVE_180_EXIT_RAD) {  // 误差绝对值<85度 3508、舵轮继续->小   
                swerve_reverse[i] = 0;    
            }
        }
        // 决定舵轮继续正转还是反转
        if (swerve_reverse[i] != 0) {
            // 确定反转近
            theta_out[i] = WrapPi(angle + PI, PI);  // 目标位置抄近道转一下
            speed_out[i] = -speed;              // 3508反转即可
        } else {
            theta_out[i] = angle;
            speed_out[i] = speed;
        }
    }
}

// 摇杆死区
#define RC_DEADBAND 30.0f

static uint8_t stick_active = 0U;

static void remote_mag(float *out_vx, float *out_vy, float *out_wz)
{
    float stick_y = (float)rc_data[TEMP].rc.rocker_l_;  // 左右平移
    float stick_x = -(float)rc_data[TEMP].rc.rocker_l1; // 前后

    float yaw = switch_is_up(rc_data[TEMP].rc.switch_right); // 自转

    // 1. 算平移的平方和
    float mag_square = stick_x * stick_x + stick_y * stick_y;
    float vx = 0.0f, vy = 0.0f, wz = 0.0f;

    if (mag_square < RC_DEADBAND * RC_DEADBAND) {
        stick_active = 0U;
        vx = 0.0f; 
        vy = 0.0f; // 死在死区里
    } else {
        stick_active = 1U;    // 推得够深，激活
    }

    // 3. 如果激活了，才给真实值
    if (stick_active) {
        vx = -stick_x / 660.0f;
        vy = stick_y / 660.0f;
    }

    // 自转
    if (yaw == 1) {
        wz = 0.8f;
        vx = 0.0f;
        vy = 0.0f;
    } else {
        wz = 0.0f;
    }
    /* 把结果传出去 */
    *out_vx = vx;
    *out_vy = vy;
    *out_wz = wz;
}
/**
 * @brief 舵向控制任务，建议 500Hz 调用。
 * 控制链：
 *   摇杆 -> 45° 逆解 -> 目标角/轮速
 *        -> 角度环 -> 速度环 -> 力矩 -> DMMotorSetTorque()
 *
 * 左拨杆上 = 急停；遥控器离线 = 力矩 0。
 */
#define STEER_RETURN_TO_ZERO_SPEED 3.0f // 回正时的最大角速度 (rad/s)

void ChassisTask(void)
{
    uint8_t online = AllSteerOnline();
    float current[4];
    for (int i = 0; i < 4; i++) 
    {
        current[i] = WheelAngle(i);
    }
    // 1. 读取遥控器：是否允许运行
    uint8_t remote_enable = ReadRemoteCommand();

    // 全局时间差计算（防止重复消耗 PID 的 DWT_CNT）
    // 2ms跑一次，dt=0.002
    static float last_time_ms = 0.0f;
    float now_ms = DWT_GetTimeline_ms();
    float dt = (now_ms - last_time_ms) / 1000.0f;   //1s
    last_time_ms = now_ms;
    if (dt > 0.1f) dt = 0.1f; // 防止调试断点导致 dt 突变

    // 2. 安全与异常处理（离线/急停）
    if (/*!online ||*/ !remote_enable)
    {
        for(int i=0;i<4;i++)
        {
            DMMotorSetTorque(steer_motor[i], 0.0f);
            ResetPID(&angle_pid[i]);
            ResetPID(&speed_pid[i]);
            target_wheel_rad[i] = WrapPi(current[i], PI);   // 停机时，让目标角度强制等于当前角度，防止下次启动飞车
        }  
        control_started = 0;
        DJIMotorSetRef(motor_lf, 0.0f); 
        DJIMotorSetRef(motor_lb, 0.0f);
        DJIMotorSetRef(motor_rf, 0.0f);
        DJIMotorSetRef(motor_rb, 0.0f);
        return;
    }

    // 3. 锁定初始角度（第一次上电或急停恢复）
    if (!control_started)
    {
        for(int i=0;i<4;i++)
        {
            target_wheel_rad[i] = WrapPi(current[i], PI);   // 停机时，让目标角度强制等于当前角度，防止下次启动飞车
            ResetPID(&angle_pid[i]);
            ResetPID(&speed_pid[i]);

            // 同步历史， 上一次的值是当前的位置
            angle_pid[i].Last_Measure = steer_motor[i]->measure.continuous_position;
            angle_pid[i].Last_Err = 0.0f;
            speed_pid[i].Last_Measure = steer_motor[i]->measure.velocity;
            speed_pid[i].Last_Err = 0.0f;

            DMMotorSetTorque(steer_motor[i], 0.0f);
        }  

        DJIMotorSetRef(motor_lf, 0.0f);
        DJIMotorSetRef(motor_lb, 0.0f);
        DJIMotorSetRef(motor_rf, 0.0f);
        DJIMotorSetRef(motor_rb, 0.0f);
        control_started = 1;
        return;
    }
    // 增加一个静态标志位：记录是否已经完成上电对齐
    static uint8_t init_aligned = 0;
    static uint8_t cmd_active = 0;

    // 3. 读摇杆 (用清洗后的数据)
    float vx, vy, wz;
    remote_mag(&vx, &vy, &wz);
    // 根据vx vy计算速度
    float cmd_mag = sqrtf(vx * vx + vy * vy + wz * wz);

    // X、Y 双轴微小残余叠加，导致 atan2 算出极其离谱的朝向。
    if (cmd_mag > SWERVE_CMD_ENTER)
        cmd_active = 1;
    else if (cmd_mag < SWERVE_CMD_EXIT)
        cmd_active = 0;

    if(!init_aligned)
    {
        // 上电软归零：目标角缓慢回到 0°，避免一上电猛转
        for(int i=0;i<4;i++)
        {  
            float zero_error = WrapPi(0.0f - target_wheel_rad[i], PI);
            float max_step = STEER_RETURN_TO_ZERO_SPEED * dt;
            if (zero_error > max_step) 
                target_wheel_rad[i] += max_step;
            else if (zero_error < -max_step) 
                target_wheel_rad[i] -= max_step;
            else {
                target_wheel_rad[i] = 0.0f;
            }
        }
        static float align_time = 0.0f;
        align_time += dt;
        if(align_time >=0.5)
            init_aligned = 1;
    }
    // 4. 解算与下发
    else if (cmd_active) //解算
    {
        float theta_all[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        float speed_all[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        float delta_theta[4];
        float cos_theta[4];
        SwerveCalculate(vx, vy, wz, current, theta_all, speed_all);

        for(int i=0;i<4;i++)
        {
            target_wheel_rad[i]   = theta_all[i];
            target_wheel_speed[i] = speed_all[i] * SWERVE_DRIVE_SCALE;

            /* 驱动速度限幅 */
            if (target_wheel_speed[i] > SWERVE_DRIVE_MAX) 
                target_wheel_speed[i] = SWERVE_DRIVE_MAX;
            else if (target_wheel_speed[i] < -SWERVE_DRIVE_MAX) 
                target_wheel_speed[i] = -SWERVE_DRIVE_MAX;
            
            delta_theta[i] = WrapPi(target_wheel_rad[i] - current[i], PI);     // 计算当前轮子离目标角差多少

            // 舵向转到0，全力，垂直不发力
            cos_theta[i] = cosf(delta_theta[i]);       
            if (cos_theta[i] < 0.0f || fabsf(delta_theta[i]) > 0.3f) cos_theta[i] = 0.0f;    // 只要轮子还没转过来超过一半，一点力都不给
            target_wheel_speed[i] *= cos_theta[i];    // 把速度按比例缩小
        }
        // init_aligned = 1;
    }
    else    //不解算
    {
        for(int i=0;i<4;i++)
        {
            target_wheel_speed[i] = 0.0f;
            //  //松摇杆的时候
            // // 轮子离哪个线（135/45线近）
            // float theta_0 = WrapPi(stand_angel[0] - current[i], PI/2);
            // float theta_1 = WrapPi(stand_angel[1] - current[i], PI/2);
            // if(fabsf(theta_0) < fabsf(theta_1))
            // {
            //     target_wheel_rad[i] = stand_angel[0];
            // }
            // else
            // {
            //     target_wheel_rad[i] = stand_angel[1];
            // }
            // /* ③ 同一条线上，±180° 里选更近的表示，避免 PID 走 180° */
            // float ea = WrapPi(target_wheel_rad[i] - current[i], PI);    //正转
            // float eb = WrapPi(target_wheel_rad[i] + PI - current[i], PI);   //反转
            // if (fabsf(eb) < fabsf(ea))
            //     target_wheel_rad[i] = WrapPi(target_wheel_rad[i] + PI, PI);
            // swerve_reverse[i] = 0; 
            /* 每个轮子只认自己那条对角线 stand_line[i]。
             * 同一条直线有 +θ / θ+π 两种表示：哪个离当前角度近就用哪个，
             * 这样舵向最多转 90°，四轮可以同时、各自独立地回位。 */
            float ea = WrapPi(stand_line[i] - current[i], PI);          // 走 +θ
            float eb = WrapPi(stand_line[i] + PI - current[i], PI);     // 走 θ+π（同一条线）
            if (fabsf(eb) < fabsf(ea))
            {
                target_wheel_rad[i] = WrapPi(stand_line[i] + PI, PI);
                swerve_reverse[i] = 1;   /* 舵向停在反侧，驱动方向要跟着反 */
            }
            else
            {
                target_wheel_rad[i] = stand_line[i];
                swerve_reverse[i] = 0;
            }
        }
        init_aligned = 1;
        
    }

    // 5. 计算控制量
    for(int i=0;i<4;i++)
    {
        float pos = steer_motor[i]->measure.continuous_position;

        float delta = WrapPi(target_wheel_rad[i] - current[i], PI);   // 需要转的最短路径
        
        // 折算过的目标位置
        float ref_motor = pos + (float)steer_dir[i] * delta;
    
        float speed_ref = PIDCalculate(&angle_pid[i], pos, ref_motor);     
        float torque = PIDCalculate(&speed_pid[i], steer_motor[i]->measure.velocity, speed_ref);  // 内环：速度 -> 力矩

        // // 6. 纯力矩发送
        DMMotorSetTorque(steer_motor[i], torque);
        
    }
    DJIMotorSetRef(motor_lf, -target_wheel_speed[0]);
    DJIMotorSetRef(motor_rf, target_wheel_speed[1]);
    DJIMotorSetRef(motor_rb, target_wheel_speed[2]);
    DJIMotorSetRef(motor_lb, -target_wheel_speed[3]);
}

// static float StepProfile(void)
// {
//     static float last_ms = 0.0f;
//     static float t = 0.0f;
//     float now = DWT_GetTimeline_ms();

//     if (last_ms == 0.0f) last_ms = now;
//     t += (now - last_ms) / 1000.0f; // 间隔变成秒
//     last_ms = now;

//     if (t >= 6.0f) t -= 6.0f;

//     if (t < 2.0f)       return  5.0f;
//     else if (t < 3.0f)  return  0.0f;
//     else if (t < 5.0f)  return -5.0f;
//     else                return  0.0f;
// }