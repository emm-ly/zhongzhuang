#ifndef DMMOTOR_H
#define DMMOTOR_H
#include <stdint.h>
#include "bsp_can.h"
#include "controller.h"
#include "motor_def.h"
#include "daemon.h"

#define DM_MOTOR_CNT 4

/* DM 电机控制任务周期(ms)。
 * 当前只驱动 1 路舵向 4310，2ms(500Hz) 的力矩刷新足够快；
 * 以后 4 个 4310 + 4 个 3508 同挂 FDCAN1 时，建议改成 5ms(200Hz) 降总线负载。 */
#ifndef DM_MOTOR_TASK_DELAY_MS
#define DM_MOTOR_TASK_DELAY_MS 2
#endif

/* 纯力矩命令超时：超过该时间没有新的 DMMotorSetTorque()，
 * 驱动自动把 t_ff 置 0，防止上层任务卡死时电机一直出力。 */
#ifndef DM_TORQUE_CMD_TIMEOUT_MS
#define DM_TORQUE_CMD_TIMEOUT_MS 100.0f
#endif

/* 原生位置速度模式(POSVEL)默认梯形速度上限，rad/s；应用层可按电机覆盖。 */
#define DM_POSVEL_VEL_LIMIT_DEFAULT 10.0f

#define DM_P_MIN  (-12.5f)
#define DM_P_MAX  12.5f
#define DM_V_MIN  (-200.0f)
#define DM_V_MAX  200.0f
#define DM_T_MIN  (-10.0f)
#define DM_T_MAX   10.0f
#define DM_KP_MIN  0.0f
#define DM_KP_MAX  5.0f
#define DM_KD_MIN  0.0f
#define DM_KD_MAX  5.0f

typedef struct 
{
    uint8_t id;
    uint8_t state;
    float velocity;
    float last_position;
    float position;
    float continuous_position; /* 解卷绕后的连续位置 rad，跨 ±PMAX 不跳变 */
    float torque;
    float T_Mos;
    float T_Rotor;
    int32_t total_round;
}DM_Motor_Measure_s;

typedef struct
{
    uint16_t position_des;
    uint16_t velocity_des;
    uint16_t torque_des;
    uint16_t Kp;
    uint16_t Kd;
}DMMotor_Send_s;

/* MIT 模式下的控制方式 */
typedef enum
{
    DM_CONTROL_REF = 0,    /* DMMotorSetRef：MIT 速度 / POSVEL 位置 */
    DM_CONTROL_TORQUE = 1, /* DMMotorSetTorque：MIT 纯力矩 */
} DM_Control_Mode_e;

typedef struct 
{
    DM_Motor_Measure_s measure;
    Motor_Control_Setting_s motor_settings;
    PIDInstance current_PID;
    PIDInstance speed_PID;
    PIDInstance angle_PID;
    float *other_angle_feedback_ptr;
    float *other_speed_feedback_ptr;
    float *speed_feedforward_ptr;
    float *current_feedforward_ptr;
    float pid_ref;
    float torque_ref;                // MIT 纯力矩给定，Nm
    float torque_cmd_ms;             // 最近一次 DMMotorSetTorque 的时间戳 ms
    DM_Control_Mode_e control_mode;  // MIT 下选择速度环 or 纯力矩
    Motor_Working_Type_e stop_flag;
    CANInstance *motor_can_instace;
    DaemonInstance* motor_daemon;
    uint32_t lost_cnt;
    float p_max;   // 位置映射范围
    float v_max;   // 速度映射范围  
    float t_max;   // 扭矩映射范围
    float kp_max;   // Kp 范围上限
    float kd_max;   // Kd 范围上限
    float posvel_vel_limit; // POSVEL 模式梯形速度上限 rad/s
    uint8_t native_mode;        // 目标控制模式
    uint8_t cached_native_mode;  // 已确认切换成功的模式(0=未知)
    // 寄存器读写响应捕获
    uint8_t  reg_pending;        // 1=等待响应中
    uint8_t  reg_addr;           // 请求的寄存器地址
    union {
        float    f;              // float型寄存器 (KP, KI, PMAX...)
        uint32_t u32;            // uint32型寄存器 (CTRL_MODE, MST_ID...)
    } reg_value;                 // 响应数据
}DMMotorInstance;

/* 手册原生控制模式 (寄存器0x0A) */
#define DM_NATIVE_MODE_MIT      1
#define DM_NATIVE_MODE_POSVEL   2  // 位置速度
#define DM_NATIVE_MODE_VEL      3  // 速度
#define DM_NATIVE_MODE_POSCUR   4  // 力位混控

typedef enum
{
    DM_CMD_MOTOR_MODE = 0xfc,   // 使能,会响应指令
    DM_CMD_RESET_MODE = 0xfd,   // 停止
    DM_CMD_ZERO_POSITION = 0xfe, // 将当前的位置设置为编码器零位
    DM_CMD_CLEAR_ERROR = 0xfb // 清除电机过热错误
}DMMotor_Mode_e;

/**
 * @brief 初始化一台 DM 电机（CAN + daemon）。
 * @param config CAN 句柄、tx_id=ESC_ID、rx_id=MST_ID 等
 * @return 电机实例；超过 DM_MOTOR_CNT 时返回 NULL
 */
DMMotorInstance *DMMotorInit(Motor_Init_Config_s *config);

/**
 * @brief 设置参考值。
 * @param motor DM 电机实例
 * @param ref   MIT 模式为速度 rad/s；POSVEL 模式为目标位置 rad
 * @note 会把 control_mode 切到 DM_CONTROL_REF。
 */
void DMMotorSetRef(DMMotorInstance *motor, float ref);

/**
 * @brief MIT 纯力矩模式：p_des=v_des=Kp=Kd=0，只发 t_ff。
 * @param motor  DM 电机实例
 * @param torque 目标力矩 Nm
 * @note 适合应用层用串级 PID 自己算力矩；超过
 *       DM_TORQUE_CMD_TIMEOUT_MS 未更新会自动卸载为 0。
 */
void DMMotorSetTorque(DMMotorInstance *motor, float torque);

/**
 * @brief 修改外层闭环类型（一般用不到）。
 */
void DMMotorOuterLoop(DMMotorInstance *motor, Closeloop_Type_e closeloop_type);

/**
 * @brief 使能电机（停止标志清 0）。
 */
void DMMotorEnable(DMMotorInstance *motor);

/**
 * @brief 停止电机。
 * @note MIT 模式会发物理 0 力矩帧；POSVEL 模式保持当前位置。
 */
void DMMotorStop(DMMotorInstance *motor);

/**
 * @brief 把当前输出轴位置保存为编码器零点（会写电机内部）。
 */
void DMMotorCaliEncoder(DMMotorInstance *motor);

/**
 * @brief 为所有已初始化的 DM 电机创建控制任务。
 * @note 必须在所有 DMMotorInit() 之后、调度器启动前调用。
 */
void DMMotorControlInit(void);

/**
 * @brief 切换原生控制模式（含读→失能→写→存→确认→使能）。
 * @param motor       DM 电机实例
 * @param native_mode MIT(1)/POSVEL(2)/VEL(3)/POSCUR(4)
 */
void DMMotorSwitchMode(DMMotorInstance *motor, uint8_t native_mode);
#endif // !DMMOTOR