#include "dmmotor.h"
#include "memory.h"
#include "general_def.h"
#include "user_lib.h"
#include "cmsis_os.h"
#include "string.h"
#include "daemon.h"
#include "stdlib.h"
#include "bsp_log.h"
#include "bsp_dwt.h"
#include "SEGGER_RTT.h"

static uint8_t idx;
static DMMotorInstance *dm_motor_instance[DM_MOTOR_CNT];
static osThreadId dm_task_handle[DM_MOTOR_CNT];
/* 两个用于将uint值和float值进行映射的函数,在设定发送值和解析反馈值时使用 */
static uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return (uint16_t)((x - offset) * ((float)((1 << bits) - 1)) / span);
}
static float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

static void DMMotorSetMode(DMMotor_Mode_e cmd, DMMotorInstance *motor)
{
    memset(motor->motor_can_instace->tx_buff, 0xff, 7);  // 发送电机指令的时候前面7bytes都是0xff
    motor->motor_can_instace->tx_buff[7] = (uint8_t)cmd; // 最后一位是命令id
    CANTransmit(motor->motor_can_instace, 1);
}

/*
 * 写DM电机寄存器 (手册 "写入参数" 章节)
 *
 * 帧格式: CAN ID = 0x7FF (广播)
 *   D[0] = CANID_L     电机CAN ID低8位
 *   D[1] = CANID_H     电机CAN ID高8位
 *   D[2] = 0x55        写命令标志
 *   D[3] = RID         寄存器地址 (如 0x0A=控制模式, 0x23=波特率)
 *   D[4:7] = value     4字节数据 (float或uint32, 小端)
 *
 * 写成功后电机会以相同格式回复一帧(MST_ID代替0x7FF)
 * 寄存器立即生效但掉电丢失, 需发0xAA命令存入flash
 */
// 写uint32寄存器 (如CTRL_MODE, MST_ID等)
static void DMMotorWriteRegU32(DMMotorInstance *motor, uint8_t reg, uint32_t value)
{
    uint8_t tx[8];
    uint16_t can_id = motor->motor_can_instace->tx_id;
    tx[0] = (uint8_t)(can_id & 0xFF);
    tx[1] = (uint8_t)((can_id >> 8) & 0xFF);
    tx[2] = 0x55;
    tx[3] = reg;
    tx[4] = (uint8_t)(value & 0xFF);
    tx[5] = (uint8_t)((value >> 8) & 0xFF);
    tx[6] = (uint8_t)((value >> 16) & 0xFF);
    tx[7] = (uint8_t)((value >> 24) & 0xFF);

    uint8_t  save_buff[8];
    uint32_t save_id = motor->motor_can_instace->txconf.Identifier;
    memcpy(save_buff, motor->motor_can_instace->tx_buff, 8);
    memcpy(motor->motor_can_instace->tx_buff, tx, 8);

#ifdef FDCAN
    motor->motor_can_instace->txconf.Identifier = 0x7FF;
#else
    motor->motor_can_instace->txconf.StdId = 0x7FF;
#endif
    CANTransmit(motor->motor_can_instace, 1);
    memcpy(motor->motor_can_instace->tx_buff, save_buff, 8);
#ifdef FDCAN
    motor->motor_can_instace->txconf.Identifier = save_id;
#else
    motor->motor_can_instace->txconf.StdId = save_id;
#endif
}

static void DMMotorWriteReg(DMMotorInstance *motor, uint8_t reg, float value)
{
    uint8_t tx[8];
    uint16_t can_id = motor->motor_can_instace->tx_id;
    tx[0] = (uint8_t)(can_id & 0xFF);
    tx[1] = (uint8_t)((can_id >> 8) & 0xFF);
    tx[2] = 0x55;
    tx[3] = reg;
    memcpy(&tx[4], &value, 4);

    // 暂存原tx_buff和Identifier, 用0x7FF发送
    uint8_t  save_buff[8];
    uint32_t save_id = motor->motor_can_instace->txconf.Identifier;
    memcpy(save_buff, motor->motor_can_instace->tx_buff, 8);
    memcpy(motor->motor_can_instace->tx_buff, tx, 8);

#ifdef FDCAN
    motor->motor_can_instace->txconf.Identifier = 0x7FF;
#else
    motor->motor_can_instace->txconf.StdId = 0x7FF;
#endif
    CANTransmit(motor->motor_can_instace, 1);

    // 恢复
    memcpy(motor->motor_can_instace->tx_buff, save_buff, 8);
#ifdef FDCAN
    motor->motor_can_instace->txconf.Identifier = save_id;
#else
    motor->motor_can_instace->txconf.StdId = save_id;
#endif
}

/*
 * 读电机寄存器 (手册 "读取参数" 章节)
 *
 * 请求帧: CAN ID=0x7FF
 *   D[0:1] = 电机CAN ID
 *   D[2]   = 0x33 (读命令)
 *   D[3]   = RID (寄存器地址)
 *
 * 响应帧: CAN ID = MST_ID
 *   D[0]=CANID_L  D[1]=CANID_H  D[2]=0x33  D[3]=RID
 *   D[4:7] = 数据 (float或uint32, 小端)
 *
 * DMMotorDecode 将对应 RID 的回复交给正在等待的读请求。
 */
static void DMMotorReadReg(DMMotorInstance *motor, uint8_t reg)
{
    motor->reg_pending = 1;  // 标记等待响应
    motor->reg_addr    = reg;

    uint8_t tx[8];
    uint16_t can_id = motor->motor_can_instace->tx_id;
    tx[0] = (uint8_t)(can_id & 0xFF);
    tx[1] = (uint8_t)((can_id >> 8) & 0xFF);
    tx[2] = 0x33;
    tx[3] = reg;
    memset(&tx[4], 0, 4);

    uint8_t  save_buff[8];
    uint32_t save_id = motor->motor_can_instace->txconf.Identifier;
    memcpy(save_buff, motor->motor_can_instace->tx_buff, 8);
    memcpy(motor->motor_can_instace->tx_buff, tx, 8);

#ifdef FDCAN
    motor->motor_can_instace->txconf.Identifier = 0x7FF;
#else
    motor->motor_can_instace->txconf.StdId = 0x7FF;
#endif
    CANTransmit(motor->motor_can_instace, 1);

    memcpy(motor->motor_can_instace->tx_buff, save_buff, 8);
#ifdef FDCAN
    motor->motor_can_instace->txconf.Identifier = save_id;
#else
    motor->motor_can_instace->txconf.StdId = save_id;
#endif
}

/**
 * @brief 切换 DM 电机原生控制模式（CTRL_MODE 寄存器 0x0A）。
 * @param motor       DM 电机实例
 * @param native_mode 目标模式：MIT(1) / POSVEL(2) / VEL(3) / POSCUR(4)
 *
 * 流程：读当前模式 → 已是目标则直接使能；否则失能 → 写 0x0A → 存 flash →
 *       读回确认（最多重试 3 次）→ 使能。
 * @note flash 擦写寿命约 1 万次；先读回再写，避免每次上电都擦写。
 */
void DMMotorSwitchMode(DMMotorInstance *motor, uint8_t native_mode)
{
    uint32_t target = (uint32_t)native_mode; // CTRL_MODE是uint32寄存器!

    // 1. 读当前模式寄存器, 已是目标模式则跳过 (省一次flash写入)
    DMMotorReadReg(motor, 0x0A);
    for (uint16_t wait = 0; wait < 500; wait++)
    {
        if (motor->reg_pending == 0) break;
        osDelay(1);
    }
    if (motor->reg_pending == 0 && motor->reg_value.u32 == native_mode)
    {
        motor->cached_native_mode = native_mode;
        DMMotorSetMode(DM_CMD_MOTOR_MODE, motor); // 模式已正确, 但需要使能
        osDelay(1);
        return;
    }

    // 2. 失能
    DMMotorSetMode(DM_CMD_RESET_MODE, motor); // 0xFD
    osDelay(5);

    // 3. 写寄存器 + 存flash + 读回确认, 失败重试3次
    for (uint8_t retry = 0; retry < 3; retry++)
    {
        DMMotorWriteRegU32(motor, 0x0A, target); // CTRL_MODE是uint32寄存器!
        osDelay(10);

        // 存储到flash (0x7FF D[2]=0xAA D[3]=0x01)
        {
            uint8_t tx[8];
            uint16_t can_id = motor->motor_can_instace->tx_id;
            tx[0] = (uint8_t)(can_id & 0xFF);
            tx[1] = (uint8_t)((can_id >> 8) & 0xFF);
            tx[2] = 0xAA; tx[3] = 0x01;
            memset(&tx[4], 0, 4);

            uint8_t  save_buff[8];
            uint32_t save_id = motor->motor_can_instace->txconf.Identifier;
            memcpy(save_buff, motor->motor_can_instace->tx_buff, 8);
            memcpy(motor->motor_can_instace->tx_buff, tx, 8);
#ifdef FDCAN
            motor->motor_can_instace->txconf.Identifier = 0x7FF;
#else
            motor->motor_can_instace->txconf.StdId = 0x7FF;
#endif
            CANTransmit(motor->motor_can_instace, 1);
            memcpy(motor->motor_can_instace->tx_buff, save_buff, 8);
#ifdef FDCAN
            motor->motor_can_instace->txconf.Identifier = save_id;
#else
            motor->motor_can_instace->txconf.StdId = save_id;
#endif
        }
        osDelay(50); // flash写入最大30ms, 留余量

        // 读回确认
        DMMotorReadReg(motor, 0x0A);
        for (uint16_t wait = 0; wait < 100; wait++)
        {
            if (motor->reg_pending == 0) break;
            osDelay(1);
        }
        if (motor->reg_pending == 0 && motor->reg_value.u32 == native_mode)
            break; // 确认成功, 退出重试
    }

    // 4. 使能
    DMMotorSetMode(DM_CMD_MOTOR_MODE, motor); // 0xFC
    osDelay(5);

    motor->cached_native_mode = native_mode;
}

/**
 * @brief 解析 DM 电机反馈帧。
 * @param motor_can 该电机对应的 CAN 实例
 *
 * 先拦截寄存器读/写/存响应（D[2]=0x33/0x55/0xAA），避免把寄存器数据
 * 当成位置/速度/力矩解析；其余帧按手册映射到 measure.position/velocity/torque。
 * 同时给 daemon 喂狗。
 */
static void DMMotorDecode(CANInstance *motor_can)
{
    uint8_t *rxbuff = motor_can->rx_buff;
    DMMotorInstance *motor = (DMMotorInstance *)motor_can->id;

    /* Register replies echo the ESC address. A normal MIT packet can have
     * 0x33, 0x55 or 0xAA as its position low byte even at a fixed angle. */
    if (motor_can->rx_len != 8u) return;
    uint16_t address = (uint16_t)rxbuff[0] | ((uint16_t)rxbuff[1] << 8);
    if (address == motor_can->tx_id &&
        (rxbuff[2] == 0x33u || rxbuff[2] == 0x55u || rxbuff[2] == 0xAAu)) {
        if (rxbuff[2] == 0x33u && motor->reg_pending && rxbuff[3] == motor->reg_addr) {
            memcpy(&motor->reg_value.u32, &rxbuff[4], 4);
            motor->reg_pending = 0;
        }
        return;
    }
    if ((rxbuff[0] & 0x0Fu) != (motor_can->tx_id & 0x0Fu)) return;

    uint16_t tmp;
    DM_Motor_Measure_s *measure = &(motor->measure);

    DaemonReload(motor->motor_daemon);

    /* 反馈映射范围必须和电机寄存器 PMAX/VMAX/TMAX 一致。
     * 不同实例可能使用不同量程，不能固定按模块默认值解析。 */
    measure->id    = rxbuff[0] & 0x0F;          /* D[0] 低 4 位 = 电机 ID */
    measure->state = (rxbuff[0] >> 4) & 0x0F;   /* D[0] 高 4 位 = 错误码 */
    float p_max = motor->p_max > 0.0f ? motor->p_max : DM_P_MAX;
    float v_max = motor->v_max > 0.0f ? motor->v_max : DM_V_MAX;
    float t_max = motor->t_max > 0.0f ? motor->t_max : DM_T_MAX;

    measure->last_position = measure->position;
    tmp = (uint16_t)((rxbuff[1] << 8) | rxbuff[2]);

    {
        float raw_position = uint_to_float(tmp, -p_max, p_max, 16);
        // 这一拍变了多少 位置的处理
        float diff = raw_position - measure->position;  // 原始误差
        // 原始量要转 -24，8
        if (diff > p_max)
            diff -= 2.0f * p_max;
        else if (diff < -p_max)
            diff += 2.0f * p_max;   // 实际只转 0.2

        measure->continuous_position += diff;   // 记录 累加出的现在的连续的绝对位置 连续值
        measure->position = raw_position;       //更新当前位置
    }

    tmp = (uint16_t)((rxbuff[3] << 4) | rxbuff[4] >> 4);
    measure->velocity = uint_to_float(tmp, -v_max, v_max, 12);

    tmp = (uint16_t)(((rxbuff[4] & 0x0f) << 8) | rxbuff[5]);
    measure->torque = uint_to_float(tmp, -t_max, t_max, 12);

    measure->T_Mos = (float)rxbuff[6];
    measure->T_Rotor = (float)rxbuff[7];
}

static void DMMotorLostCallback(void *motor_ptr)
{
}
void DMMotorCaliEncoder(DMMotorInstance *motor)
{
    DMMotorSetMode(DM_CMD_ZERO_POSITION, motor);
    DWT_Delay(0.1);
}
/**
 * @brief 初始化一台 DM 电机。
 * @param config 电机初始化配置（CAN 句柄、tx_id=ESC_ID、rx_id=MST_ID）
 * @return 电机实例；超过 DM_MOTOR_CNT 时返回 NULL
 *
 * 完成 CAN 注册、daemon 注册，并把控制模式默认设为 DM_CONTROL_REF。
 * 实际的模式切换/使能在 DMMotorTask 启动时完成。
 */
DMMotorInstance *DMMotorInit(Motor_Init_Config_s *config)
{
    /* 数组容量有限，超过 DM_MOTOR_CNT 直接报错返回，避免越界写坏内存。 */
    if (idx >= DM_MOTOR_CNT)
    {
        LOGERROR("[dmmotor] DM_MOTOR_CNT exceeded, increase it in dmmotor.h");
        return NULL;
    }

    DMMotorInstance *motor = (DMMotorInstance *)malloc(sizeof(DMMotorInstance));
    memset(motor, 0, sizeof(DMMotorInstance));

    /* CAN 注册后反馈中断即可到达，先放入电机默认映射范围，避免首帧按零量程解析。 */
    motor->p_max = DM_P_MAX;
    motor->v_max = DM_V_MAX;
    motor->t_max = DM_T_MAX;
    motor->kd_max = DM_KD_MAX;
    motor->kp_max = DM_KP_MAX;
    motor->posvel_vel_limit = DM_POSVEL_VEL_LIMIT_DEFAULT;
    motor->control_mode = DM_CONTROL_REF;
    
    motor->motor_settings = config->controller_setting_init_config;
    PIDInit(&motor->current_PID, &config->controller_param_init_config.current_PID);
    PIDInit(&motor->speed_PID, &config->controller_param_init_config.speed_PID);
    PIDInit(&motor->angle_PID, &config->controller_param_init_config.angle_PID);
    motor->other_angle_feedback_ptr = config->controller_param_init_config.other_angle_feedback_ptr;
    motor->other_speed_feedback_ptr = config->controller_param_init_config.other_speed_feedback_ptr;

    config->can_init_config.can_module_callback = DMMotorDecode;
    config->can_init_config.id = motor;
    motor->motor_can_instace = CANRegister(&config->can_init_config);

    Daemon_Init_Config_s conf = {
        .callback = DMMotorLostCallback,
        .owner_id = motor,
        .reload_count = 10,
        .name = "dm4310",
    };
    motor->motor_daemon = DaemonRegister(&conf);

    DMMotorEnable(motor);
    // 不在 Init 阶段发使能命令——会使电机进入 MIT 模式，但此时还没有任务发控制帧，
    // 电机看门狗超时（~20ms）后会进入 FAULT 状态，导致后续 Task 里的 0xFC 被拒绝。
    // 使能和归零统一在 DMMotorTask 开头发送，紧跟 MIT 控制帧，消除空窗期。
    dm_motor_instance[idx++] = motor;
    return motor;
}

/**
 * @brief 设置 DM 电机的参考值。
 * @param motor DM 电机实例
 * @param ref   MIT 模式下为速度给定 rad/s；POSVEL 模式下为目标位置 rad
 * @note 会把 control_mode 切回 DM_CONTROL_REF，实际 CAN 帧由 DMMotorTask 发送。
 */
void DMMotorSetRef(DMMotorInstance *motor, float ref)
{
    motor->pid_ref = ref;
    motor->control_mode = DM_CONTROL_REF;
}

/**
 * @brief 设置 MIT 纯力矩给定。
 * @param motor  DM 电机实例
 * @param torque 目标力矩，单位 Nm；驱动内部按 t_max 限幅
 *
 * 发送的 MIT 帧固定 p_des=v_des=Kp=Kd=0，只保留 t_ff，因此电机不做
 * 内部位置/速度闭环，完全由应用层串级 PID 输出力矩。
 *
 * @note 会把 control_mode 切到 DM_CONTROL_TORQUE；
 *       超过 DM_TORQUE_CMD_TIMEOUT_MS 没有再次调用时，DMMotorTask 自动置 0 力矩。
 */
void DMMotorSetTorque(DMMotorInstance *motor, float torque)
{
    motor->torque_ref = torque;
    motor->torque_cmd_ms = DWT_GetTimeline_ms();
    motor->control_mode = DM_CONTROL_TORQUE;
}

void DMMotorEnable(DMMotorInstance *motor)
{
    motor->stop_flag = MOTOR_ENALBED;
}

void DMMotorStop(DMMotorInstance *motor)//不使用使能模式是因为需要收到反馈
{
    motor->stop_flag = MOTOR_STOP;
}

void DMMotorOuterLoop(DMMotorInstance *motor, Closeloop_Type_e type)
{
    motor->motor_settings.outer_loop_type = type;
}


// 诊断计数器 — Ozone Watch 窗口查看
volatile uint32_t dm_diag_task_loop   = 0;  // 自增=Task 在运行
volatile uint32_t dm_diag_tx_ok       = 0;  // CANTransmit 返回 1 的次数
volatile uint32_t dm_diag_tx_fail     = 0;  // CANTransmit 返回 0 的次数
volatile uint32_t dm_diag_rx_cnt      = 0;  // 收到电机反馈的次数

// CAN帧诊断 — 每次发送前更新, Ozone直接看
volatile uint32_t diag_can_id    = 0;  // 发送用的CAN ID
volatile uint32_t diag_tx_buf32[2];    // tx_buff[0..7] 拆成两个32位
volatile float    diag_pid_ref   = 0;  // 发给电机的值
volatile uint8_t  diag_native_mode = 0; // 当前native_mode

//@Todo: 目前只实现了力控，更多位控PID等请自行添加

/**
 * @brief 按 DM 手册 MIT 格式填充 8 字节 CAN 数据。
 * @param motor DM 电机实例（提供 p_max/v_max/kp_max/kd_max/t_max）
 * @param p_des 位置给定，rad
 * @param v_des 速度给定，rad/s
 * @param kp    位置比例系数
 * @param kd    微分系数
 * @param t_ff  前馈力矩，Nm
 *
 * 帧格式：
 *   D[0:1] = p_des[15:0]
 *   D[2:3] = v_des[11:0] | Kp[11:8]
 *   D[4]   = Kp[7:0]
 *   D[5:6] = Kd[11:0]  | t_ff[11:8]
 *   D[7]   = t_ff[7:0]
 *
 * @note 纯力矩模式传 p_des=v_des=kp=kd=0，只填 t_ff；
 *       所有输入在内部按量程限幅后再做线性映射。
 */
static void DMMotorFillMITFrame(DMMotorInstance *motor, float p_des, float v_des,
                                float kp, float kd, float t_ff)
{
    DMMotor_Send_s m;

    LIMIT_MIN_MAX(p_des, -motor->p_max, motor->p_max);
    LIMIT_MIN_MAX(v_des, -motor->v_max, motor->v_max);
    LIMIT_MIN_MAX(kp, 0.0f, motor->kp_max);
    LIMIT_MIN_MAX(kd, 0.0f, motor->kd_max);
    LIMIT_MIN_MAX(t_ff, -motor->t_max, motor->t_max);

    m.position_des = float_to_uint(p_des, -motor->p_max, motor->p_max, 16);
    m.velocity_des = float_to_uint(v_des, -motor->v_max, motor->v_max, 12);
    m.Kp = float_to_uint(kp, 0.0f, motor->kp_max, 12);
    m.Kd = float_to_uint(kd, 0.0f, motor->kd_max, 12);
    m.torque_des = float_to_uint(t_ff, -motor->t_max, motor->t_max, 12);

    motor->motor_can_instace->tx_buff[0] = (uint8_t)(m.position_des >> 8);
    motor->motor_can_instace->tx_buff[1] = (uint8_t)(m.position_des);
    motor->motor_can_instace->tx_buff[2] = (uint8_t)(m.velocity_des >> 4);
    motor->motor_can_instace->tx_buff[3] = (uint8_t)(((m.velocity_des & 0xF) << 4) | (m.Kp >> 8));
    motor->motor_can_instace->tx_buff[4] = (uint8_t)(m.Kp);
    motor->motor_can_instace->tx_buff[5] = (uint8_t)(m.Kd >> 4);
    motor->motor_can_instace->tx_buff[6] = (uint8_t)(((m.Kd & 0xF) << 4) | (m.torque_des >> 8));
    motor->motor_can_instace->tx_buff[7] = (uint8_t)(m.torque_des);
}

/**
 * @brief DM 电机控制任务。
 * @param argument DMMotorInstance 指针
 *
 * 启动阶段：
 *   1. 把 native_mode 统一到 1~4；
 *   2. 按模式设置 CAN 控制帧 ID（MIT=ESC_ID，POSVEL=0x100+ID 等）；
 *   3. 清错误，读回/切换 CTRL_MODE（不一致时写 flash）；
 *   4. POSVEL 下等首帧反馈后锁存当前位，MIT 直接进入控制循环。
 *
 * 运行阶段按 native_mode/control_mode 周期发送：
 *   - MIT + DM_CONTROL_TORQUE：p_des=v_des=Kp=Kd=0，t_ff=torque；
 *   - MIT + DM_CONTROL_REF：v_des=pid_ref，Kd=2；
 *   - POSVEL：p_des/v_des 两个 float。
 *
 * @note 周期为 DM_MOTOR_TASK_DELAY_MS；纯力矩超过
 *       DM_TORQUE_CMD_TIMEOUT_MS 未更新会自动置 0 力矩。
 */
void DMMotorTask(void const *argument)
{
    float  pid_ref, set;
    DMMotorInstance *motor = (DMMotorInstance *)argument;
    Motor_Control_Setting_s *setting = &motor->motor_settings;
    uint8_t tx_ret;
    uint8_t position_locked = 0;
    uint32_t last_enable_ms = 0;

    /* 旧代码用 native_mode=0 表示 MIT，这里统一成手册的 1~4，
     * 这样上电可以先读回/切换到目标模式，避免电机残留 POSVEL 模式时
     * MIT 控制帧无人接收。 */
    if (motor->native_mode < DM_NATIVE_MODE_MIT ||
        motor->native_mode > DM_NATIVE_MODE_POSCUR)
        motor->native_mode = DM_NATIVE_MODE_MIT;

    const uint8_t need_position_lock =
        (motor->native_mode == DM_NATIVE_MODE_POSVEL) ? 1 : 0;

    dm_diag_task_loop = 0;
    dm_diag_tx_ok = 0;
    dm_diag_tx_fail = 0;
    dm_diag_rx_cnt = 0;

    /*
     * 先设CAN ID: 原生模式所有命令(使能/归零/清错误)都需用模式对应的CAN ID
     *   电机靠ID低8位匹配, 高3位区分模式
     *   POSVEL→0x102, VEL→0x202, POSCUR→0x302
     */
    if (motor->native_mode >= DM_NATIVE_MODE_POSVEL)
    {
#ifdef FDCAN
        motor->motor_can_instace->txconf.Identifier = 0x100 * (motor->native_mode - 1) + motor->motor_can_instace->tx_id;
#else
        motor->motor_can_instace->txconf.StdId = 0x100 * (motor->native_mode - 1) + motor->motor_can_instace->tx_id;
#endif
    }
    else
    {
        /* MIT：控制帧 ID 就是 ESC_ID（不带偏移）。 */
#ifdef FDCAN
        motor->motor_can_instace->txconf.Identifier = motor->motor_can_instace->tx_id;
#else
        motor->motor_can_instace->txconf.StdId = motor->motor_can_instace->tx_id;
#endif
    }

    // 清错误
    DMMotorSetMode(DM_CMD_CLEAR_ERROR, motor);
    osDelay(1);

    /* 无论 MIT 还是 POSVEL，都先读回模式；不一致就切过去并存 flash。
     * 这样即使电机上次被设成 POSVEL，本次也能可靠地回到 MIT 纯力矩。 */
    DMMotorSwitchMode(motor, motor->native_mode);

    // 归零 (仅MIT模式需要, 原生模式使用绝对值编码器不需要)
    // 已禁用：保留达妙内部编码器零点，启动时不再把电机当前位置写为零点。
    // if (motor->native_mode == 0)
    // {
    //     DMMotorCaliEncoder(motor);
    //     osDelay(1);
    // }

   
   
    if (need_position_lock)
    {
        /* 用 reload_cnt 判断“真的收到过反馈”：daemon 的 temp_count 上电初值是
         * reload_count，会假装在线约 100ms；只等 temp_count==0 会在没收到任何
         * 反馈时就锁存 position=0，上电可能猛转。 */
        for (uint16_t w = 0; w < 500 && motor->motor_daemon->reload_cnt == 0; w++)
            osDelay(1);

        if (motor->motor_daemon->reload_cnt > 0)
        {
            motor->pid_ref = motor->measure.position;
            position_locked = 1;
        }
    }
   
   // 原生模式: 等第一帧反馈后, 把pid_ref设成当前真实位置, 避免上电猛转


    while (1)
    {
        dm_diag_task_loop++;
        /* Only this task owns the CAN TX buffer. Retry enable on a disabled MIT motor. */
        uint32_t now_ms = HAL_GetTick();
        if (motor->native_mode == DM_NATIVE_MODE_MIT && motor->stop_flag != MOTOR_STOP &&
            motor->measure.state == 0u && now_ms - last_enable_ms >= 100u) {
            last_enable_ms = now_ms;
            DMMotorSetMode(DM_CMD_MOTOR_MODE, motor);
        }

        // 检查是否有电机反馈
        if (motor->motor_daemon->temp_count > 0)
            dm_diag_rx_cnt++;

        // 1Hz 诊断打印
        if (dm_diag_task_loop % 500 == 0)
            SEGGER_RTT_printf(0, "DM loop:%u rx:%u tx_ok:%u tx_fail:%u\r\n",
                              dm_diag_task_loop, dm_diag_rx_cnt, dm_diag_tx_ok, dm_diag_tx_fail);

        /* POSVEL 上电后首帧反馈之前不要发位置帧：此时 measure.position 是
         * 旧值/0，直接做位置闭环可能让电机突然跑向 0。持续发使能，等收到
         * 首帧反馈后再锁存当前位置。 */
        if (need_position_lock && motor->motor_daemon->reload_cnt == 0)
        {
            position_locked = 0;
            DMMotorSetMode(DM_CMD_MOTOR_MODE, motor);
            osDelay(DM_MOTOR_TASK_DELAY_MS);
            continue;
        }

        if (need_position_lock && !position_locked)
        {
            motor->pid_ref = motor->measure.position;
            position_locked = 1;
        }

        pid_ref = motor->pid_ref;

        set = pid_ref;
        if (setting->motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
            set *= -1;

        if (motor->native_mode == DM_NATIVE_MODE_POSVEL)
        {
            float p_cmd;
            float v_cmd;

            LIMIT_MIN_MAX(set, -motor->p_max, motor->p_max);

            if (motor->stop_flag == MOTOR_STOP)
            {
                /* POSVEL 下不能发全 0 帧(会被解释为“回零”)，停止时保持当前位置。 */
                p_cmd = motor->measure.position;
                v_cmd = 0.0f;
            }
            else
            {
                p_cmd = set;
                v_cmd = motor->posvel_vel_limit;
            }

            memcpy(&motor->motor_can_instace->tx_buff[0], &p_cmd, 4);
            memcpy(&motor->motor_can_instace->tx_buff[4], &v_cmd, 4);
        }
        else if (motor->native_mode == DM_NATIVE_MODE_MIT &&
                 motor->control_mode == DM_CONTROL_TORQUE)
        {
            /* MIT 纯力矩：p_des=v_des=Kp=Kd=0，只发 t_ff。
             * 应用层的串级 PID 已经把目标角度换算成力矩。 */
            float torque = motor->torque_ref;
            if ((DWT_GetTimeline_ms() - motor->torque_cmd_ms) > DM_TORQUE_CMD_TIMEOUT_MS)
                torque = 0.0f; /* 上层任务卡死/停止调用时自动卸载 */
            if (setting->motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
                torque *= -1.0f;
            DMMotorFillMITFrame(motor, 0.0f, 0.0f, 0.0f, 0.0f, torque);
        }
        else
        {
            /* MIT 速度模式（旧逻辑）：v_des=pid_ref，Kd=2 提供阻尼。 */
            LIMIT_MIN_MAX(set, -motor->v_max, motor->v_max);
            DMMotorFillMITFrame(motor, 0.0f, set, 0.0f, 2.0f, 0.0f);
        }

        /* MIT 下“停止”不能 memset 全 0：MIT 是线性映射，全 0 帧对应
         * p=-P_MAX、v=-V_MAX、t=-T_MAX，会把 -10Nm 当力矩发出去。
         * 这里显式发物理 0 的 MIT 帧（p=v=Kp=Kd=t=0）。 */
        if (motor->native_mode != DM_NATIVE_MODE_POSVEL && motor->stop_flag == MOTOR_STOP)
            DMMotorFillMITFrame(motor, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        // // ★ 硬编码测试帧：vel=10, Kd=0.5, 和上位机完全一致
        // motor->motor_can_instace->tx_buff[0] = 0x7F;
        // motor->motor_can_instace->tx_buff[1] = 0xFF;
        // motor->motor_can_instace->tx_buff[2] = 0x86;
        // motor->motor_can_instace->tx_buff[3] = 0x50;
        // motor->motor_can_instace->tx_buff[4] = 0x00;
        // motor->motor_can_instace->tx_buff[5] = 0x19;
        // motor->motor_can_instace->tx_buff[6] = 0x97;
        // motor->motor_can_instace->tx_buff[7] = 0xFF;
        // 诊断抓取 — Ozone直接看
        diag_pid_ref    = (motor->control_mode == DM_CONTROL_TORQUE)
                              ? motor->torque_ref : pid_ref;
        diag_native_mode = motor->native_mode;
#ifdef FDCAN
        diag_can_id     = motor->motor_can_instace->txconf.Identifier;
#else
        diag_can_id     = motor->motor_can_instace->txconf.StdId;
#endif
        memcpy((void*)diag_tx_buf32, motor->motor_can_instace->tx_buff, 8);

        tx_ret = CANTransmit(motor->motor_can_instace, 1);
        if (tx_ret)
            dm_diag_tx_ok++;
        else
            dm_diag_tx_fail++;

        osDelay(DM_MOTOR_TASK_DELAY_MS);
    }
}
void DMMotorControlInit()
{
    if (!idx)
        return;
    if (idx >= 1) {
        osThreadDef(dm0, DMMotorTask, osPriorityNormal, 0, 256);
        dm_task_handle[0] = osThreadCreate(osThread(dm0), dm_motor_instance[0]);
    }
    if (idx >= 2) {
        osThreadDef(dm1, DMMotorTask, osPriorityNormal, 0, 256);
        dm_task_handle[1] = osThreadCreate(osThread(dm1), dm_motor_instance[1]);
    }
    if (idx >= 3) {
        osThreadDef(dm2, DMMotorTask, osPriorityNormal, 0, 256);
        dm_task_handle[2] = osThreadCreate(osThread(dm2), dm_motor_instance[2]);
    }
    if (idx >= 4) {
        osThreadDef(dm3, DMMotorTask, osPriorityNormal, 0, 256);
        dm_task_handle[3] = osThreadCreate(osThread(dm3), dm_motor_instance[3]);
    }
}
