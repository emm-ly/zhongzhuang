#ifndef CHASSIS_POWER_CONFIG_H
#define CHASSIS_POWER_CONFIG_H

/* Shared four-C620 branch model, in rotor units. K1/K2/idle are provisional
 * values from the former control firmware. Replace with a four-drive calibration.
 * Names and units match the measurement project's report.boardDefines. */
#define SHARED_POWER_KT                0.01562f  /* rotor N*m/A */
#define SHARED_POWER_K1                0.005f    /* W/(rad/s) */
#define SHARED_POWER_K2                800.0f    /* W/(N*m)^2; zero is supported */
#define SHARED_POWER_IDLE_W            5.0f      /* K3, one intercept for the whole branch */
#define SHARED_POWER_METER_ZERO_W      0.0f      /* subtract from CAN3 power, as in the fit */

/* Mechanical ratios are used only by the wheel-speed kinematics. */
#define POWER_LF_GEAR_RATIO            20.3175f
#define POWER_RF_GEAR_RATIO            20.3175f
#define POWER_RB_GEAR_RATIO            20.3175f
#define POWER_LB_GEAR_RATIO            20.3175f
#define POWER_C620_A_PER_COUNT         (20.0f / 16384.0f)
#define POWER_WHEEL_RADIUS_M           0.0769f  // 半径
#define POWER_STEER_GEAR_RATIO         1.0f   /* 舵向运动学专用，DM反馈轴/舵轮方位 */

#define POWER_LOCAL_LIMIT_W            45.0f
#define POWER_MARGIN_W                 4.0f
#define POWER_FEEDBACK_KP              0.45f
#define POWER_FEEDBACK_KI              0.8f
#define POWER_TRIP_RATIO               1.25f
#define POWER_RELEASE_RATIO            0.90f
#define POWER_BUFFER_TARGET_J          30.0f
#define POWER_BUFFER_RECOVERY_S        2.0f
#define POWER_METER_TIMEOUT_MS         120u
#define POWER_COMMAND_TIMEOUT_MS       15u

#endif
