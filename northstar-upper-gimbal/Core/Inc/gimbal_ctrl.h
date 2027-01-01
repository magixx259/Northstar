#ifndef STM32_PLAY_GIMBAL_CTRL_H
#define STM32_PLAY_GIMBAL_CTRL_H

#include "dm_motor.h"
#include "main.h"
#include "rc_dbus.h"
#include "robot_mode.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Yaw 达妙电机 (CAN1, ESC_ID=6, MST_ID=0, MIT 模式；实机 Flash 量程 PMAX=12.5, VMAX=30, TMAX=20) */
#define YAW_ESC_ID            6U
#define YAW_MST_ID            DM_MST_ID
#define YAW_TX_BUFFER         FDCAN_TX_BUFFER2
#define YAW_FORWARD_RAW       43707
#define YAW_PMAX              12.5f
#define YAW_VMAX              30.0f
#define YAW_TMAX              20.0f

/* Pitch 达妙 DM-J4310-2EC (MIT 模式；实机 Flash 量程 PMAX=12.5, VMAX=30, TMAX=10)
 * Northstar 上板 CAN1 实测反馈 ID=0x013；猎隼哨兵 CAN2 反馈 ID=0x000 */
#define PITCH_ESC_ID          3U
#ifdef MC02_NORTHSTAR_UPPER
#define PITCH_MST_ID          0x013U
#else
#define PITCH_MST_ID          DM_MST_ID
#endif
#define PITCH_TX_BUFFER       FDCAN_TX_BUFFER0
#define PITCH_PMAX            12.5f
#define PITCH_VMAX            30.0f
#define PITCH_TMAX            10.0f

/* 实测水平为零，保留标定轨迹的原机械中心 */
#ifdef MC02_NORTHSTAR_UPPER
/* Northstar 上板 Pitch (0x003/0x013) 水平零位:
 *   2027-01-02 更换电机与云台之间的 3D 打印转接件后重标: 底盘放平, SAFE 挡,
 *   编码器 pos_raw=29288 时 IMU 对地俯仰为低头 6.65 deg, 反推水平 0 位
 *   pos_raw≈28984, single_turn_raw_rad=-1.443404 rad。烧录后编码器角与 IMU 差 0.27 deg。
 *   基准为上板 BMI088 对地角 (未做安装角标定), 不是水平仪。
 *   旧值 (2027-01-01, 旧转接件): pos_raw=28623, -1.581025 rad; 当时低头下压
 *   pos_raw=29691 对应 +23.34 deg, 由此定 motor_sign=-1.0f。
 *   PITCH_CAL_CENTER_* 与软限位都相对零位, 换转接件不用改。 */
#define PITCH_ENC_ZERO_RAD    (-1.443404f)
#define PITCH_CAL_CENTER_RAD  (-0.1797976f)
#define PITCH_CAL_CENTER_DEG  (-10.301646f)
#else
#define PITCH_ENC_ZERO_RAD    0.897802353f
#define PITCH_CAL_CENTER_RAD  (PITCH_ENC_ZERO_RAD - 1.0776f)
#define PITCH_CAL_CENTER_DEG  (PITCH_CAL_CENTER_RAD * 57.295779513f)
#endif

enum {
    PITCH_OFF      = DM_PHASE_OFF,
    PITCH_ENABLING = DM_PHASE_ENABLING,
    PITCH_RUNNING  = DM_PHASE_RUNNING
};

enum {
    YAW_OFF      = DM_PHASE_OFF,
    YAW_ENABLING = DM_PHASE_ENABLING,
    YAW_RUNNING  = DM_PHASE_RUNNING
};

enum { CRUISE_OFF, CRUISE_TRACKING, CRUISE_HOLD, CRUISE_SWEEP };

#define GIMBAL_FEEDBACK_MS      DM_FEEDBACK_MS
#define GIMBAL_ENABLE_MS        DM_ENABLE_MS
#define GIMBAL_STATUS_MS        DM_STATUS_MS
#define GIMBAL_READY_FRAMES     DM_READY_FRAMES
#define GIMBAL_FF_TAU_S         0.035f
#define GIMBAL_YAW_WORLD_KP     16.0f
#define GIMBAL_FRICTION_RADS    0.60f
#define GIMBAL_MOTION_FF_RATIO  0.25f

#ifdef MC02_GIMBAL_CALIBRATION
extern float calibration_pitch_deg, calibration_pitch_rads;
extern float calibration_yaw_deg, calibration_yaw_rads;
#endif

typedef struct {
    /* 运行时安全开关 */
    uint8_t  pitch_output_enable;
    uint8_t  yaw_world_stab_enable;

    float    pitch_motor_sign;      /* +1.0f 或 -1.0f：电机正力矩抬头为 +1 */

    /* Pitch 编码器零位 (水平=0 deg) 与软件限位 (deg, 相对水平，抬头为正) */
    float    pitch_enc_zero_rad;
    float    pitch_min_deg;
    float    pitch_max_deg;
    float    pitch_stick_dps;       /* 右杆满偏俯仰角速度 (deg/s) */

    /* Pitch 双环自稳与重力前馈参数 */
    float    pitch_ang_kp;          /* 外环角度 -> 目标角速度 (rad/s per rad) */
    float    pitch_vel_kp;          /* 内环角速度比例 (Nm per rad/s) */
    float    pitch_vel_ki;          /* 内环角速度积分 (Nm per rad) */
    float    pitch_vel_imax;        /* 内环积分限幅 (Nm) */
    float    pitch_mit_kd;          /* 达妙 20kHz 硬件 MIT 阻尼 Kd */
    float    pitch_gravity_ff;      /* 重力前馈系数 Kg*cos(theta + phase) (Nm) */
    float    pitch_gravity_phase;   /* 重心相对水平偏移角 (rad) */
    float    pitch_torque_max;      /* 软限幅力矩 (Nm) */
    float    pitch_vis_vel_ff_gain; /* 视觉速度前馈缩放增益 (默认 1.0) */

    /* Yaw 世界角外环与电机速度内环参数（统一配置源） */
    float    yaw_world_kp;          /* 外环世界航向角 P (rad/s per rad) */
    float    yaw_stick_dps;         /* 右杆满偏偏航角速度 (deg/s) */
    float    yaw_chassis_ff_gain;   /* 底盘自转角速度前馈系数 (0..1) */
    float    yaw_vel_kp;            /* 内环角速度残差比例 (Nm per rad/s) */
    float    yaw_vel_ki;            /* 内环角速度残差积分 (Nm per rad) */
    float    yaw_vel_imax;          /* 内环积分限幅 (Nm) */
    float    yaw_torque_max;        /* 软限幅力矩 (Nm) */
    float    yaw_vis_vel_ff_gain;   /* 视觉速度前馈缩放增益 (默认 1.0) */

    /* 输出轴等效惯量、滑动摩擦和黏性阻尼 */
    float    yaw_inertia_kgm2;
    float    yaw_friction_nm;
    float    yaw_viscous_nms;
    float    pitch_inertia_kgm2;
    float    pitch_friction_nm;
    float    pitch_viscous_nms;

    /* 手动挡俯仰杆模式：1 = 杆位置对应对地俯仰角（CH3 为不回中的油门杆），
     * 0 = 杆偏量对应俯仰角速度 pitch_stick_dps（回中杆用） */
    uint8_t  pitch_stick_absolute;
} gimbal_cfg_t;

typedef struct {
    /* 达妙双轴统一底层电机状态 */
    dm_motor_t yaw_motor;
    dm_motor_t pitch_motor;

    /* Pitch 电机状态镜像（保持诊断结构清晰） */
    uint32_t pitch_rx_frames;
    uint32_t pitch_bad_frames;
    uint32_t pitch_tx_errors;
    uint32_t pitch_last_status_ms;
    uint8_t  pitch_online;
    uint8_t  pitch_checked;         /* 5 = 全部寄存器校验通过 */
    uint8_t  pitch_motor_state;     /* 0=失能, 1=使能, >1=故障 */
    uint8_t  pitch_phase;           /* 0=OFF, 1=ENABLING, 2=RUNNING */
    float    pitch_pmax;
    float    pitch_vmax;
    float    pitch_tmax;
    float    pitch_enc_raw_rad;     /* 电机状态帧的单圈位置 */
    float    pitch_enc_deg;         /* 相对水平零位的编码器角度 (deg) */
    float    pitch_motor_vel;       /* 电机角速度 (rad/s) */
    float    pitch_motor_torque;    /* 电机反馈力矩 (Nm) */

    /* Pitch 控制状态 */
    float    pitch_world_target_deg;
    float    pitch_target_deg;
    float    pitch_vel_ref;
    float    pitch_torque_cmd;
    float    pitch_integral;

    /* Yaw 编码器与控制状态 */
    uint32_t yaw_angle_frames;
    float    yaw_rel_deg;           /* 相对底盘正前方的角度 (deg, [-180, 180]) */
    float    yaw_wrap_offset_rad;
    float    yaw_hold_deg;          /* 编码器系保持角 (deg) */
    float    yaw_world_hold_deg;    /* 世界系保持角 (deg) */
    float    yaw_world_ref_rads;    /* 外环世界系目标角速度 (rad/s) */
    uint8_t  yaw_world_rate_valid;
    float    yaw_ref_rads;          /* 相对底盘目标角速度 (rad/s) */
    float    yaw_torque_cmd;        /* 软件 MIT 前馈力矩 (Nm) */
    float    yaw_integral;          /* 内环速度残差积分 (Nm) */
    float    yaw_world_integral;    /* 外环世界角积分 (rad/s) */
    float    yaw_chassis_omega_lpf; /* 时延对齐滑移补偿后的底盘自转角速度估计 (rad/s) */
    const char *yaw_last_stop;
    uint32_t yaw_stop_ms;

    /* 双轴动力学前馈与巡航状态 */
    float    yaw_accel_ref;
    float    pitch_accel_ref;
    float    yaw_motion_ff_nm;
    float    pitch_motion_ff_nm;
    float    pitch_gravity_nm;
    uint8_t  cruise_phase;
    uint32_t cruise_phase_ms;
} gimbal_diag_t;

extern volatile gimbal_cfg_t  g_gimbal_cfg;
extern volatile gimbal_diag_t g_gimbal_diag;

void Gimbal_Init(void);
void Gimbal_ResetYawWorldIntegral(void);

/* CAN1 Yaw 接收与状态机 */
void Gimbal_CheckYawTimeout(uint32_t now_ms, int bus_off);
int  Gimbal_OnYawCanRx(const uint8_t data[8], uint32_t now_ms);
int  Gimbal_EvalYawState(uint32_t now_ms,
                         int bus_off,
                         int was_active);

/* CAN2 Pitch + 双摩擦轮接收分发与状态机 */
void Gimbal_PollCan2Rx(FDCAN_HandleTypeDef *can2, uint32_t now_ms);
int  Gimbal_IsPitchReadyForVision(uint32_t now_ms, const FDCAN_HandleTypeDef *can2);

/* Pitch 控制律 + 双轴协同巡航状态机 (1000 Hz, CAN2) */
void Gimbal_Update(FDCAN_HandleTypeDef *can2,
                   uint32_t now_ms,
                   const rc_dbus_state_t *rc,
                   robot_mode_t rmode,
                   int chassis_drive_active);

/* Yaw 控制律 (1000 Hz, CAN1) */
void Gimbal_UpdateYaw(FDCAN_HandleTypeDef *can1,
                      uint32_t now_ms,
                      int bus_off,
                      const rc_dbus_state_t *rc,
                      robot_mode_t rmode,
                      int chassis_active,
                      int is_autotune,
                      float autotune_target_yaw_rad,
                      float chassis_omega_kin_rads,
                      int chassis_wheels_online,
                      uint32_t chassis_stable_ms);

#ifdef __cplusplus
}
#endif

#endif /* STM32_PLAY_GIMBAL_CTRL_H */
