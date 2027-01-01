#ifndef NORTHSTAR_NS_GIMBAL_YAW_H_
#define NORTHSTAR_NS_GIMBAL_YAW_H_

#include "northstar/ns_rs485_rt.h"
#include "northstar/ns_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Northstar Lower-Board Yaw Gimbal Controller (FDCAN1, DM-J4310-2EC)
 * Verified Northstar bus IDs: Control 0x008, Feedback 0x018.
 * Control architecture ported directly from Falcon_sentry gimbal_ctrl.c + dm_motor.c:
 *   - Outer loop: Head HI14R3 calibrated world yaw (Kp=16, Ki=0.8, Kd=0.18)
 *   - Chassis decoupling: Lower chassis yaw rate feedforward (4 ms LPF)
 *   - Dynamics FF: J*a_world + b*v_rel + fc*sat(v_rel/0.60), capped at 25% t_lim
 *   - Inner loop: residual velocity PI (Kp=0.77, Ki=16.0, imax=1.0)
 *   - 20 kHz hardware MIT: Kp=0, v_des=yaw_ref_rads, Kd=1.45, t_ff=torque_cmd
 *   Velocity loop and inertia FF (J=0.030) rescaled for the heavier Northstar head,
 *   see ns_gimbal_yaw_init(). The head yaw comes from the Upper's ext_imu_state,
 *   which the Upper BMI088 fills while the HI14R3 is silent.
 */

#define NS_YAW_ESC_ID            0x008U
#define NS_YAW_MST_ID            0x018U

/* Default DM-J4310-2EC Flash MIT ranges (auto-updated if RID 0x15/16/17 reply arrives) */
#define NS_YAW_DEFAULT_PMAX      12.5f
#define NS_YAW_DEFAULT_VMAX      30.0f
#define NS_YAW_DEFAULT_TMAX      10.0f

/* Mechanical forward raw zero on Northstar 0x008 Yaw motor (measured 2027-01-01):
 *   0 deg forward = 34071 (0x8517), left (CCW) turn increases raw (+1708 = +37.3 deg). */
#define NS_YAW_FORWARD_RAW       34071

#define NS_YAW_FEEDBACK_MS       150U
#define NS_YAW_ENABLE_MS         100U
#define NS_YAW_STATUS_MS         20U

typedef enum {
    NS_YAW_PHASE_OFF      = 0U,
    NS_YAW_PHASE_ENABLING = 1U,
    NS_YAW_PHASE_RUNNING  = 2U
} ns_yaw_phase_t;

typedef struct {
    float    world_kp;
    float    world_ki;
    float    world_kd;
    float    stick_dps;
    float    chassis_ff_gain;
    float    vel_kp;
    float    vel_ki;
    float    vel_imax;
    float    mit_kd;
    float    torque_max;
    float    inertia_kgm2;
    float    friction_nm;
    float    viscous_nms;
    int32_t  forward_raw;
} ns_gimbal_yaw_cfg_t;

typedef struct {
    ns_gimbal_yaw_cfg_t cfg;

    /* DM-J4310 motor state */
    uint32_t rx_frames;
    uint32_t bad_frames;
    uint32_t status_ms;
    uint32_t start_ms;
    uint32_t tx_ms;
    uint32_t disable_ms;
    uint32_t control_ms;
    uint16_t pos_raw;
    uint16_t prev_pos_raw;
    uint16_t vel_raw;
    uint16_t torque_raw;
    uint8_t  mos_temp;
    uint8_t  coil_temp;
    uint8_t  motor_state;
    uint8_t  phase;
    uint8_t  disable_req;
    uint8_t  reg_step;       /* 0..2: optional startup read of PMAX/VMAX/TMAX; 3=done */
    bool     status_seen;
    bool     online;
    bool     ok;
    float    pmax;
    float    vmax;
    float    tmax;
    float    speed_rads;
    float    torque_nm;

    /* Relative angle & controller states */
    uint32_t angle_frames;
    float    wrap_offset_rad;
    float    yaw_rel_rad;
    float    world_hold_rad;
    float    world_integral;
    float    world_ref_rads;
    float    vel_integral;
    float    ref_rads;
    float    torque_cmd_nm;
    float    accel_ref_rads2;
    float    motion_ff_nm;
    float    chassis_omega_lpf;
    float    ff_rate_lpf;
    uint8_t  ff_mode;
    uint8_t  prev_cmd_mode;
    bool     moving;
} ns_gimbal_yaw_t;

typedef struct {
    uint32_t             now_ms;
    bool                 bus_off;
    bool                 allow_enable;
    bool                 upper_online;
    ns_robot_mode_t      robot_mode;
    int16_t              rc_yaw_stick;      /* -660..+660 */
    float                chassis_omega_rads;/* Lower chassis IMU yaw rate (rad/s, CCW+) */
    bool                 chassis_stationary;
    ns_rs485_slave_msg_t upper;             /* Latest Upper MC02 status/targets */
} ns_gimbal_yaw_in_t;

void ns_gimbal_yaw_init(ns_gimbal_yaw_t *y);

/* Feed CAN1 frame with ID 0x018; returns true if accepted. */
bool ns_gimbal_yaw_on_can_rx(ns_gimbal_yaw_t *y,
                             const uint8_t data[8],
                             uint32_t now_ms);

/* Step Yaw state machine & 500 Hz control law.
 * Returns true if `out_tx` holds a CAN1 frame to transmit (`0x008` or `0x7FF`). */
bool ns_gimbal_yaw_step(ns_gimbal_yaw_t *y,
                        const ns_gimbal_yaw_in_t *in,
                        ns_can_frame_t *out_tx);

#ifdef __cplusplus
}
#endif

#endif /* NORTHSTAR_NS_GIMBAL_YAW_H_ */
