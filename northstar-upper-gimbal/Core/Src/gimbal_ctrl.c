#include "gimbal_ctrl.h"
#include "autotune_bridge.h"
#include "ext_imu.h"
#include "friction_ctrl.h"
#include "radar_comm.h"
#include "telemetry_details.h"
#include "vision_comm.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

static const float GIMBAL_DEG2RAD       = 0.0174532925f;
static const float GIMBAL_RAD2DEG       = 57.295779513f;
static const float PITCH_FRICTION_RADS  = 0.28f;

/* 时延对齐二阶低通底盘滑移观测器：实测 HI14R3 相对达妙编码器滞后 14~18 ms。
 * 仅在底盘轮子确实自转时启用，并用二阶 150 ms 低通将 6.25 Hz 结构扭转衰减 >30 dB，
 * 避免静止转云台或结构弹性扭转被误判为底盘自转从而形成正反馈抖动 */
#define YAW_OBS_HIST_LEN      20U
#define YAW_OBS_IMU_DELAY_MS  16U
#define YAW_OBS_KIN_DELAY_MS  12U /* 对齐 4 ms 低通后的四轮正运动学角速度 (16 - 4 = 12 ms) */
#define YAW_CH_KIN_LPF_S      0.004f
#define YAW_OBS_TAU_S         0.150f
#define YAW_OBS_ACTIVE_RADS   0.35f
#define YAW_OBS_DECAY_TAU_S   0.050f
#define YAW_OBS_SLIP_DEC_MAX  0.80f /* 允许最多 80% 打滑降速修正 */
#define YAW_OBS_SLIP_INC_MAX  0.25f /* 允许最多 25% 轮径标定增速修正 */

volatile gimbal_cfg_t g_gimbal_cfg = {
    .pitch_output_enable   = 1U,
    .yaw_world_stab_enable = 1U,

    .pitch_motor_sign      = -1.0f,  /* 实测低头时编码器正增 -> 抬头为负力矩 */

    .pitch_enc_zero_rad    = PITCH_ENC_ZERO_RAD,
    .pitch_min_deg         = PITCH_CAL_CENTER_DEG - 20.4f,
    .pitch_max_deg         = 17.0f,  /* 抬头软限位 +17°（相对水平，机械止点仍有余量） */
    .pitch_stick_dps       = 180.0f,
    .pitch_stick_absolute  = 1U,     /* CH3 是不回中的油门杆：杆位置对应俯仰角 */

    .pitch_ang_kp          = 17.0f,
    .pitch_vel_kp          = 0.48f,
    .pitch_vel_ki          = 3.0f,
    .pitch_vel_imax        = 1.5f,
    .pitch_mit_kd          = 0.75f,
    .pitch_gravity_ff      = 0.265f,
    .pitch_gravity_phase   = -0.435998355f - PITCH_CAL_CENTER_RAD,
    .pitch_torque_max      = 3.8f,
    .pitch_vis_vel_ff_gain = 1.0f,

    .yaw_world_kp          = GIMBAL_YAW_WORLD_KP,
    .yaw_stick_dps         = 235.0f,
    .yaw_chassis_ff_gain   = 1.00f,
    .yaw_vel_kp            = 0.32f,
    .yaw_vel_ki            = 8.0f,
    .yaw_vel_imax          = 1.0f,
    .yaw_torque_max        = 4.5f,
    .yaw_vis_vel_ff_gain   = 1.0f,

    .yaw_inertia_kgm2      = 0.0127170544f,
    .yaw_friction_nm       = 0.270447529f,
    .yaw_viscous_nms       = 0.069239715f,
    .pitch_inertia_kgm2    = 0.00747846253f,
    .pitch_friction_nm     = 0.16f,
    .pitch_viscous_nms     = 0.0236223893f,
};

volatile gimbal_diag_t g_gimbal_diag;

static struct {
    uint8_t      bus_off;
    uint8_t      auto_level;
    uint8_t      prev_vis_mode;
    uint8_t      prev_vis_motion;
    float        cruise_entry_deg;
    float        cruise_offset_deg;
    float        enc_vel_lpf;
    float        ff_rate_lpf;
    float        stick_abs_lpf;    /* 俯仰杆绝对位置模式：滤波后的目标对地角 (deg) */
    robot_mode_t ff_mode;
} p_ctx;

static struct {
    uint8_t      moving;
    uint8_t      prev_vis_mode;
    uint8_t      prev_vis_trk;
    uint8_t      prev_vis_motion;
    uint8_t      prev_radar_mode;
    uint8_t      prev_radar_patrol;
    uint16_t     prev_pos_raw;
    float        ff_rate_lpf;
    robot_mode_t ff_mode;
    float        ch_kin_lpf;
    float        ch_slip_s1;
    float        ch_slip_bias;
    float        obs_ym_hist[YAW_OBS_HIST_LEN];
    float        obs_kin_hist[YAW_OBS_HIST_LEN];
    uint32_t     obs_last_ms;
    uint8_t      obs_hist_idx;
    uint8_t      obs_hist_count;
} y_ctx;

static void reset_yaw_chassis_observer(void)
{
    y_ctx.ch_kin_lpf     = 0.0f;
    y_ctx.ch_slip_s1     = 0.0f;
    y_ctx.ch_slip_bias   = 0.0f;
    y_ctx.obs_last_ms    = 0U;
    y_ctx.obs_hist_idx   = 0U;
    y_ctx.obs_hist_count = 0U;
    g_gimbal_diag.yaw_chassis_omega_lpf = 0.0f;
}

static float clampf(float v, float lo, float hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

static float clampf_sym(float v, float lim)
{
    if (v > lim) { return lim; }
    if (v < -lim) { return -lim; }
    return v;
}

static float wrap_rad(float a)
{
    const float pi = 3.14159265359f;
    const float two_pi = 6.28318530718f;
    while (a > pi)  { a -= two_pi; }
    while (a < -pi) { a += two_pi; }
    return a;
}

static float wrap_deg(float a)
{
    while (a > 180.0f)  { a -= 360.0f; }
    while (a < -180.0f) { a += 360.0f; }
    return a;
}

static void sync_pitch_diag(void)
{
    const dm_motor_t *pm = (const dm_motor_t *)&g_gimbal_diag.pitch_motor;
    g_gimbal_diag.pitch_rx_frames      = pm->rx_frames;
    g_gimbal_diag.pitch_bad_frames     = pm->bad_frames;
    g_gimbal_diag.pitch_tx_errors      = pm->tx_errors;
    g_gimbal_diag.pitch_last_status_ms = pm->status_ms;
    g_gimbal_diag.pitch_online         = pm->online;
    g_gimbal_diag.pitch_checked        = pm->checked;
    g_gimbal_diag.pitch_motor_state    = pm->motor_state;
    g_gimbal_diag.pitch_phase          = pm->phase;
    g_gimbal_diag.pitch_pmax           = pm->pmax;
    g_gimbal_diag.pitch_vmax           = pm->vmax;
    g_gimbal_diag.pitch_tmax           = pm->tmax;
    g_gimbal_diag.pitch_motor_vel      = pm->speed;
    g_gimbal_diag.pitch_motor_torque   = pm->torque;
}

void Gimbal_Init(void)
{
    memset((void *)&g_gimbal_diag, 0, sizeof(g_gimbal_diag));
    memset(&p_ctx, 0, sizeof(p_ctx));
    memset(&y_ctx, 0, sizeof(y_ctx));
    DM_Motor_Init((dm_motor_t *)&g_gimbal_diag.yaw_motor, YAW_ESC_ID, YAW_TX_BUFFER, 0U,
                  YAW_PMAX, YAW_VMAX, YAW_TMAX);
#ifdef MC02_NORTHSTAR_UPPER
    DM_Motor_Init((dm_motor_t *)&g_gimbal_diag.pitch_motor, PITCH_ESC_ID, PITCH_TX_BUFFER, 0U,
                  PITCH_PMAX, PITCH_VMAX, PITCH_TMAX);
#else
    DM_Motor_Init((dm_motor_t *)&g_gimbal_diag.pitch_motor, PITCH_ESC_ID, PITCH_TX_BUFFER, 1U,
                  PITCH_PMAX, PITCH_VMAX, PITCH_TMAX);
#endif
    g_gimbal_diag.yaw_last_stop = "NONE";
    sync_pitch_diag();
}

void Gimbal_ResetYawWorldIntegral(void)
{
    g_gimbal_diag.yaw_world_integral = 0.0f;
}

void Gimbal_CheckYawTimeout(uint32_t now_ms, int bus_off)
{
    DM_Motor_CheckTimeout((dm_motor_t *)&g_gimbal_diag.yaw_motor, now_ms, bus_off);
}

int Gimbal_OnYawCanRx(const uint8_t data[8], uint32_t now_ms)
{
    dm_motor_t *ym = (dm_motor_t *)&g_gimbal_diag.yaw_motor;
    uint8_t is_mit = 0U;
    int valid = DM_Motor_OnRxFrame(ym, data, now_ms, &is_mit);
    if (!valid) {
        ++g_v4_details.bus[0].rx_errors;
        return 0;
    }
    if (is_mit) {
        g_v4_details.yaw.pos_raw    = ym->pos_raw;
        g_v4_details.yaw.vel_raw    = ym->vel_raw;
        g_v4_details.yaw.torque_raw = ym->torque_raw;
        if (ym->pmax > 0.0f) {
            float scale = 2.0f * ym->pmax / 65535.0f;
            int delta   = (int)ym->pos_raw - (int)y_ctx.prev_pos_raw;
            if (g_gimbal_diag.yaw_angle_frames && abs(delta) > 32767) {
                g_gimbal_diag.yaw_wrap_offset_rad = wrap_rad(
                    g_gimbal_diag.yaw_wrap_offset_rad +
                    (delta < 0 ? 2.0f : -2.0f) * ym->pmax);
            }
            g_gimbal_diag.yaw_rel_deg = wrap_rad(
                (float)((int32_t)ym->pos_raw - YAW_FORWARD_RAW) * scale +
                g_gimbal_diag.yaw_wrap_offset_rad) * GIMBAL_RAD2DEG;
            g_gimbal_diag.yaw_angle_frames++;
        }
        y_ctx.prev_pos_raw = ym->pos_raw;
    }
    return 1;
}

int Gimbal_EvalYawState(uint32_t now_ms,
                        int bus_off,
                        int was_active)
{
    dm_motor_t *ym = (dm_motor_t *)&g_gimbal_diag.yaw_motor;
    int just_enabled = 0;
    int ok = DM_Motor_EvalState(ym, now_ms, &just_enabled);

    if (just_enabled) {
        g_gimbal_diag.yaw_hold_deg       = g_gimbal_diag.yaw_rel_deg;
        g_gimbal_diag.yaw_world_hold_deg = ext_imu_state.online ? ext_imu_state.yaw_deg : 0.0f;
        g_gimbal_diag.yaw_integral       = 0.0f;
        g_gimbal_diag.yaw_world_integral = 0.0f;
        y_ctx.prev_vis_mode              = 0U;
        y_ctx.prev_vis_trk               = 0U;
        y_ctx.prev_vis_motion            = 0U;
        y_ctx.prev_radar_mode            = 0U;
        y_ctx.prev_radar_patrol          = 0U;
        reset_yaw_chassis_observer();
    }
    if (!ok && was_active) {
        g_gimbal_diag.yaw_stop_ms = now_ms;
        if (bus_off) {
            g_gimbal_diag.yaw_last_stop = "CAN1";
        } else if (!ym->status_seen) {
            g_gimbal_diag.yaw_last_stop = "STATUS_RX";
        } else if (ym->motor_state > 1U) {
            g_gimbal_diag.yaw_last_stop = "MOTOR";
        } else if (ym->phase == DM_PHASE_ENABLING) {
            g_gimbal_diag.yaw_last_stop = "ENABLE";
        } else {
            g_gimbal_diag.yaw_last_stop = "DISABLED";
        }
    }
    return ok;
}

void Gimbal_PollCan2Rx(FDCAN_HandleTypeDef *can2, uint32_t now_ms)
{
    dm_motor_t *pm = (dm_motor_t *)&g_gimbal_diag.pitch_motor;
    p_ctx.bus_off = (uint8_t)((can2->Instance->PSR & FDCAN_PSR_BO) ||
                              (can2->Instance->CCCR & FDCAN_CCCR_INIT));
    DM_Motor_CheckTimeout(pm, now_ms, p_ctx.bus_off);
    if (can2->Instance->CCCR & FDCAN_CCCR_INIT) {
        HAL_FDCAN_AbortTxRequest(can2, PITCH_TX_BUFFER | FRIC_TX_BUFFER);
        CLEAR_BIT(can2->Instance->CCCR, FDCAN_CCCR_INIT);
    }
    if (p_ctx.bus_off) {
        sync_pitch_diag();
        return;
    }
    if (can2->Instance->IR & FDCAN_IR_RF0L) {
        can2->Instance->IR = FDCAN_IR_RF0L;
        ++g_v4_details.bus[1].lost;
    }

    for (unsigned n = 0; n < 16U && HAL_FDCAN_GetRxFifoFillLevel(can2, FDCAN_RX_FIFO0); ++n) {
        FDCAN_RxHeaderTypeDef rx;
        uint8_t data[64];
        if (HAL_FDCAN_GetRxMessage(can2, FDCAN_RX_FIFO0, &rx, data) != HAL_OK) {
            ++g_v4_details.bus[1].rx_errors;
            break;
        }
        ++g_v4_details.bus[1].rx_count;
        if (rx.IdType != FDCAN_STANDARD_ID || rx.RxFrameType != FDCAN_DATA_FRAME ||
            rx.FDFormat != FDCAN_CLASSIC_CAN || rx.DataLength != FDCAN_DLC_BYTES_8) {
            ++g_v4_details.bus[1].rx_errors;
            continue;
        }
        if (rx.Identifier == FRIC_RX_ID_0 || rx.Identifier == FRIC_RX_ID_1) {
            Friction_OnCanRx(rx.Identifier, data, now_ms);
            continue;
        }
        if (rx.Identifier != PITCH_MST_ID) {
            ++g_v4_details.bus[1].rx_errors;
            continue;
        }

        uint8_t is_mit = 0U;
        if (DM_Motor_OnRxFrame(pm, data, now_ms, &is_mit) && is_mit) {
            float pos_rad = (float)pm->pos_raw * (2.0f * pm->pmax / 65535.0f) - pm->pmax;
            float single_turn = remainderf(pos_rad, 6.28318530718f);
            g_gimbal_diag.pitch_enc_raw_rad = single_turn;
            float rel_rad = wrap_rad(single_turn - g_gimbal_cfg.pitch_enc_zero_rad);
            g_gimbal_diag.pitch_enc_deg = g_gimbal_cfg.pitch_motor_sign * (rel_rad * GIMBAL_RAD2DEG);

            g_v4_details.pitch.pos_raw    = pm->pos_raw;
            g_v4_details.pitch.vel_raw    = pm->vel_raw;
            g_v4_details.pitch.torque_raw = pm->torque_raw;
            g_v4_details.pitch.mos_temp   = pm->mos_temp;
            g_v4_details.pitch.coil_temp  = pm->coil_temp;
        }
    }

    int just_enabled = 0;
    (void)DM_Motor_EvalState(pm, now_ms, &just_enabled);
    if (just_enabled) {
        g_gimbal_diag.pitch_world_target_deg = ext_imu_state.pitch_up_deg;
        g_gimbal_diag.pitch_target_deg       = g_gimbal_diag.pitch_enc_deg;
        g_gimbal_diag.pitch_integral         = 0.0f;
        p_ctx.auto_level      = robot_mode_is_track(g_robot_mode) ? 0U : 1U;
        p_ctx.prev_vis_mode   = 0U;
        p_ctx.prev_vis_motion = 0U;
        p_ctx.enc_vel_lpf     = 0.0f;
        p_ctx.ff_rate_lpf     = 0.0f;
        p_ctx.stick_abs_lpf   = ext_imu_state.pitch_up_deg;
    }
    sync_pitch_diag();
}

int Gimbal_IsPitchReadyForVision(uint32_t now_ms, const FDCAN_HandleTypeDef *can2)
{
    const dm_motor_t *pm = (const dm_motor_t *)&g_gimbal_diag.pitch_motor;
    return g_gimbal_cfg.pitch_output_enable &&
           pm->phase == DM_PHASE_RUNNING &&
           pm->motor_state == 1U &&
           pm->online &&
           (now_ms - pm->status_ms) < GIMBAL_FEEDBACK_MS &&
           !(can2->Instance->PSR & FDCAN_PSR_BO) &&
           !(can2->Instance->CCCR & FDCAN_CCCR_INIT);
}

void Gimbal_Update(FDCAN_HandleTypeDef *can2,
                   uint32_t now_ms,
                   const rc_dbus_state_t *rc,
                   robot_mode_t rmode,
                   int chassis_drive_active)
{
    dm_motor_t *pm = (dm_motor_t *)&g_gimbal_diag.pitch_motor;
    int want_pitch  = g_gimbal_cfg.pitch_output_enable && chassis_drive_active && !p_ctx.bus_off;
    int drive_pitch = want_pitch && pm->ok;

    if (!want_pitch &&
        (pm->phase != DM_PHASE_OFF || (pm->status_seen && pm->motor_state == 1U))) {
        g_vision_state.ready           = 0U;
        g_vision_state.active_tracking = 0U;
        DM_Motor_RequestDisable(pm, can2);
    }
    if (!drive_pitch) {
        g_gimbal_diag.pitch_vel_ref      = 0.0f;
        g_gimbal_diag.pitch_torque_cmd   = 0.0f;
        g_gimbal_diag.pitch_integral     = 0.0f;
        g_gimbal_diag.pitch_accel_ref    = 0.0f;
        g_gimbal_diag.pitch_motion_ff_nm = 0.0f;
        g_gimbal_diag.pitch_gravity_nm   = 0.0f;
        p_ctx.ff_rate_lpf                = 0.0f;
        p_ctx.ff_mode                    = ROBOT_MODE_SAFE;
        if (!want_pitch) {
            p_ctx.auto_level      = 0U;
            p_ctx.prev_vis_mode   = 0U;
            p_ctx.prev_vis_motion = 0U;
            p_ctx.enc_vel_lpf     = 0.0f;
        }
    }

    /* 双轴共用巡航状态机，仅退出有效跟踪后等待 1 秒恢复巡航 */
    if (rmode != ROBOT_MODE_NORMAL_TRACK || !chassis_drive_active) {
        g_gimbal_diag.cruise_phase = CRUISE_OFF;
    } else if (Vision_IsTrackingActive()) {
        g_gimbal_diag.cruise_phase = CRUISE_TRACKING;
    } else if (g_gimbal_diag.cruise_phase == CRUISE_TRACKING) {
        g_gimbal_diag.cruise_phase    = CRUISE_HOLD;
        g_gimbal_diag.cruise_phase_ms = now_ms;
    } else if (g_gimbal_diag.cruise_phase != CRUISE_HOLD ||
               (now_ms - g_gimbal_diag.cruise_phase_ms) >= 1000U) {
        if (!drive_pitch || !g_vision_state.ready || pm->phase != DM_PHASE_RUNNING) {
            g_gimbal_diag.cruise_phase = CRUISE_OFF;
        } else if (g_gimbal_diag.cruise_phase != CRUISE_SWEEP) {
            g_gimbal_diag.cruise_phase    = CRUISE_SWEEP;
            g_gimbal_diag.cruise_phase_ms = now_ms;
            p_ctx.cruise_offset_deg = ext_imu_state.pitch_up_deg - g_gimbal_diag.pitch_enc_deg;
            p_ctx.cruise_entry_deg  = clampf(g_gimbal_diag.pitch_enc_deg,
                                             g_gimbal_cfg.pitch_min_deg,
                                             g_gimbal_cfg.pitch_max_deg);
        }
    }

    if (drive_pitch && pm->phase == DM_PHASE_RUNNING) {
        if ((now_ms - pm->control_ms) >= 1U && !p_ctx.bus_off) {
            float c_dt = (float)(now_ms - pm->control_ms) * 0.001f;
            if (c_dt <= 0.0f || c_dt > 0.02f) { c_dt = 0.001f; }

            float vel_ff_rads = 0.0f;
            float accel_ref   = 0.0f;
            float enc_min     = g_gimbal_cfg.pitch_min_deg;
            float enc_max     = g_gimbal_cfg.pitch_max_deg;
            float enc         = g_gimbal_diag.pitch_enc_deg;
            float pitch_up    = ext_imu_state.pitch_up_deg;
            float target_up   = g_gimbal_diag.pitch_world_target_deg;
            uint8_t vis_mode  = robot_mode_is_track(rmode) ? 1U : 0U;
            uint8_t vis_trk   = (vis_mode && Vision_IsTrackingActive()) ? 1U : 0U;
            int cruising      = (g_gimbal_diag.cruise_phase == CRUISE_SWEEP);

#ifdef MC02_GIMBAL_CALIBRATION
            if (rmode == ROBOT_MODE_NORMAL) {
                pitch_up    = enc;
                target_up   = calibration_pitch_deg;
                vel_ff_rads = calibration_pitch_rads;
            } else
#endif
            if (vis_mode) {
                p_ctx.auto_level = 0U;
                if (vis_trk) {
                    target_up   = g_vision_state.target_pitch_up_rad * GIMBAL_RAD2DEG;
                    vel_ff_rads = g_vision_state.pitch_vel_ff_rads;
                    accel_ref   = g_vision_state.pitch_accel_ff_rad_s2;
                } else if (cruising) {
                    const uint32_t leg_ms = 1000U;
                    uint32_t elapsed = now_ms - g_gimbal_diag.cruise_phase_ms;
                    int up = p_ctx.cruise_entry_deg < 0.5f * (enc_min + enc_max);
                    if ((elapsed / leg_ms) % 2U) { up = !up; }
                    float from  = elapsed < leg_ms ? p_ctx.cruise_entry_deg : (up ? enc_min : enc_max);
                    float to    = up ? enc_max : enc_min;
                    float half  = 0.5f * (to - from);
                    const float omega = 3.14159265f * 1000.0f / (float)leg_ms;
                    float phase = omega * (float)(elapsed % leg_ms) * 0.001f;
                    float c     = cosf(phase);
                    target_up   = p_ctx.cruise_offset_deg + from + half * (1.0f - c);
                    vel_ff_rads = half * GIMBAL_DEG2RAD * omega * sinf(phase);
                    accel_ref   = half * GIMBAL_DEG2RAD * omega * omega * c;
                } else if (!p_ctx.prev_vis_mode || p_ctx.prev_vis_motion) {
                    target_up = pitch_up;
                }
            } else {
                if (p_ctx.prev_vis_mode) {
                    target_up           = pitch_up;
                    p_ctx.stick_abs_lpf = pitch_up;
                }
                int16_t stick_p = rc_dbus_apply_deadband(rc->channel[RC_DBUS_CH_PITCH]);
                if (g_gimbal_cfg.pitch_stick_absolute) {
                    /* 俯仰杆（CH3 油门杆）不回中：杆位置直接对应对地俯仰角。
                     * 中位 = 水平，推满 = 抬头上限 pitch_max_deg，拉满 = 低头下限 pitch_min_deg。
                     * 目标先 60 ms 低通滤掉杆抖，再按 pitch_stick_dps 限速；刚使能时按 60 deg/s 慢速到位。 */
                    float u    = clampf((float)stick_p / (float)RC_DBUS_STICK_SPAN, -1.0f, 1.0f);
                    float want = (u >= 0.0f) ? (u * enc_max) : (-u * enc_min);
                    float a    = c_dt / (0.060f + c_dt);
                    p_ctx.stick_abs_lpf += a * (want - p_ctx.stick_abs_lpf);
                    float max_dps = p_ctx.auto_level ? 60.0f : g_gimbal_cfg.pitch_stick_dps;
                    float err     = p_ctx.stick_abs_lpf - target_up;
                    float step    = clampf(err, -max_dps * c_dt, max_dps * c_dt);
                    if (p_ctx.auto_level && fabsf(err) < 0.5f) { p_ctx.auto_level = 0U; }
                    float delta = clampf(target_up + step - pitch_up, -4.0f, 4.0f);
                    target_up   = pitch_up + clampf(delta, enc_min - enc, enc_max - enc);
                    vel_ff_rads = (step / c_dt) * GIMBAL_DEG2RAD;
                } else if (stick_p != 0) {
                    p_ctx.auto_level = 0U;
                    float rate_cmd_dps = ((float)stick_p / (float)RC_DBUS_STICK_SPAN) *
                                         g_gimbal_cfg.pitch_stick_dps;
                    float delta = clampf(target_up + rate_cmd_dps * c_dt - pitch_up, -4.0f, 4.0f);
                    target_up   = pitch_up + clampf(delta, enc_min - enc, enc_max - enc);
                    vel_ff_rads = rate_cmd_dps * GIMBAL_DEG2RAD;
                } else if (p_ctx.auto_level) {
                    const float level_dps = 60.0f;
                    float step_deg = level_dps * c_dt;
                    if (fabsf(target_up) <= step_deg) {
                        target_up        = 0.0f;
                        p_ctx.auto_level = 0U;
                    } else {
                        float dir = target_up < 0.0f ? 1.0f : -1.0f;
                        target_up  += dir * step_deg;
                        vel_ff_rads = dir * level_dps * GIMBAL_DEG2RAD;
                    }
                }
            }
            p_ctx.prev_vis_mode   = vis_mode;
            p_ctx.prev_vis_motion = (uint8_t)(vis_trk || cruising);

            /* 对地角差每周期按编码器剩余行程限幅 */
            float error_deg = clampf(target_up - pitch_up, enc_min - enc, enc_max - enc);
            g_gimbal_diag.pitch_world_target_deg = target_up;
            g_gimbal_diag.pitch_target_deg       = clampf(enc + error_deg, enc_min, enc_max);

            int at_min = enc <= enc_min;
            int at_max = enc >= enc_max;
            if (at_min || error_deg <= enc_min - enc) {
                if (vel_ff_rads < 0.0f) { vel_ff_rads = 0.0f; }
                if (accel_ref < 0.0f)   { accel_ref   = 0.0f; }
            }
            if (at_max || error_deg >= enc_max - enc) {
                if (vel_ff_rads > 0.0f) { vel_ff_rads = 0.0f; }
                if (accel_ref > 0.0f)   { accel_ref   = 0.0f; }
            }

            float ang_err_rad = error_deg * GIMBAL_DEG2RAD;
            float eff_kp      = g_gimbal_cfg.pitch_ang_kp;
            if (vis_mode) {
                if (!at_min && !at_max && fabsf(ang_err_rad) < 0.0025f) {
                    ang_err_rad = 0.0f;
                }
                eff_kp *= 0.80f;
            } else if (!at_min && !at_max && fabsf(ang_err_rad) < 0.0012f && fabsf(vel_ff_rads) < 0.02f) {
                ang_err_rad = 0.0f;
            }

            /* 清晰可调的视觉速度前馈增益（移除硬编码台架小幅补丁） */
            float rate_ff = vis_trk
                ? clampf(g_gimbal_cfg.pitch_vis_vel_ff_gain * vel_ff_rads,
                         -VISION_PITCH_VEL_MAX, VISION_PITCH_VEL_MAX)
                : vel_ff_rads;

            float vel_ref = clampf(eff_kp * ang_err_rad + rate_ff, -6.0f, 6.0f);
            if (at_min && vel_ref < 0.0f) { vel_ref = 0.0f; }
            if (at_max && vel_ref > 0.0f) { vel_ref = 0.0f; }
#ifdef MC02_HI91_CALIBRATION
            vel_ref = clampf(vel_ref, -0.65f, 0.65f);
#elif defined(MC02_GIMBAL_CALIBRATION)
            vel_ref = clampf(vel_ref, -2.1f, 2.1f);
#endif
            g_gimbal_diag.pitch_vel_ref = vel_ref;

            /* 内环达妙编码器角速度 (4 ms 轻低通滤除 12-bit 量化台阶) */
            float enc_vel_up = g_gimbal_cfg.pitch_motor_sign * pm->speed;
            p_ctx.enc_vel_lpf += (enc_vel_up - p_ctx.enc_vel_lpf) * (c_dt / (0.004f + c_dt));
            float vel_meas = p_ctx.enc_vel_lpf;
            float vel_err  = vel_ref - vel_meas;

            /* 非跟踪模式保留连续带限微分（含松手归零的减速惯量前馈） */
            if (vis_mode || rmode != p_ctx.ff_mode || c_dt > 0.004f) {
                p_ctx.ff_rate_lpf = vel_ff_rads;
            } else {
                accel_ref = (vel_ff_rads - p_ctx.ff_rate_lpf) / (GIMBAL_FF_TAU_S + c_dt);
                p_ctx.ff_rate_lpf += accel_ref * c_dt;
            }
            p_ctx.ff_mode = rmode;

            float motion_ff = g_gimbal_cfg.pitch_inertia_kgm2 * accel_ref +
                              g_gimbal_cfg.pitch_viscous_nms * vel_ff_rads +
                              g_gimbal_cfg.pitch_friction_nm * clampf(vel_ff_rads / PITCH_FRICTION_RADS, -1.0f, 1.0f);
            if (!isfinite(motion_ff)) { motion_ff = 0.0f; }
            float grav_ff = g_gimbal_cfg.pitch_gravity_ff *
                            cosf(g_gimbal_diag.pitch_enc_deg * GIMBAL_DEG2RAD + g_gimbal_cfg.pitch_gravity_phase);
            if (!isfinite(grav_ff)) { grav_ff = 0.0f; }

            float t_lim = clampf(g_gimbal_cfg.pitch_torque_max, 0.5f, pm->tmax);
#ifdef MC02_GIMBAL_CALIBRATION
            t_lim = fminf(t_lim, 1.4f);
#endif
            float ff_lim = GIMBAL_MOTION_FF_RATIO * t_lim;
            motion_ff = clampf(motion_ff, -ff_lim, ff_lim);
            g_gimbal_diag.pitch_accel_ref    = accel_ref;
            g_gimbal_diag.pitch_motion_ff_nm = motion_ff;
            g_gimbal_diag.pitch_gravity_nm   = grav_ff;

            float pd_out = g_gimbal_cfg.pitch_vel_kp * vel_err + grav_ff + motion_ff;
            if (!(at_min && vel_err < 0.0f) && !(at_max && vel_err > 0.0f) &&
                (fabsf(pd_out + g_gimbal_diag.pitch_integral) < t_lim ||
                 vel_err * g_gimbal_diag.pitch_integral < 0.0f)) {
                float ki_eff = g_gimbal_cfg.pitch_vel_ki;
                if (vel_err * g_gimbal_diag.pitch_integral < 0.0f && fabsf(vel_err) > 0.15f) {
                    ki_eff *= 4.0f;
                } else if (fabsf(ang_err_rad) < 0.005f && fabsf(vel_meas) < 0.05f) {
                    ki_eff *= 0.25f;
                }
                g_gimbal_diag.pitch_integral += ki_eff * vel_err * c_dt;
            }
            g_gimbal_diag.pitch_integral = clampf(
                g_gimbal_diag.pitch_integral,
                at_min ? 0.0f : -g_gimbal_cfg.pitch_vel_imax,
                at_max ? 0.0f :  g_gimbal_cfg.pitch_vel_imax);

            /* 限位处仅保留抵消重力所需的向外力矩 */
            float tau_lo    = at_min ? clampf(grav_ff, -t_lim, 0.0f) : -t_lim;
            float tau_hi    = at_max ? clampf(grav_ff, 0.0f, t_lim)  :  t_lim;
            float tau_world = clampf(pd_out + g_gimbal_diag.pitch_integral, tau_lo, tau_hi);
            float tau_motor = clampf(g_gimbal_cfg.pitch_motor_sign * tau_world, -pm->tmax, pm->tmax);
            g_gimbal_diag.pitch_torque_cmd = tau_motor;

            (void)DM_Motor_SendMit(pm, can2, now_ms, p_ctx.bus_off,
                                   g_gimbal_cfg.pitch_motor_sign * vel_ref,
                                   g_gimbal_cfg.pitch_mit_kd,
                                   tau_motor);
        }
    } else {
        DM_Motor_ServiceIdleTx(pm, can2, now_ms, p_ctx.bus_off, want_pitch);
    }

    sync_pitch_diag();
}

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
                      uint32_t chassis_stable_ms)
{
    dm_motor_t *ym = (dm_motor_t *)&g_gimbal_diag.yaw_motor;
    int want_yaw  = chassis_active && !bus_off;
    int drive_yaw = want_yaw && ym->ok;

    if (!want_yaw &&
        (ym->phase != DM_PHASE_OFF || (ym->status_seen && ym->motor_state == 1U))) {
        DM_Motor_RequestDisable(ym, can1);
    }
    if (!drive_yaw) {
        y_ctx.moving                       = 0U;
        y_ctx.ff_mode                      = ROBOT_MODE_SAFE;
        y_ctx.ff_rate_lpf                  = 0.0f;
        y_ctx.prev_vis_mode                = 0U;
        y_ctx.prev_vis_trk                 = 0U;
        y_ctx.prev_vis_motion              = 0U;
        y_ctx.prev_radar_mode              = 0U;
        y_ctx.prev_radar_patrol            = 0U;
        g_gimbal_diag.yaw_ref_rads         = 0.0f;
        g_gimbal_diag.yaw_integral         = 0.0f;
        g_gimbal_diag.yaw_torque_cmd       = 0.0f;
        reset_yaw_chassis_observer();
        g_gimbal_diag.yaw_world_ref_rads   = 0.0f;
        g_gimbal_diag.yaw_world_rate_valid = 0U;
        g_gimbal_diag.yaw_accel_ref        = 0.0f;
        g_gimbal_diag.yaw_motion_ff_nm     = 0.0f;
    }

    if (drive_yaw && ym->phase == DM_PHASE_RUNNING) {
        if ((now_ms - ym->control_ms) >= 1U && !bus_off) {
            float dt_s = (float)(now_ms - ym->control_ms) * 0.001f;
            if (dt_s <= 0.0f || dt_s > 0.02f) { dt_s = 0.001f; }

            float motor_damping     = g_autotune_params.yaw_mit_kd;
            float yaw_rate_ff       = 0.0f;
            float accel_ref_yaw     = 0.0f;
            int yaw_vis_mode        = !is_autotune && robot_mode_is_track(rmode);
            int yaw_stationary_hold = 0;
#ifndef MC02_HI91_CALIBRATION
            float yaw_world_deg     = ext_imu_state.yaw_deg;
            float yaw_world_rad     = yaw_world_deg * GIMBAL_DEG2RAD;
            float yaw_rate_rads     = ext_imu_state.yaw_rate_dps * GIMBAL_DEG2RAD;
            int16_t yaw_stick       = rc_dbus_apply_deadband(rc->channel[RC_DBUS_CH_YAW]);
#endif

#ifdef MC02_HI91_CALIBRATION
            /* 安装姿态未知时仅用编码器定位 */
            yaw_rate_ff = calibration_yaw_rads;
            float yaw_error_rad = wrap_deg(calibration_yaw_deg - g_gimbal_diag.yaw_rel_deg) * GIMBAL_DEG2RAD;
            g_gimbal_diag.yaw_ref_rads = clampf_sym(
                yaw_rate_ff + g_gimbal_cfg.yaw_world_kp * yaw_error_rad, 0.65f);
            g_gimbal_diag.yaw_world_rate_valid = 0U;
            g_gimbal_diag.yaw_world_ref_rads   = 0.0f;
#else
            if (is_autotune || g_gimbal_cfg.yaw_world_stab_enable) {
                float omega_world_ref  = 0.0f;
                float world_kp         = g_gimbal_cfg.yaw_world_kp;
                float world_ki         = g_autotune_params.imu_yaw_ki;
                float world_kd         = g_autotune_params.imu_yaw_kd;
                float omega_world_meas = yaw_rate_rads;
                uint8_t yaw_vis_trk    = (yaw_vis_mode && Vision_IsTrackingActive()) ? 1U : 0U;
                uint8_t yaw_radar_mode = (!is_autotune && rmode == ROBOT_MODE_RADAR_DRIVE) ? 1U : 0U;

#ifdef MC02_GIMBAL_CALIBRATION
                if (rmode == ROBOT_MODE_NORMAL) {
                    g_gimbal_diag.yaw_world_hold_deg = calibration_yaw_deg;
                    yaw_rate_ff = calibration_yaw_rads;
                    float error_rad = wrap_deg(calibration_yaw_deg - yaw_world_deg) * GIMBAL_DEG2RAD;
                    /* 阻尼作用于速度误差 (omega_meas - yaw_rate_ff)，不再抵消 18% 速度前馈 */
                    omega_world_ref = clampf_sym(
                        yaw_rate_ff + world_kp * error_rad - world_kd * (omega_world_meas - yaw_rate_ff),
                        2.8f);
                } else
#endif
                if (is_autotune) {
                    g_gimbal_diag.yaw_world_hold_deg = autotune_target_yaw_rad * GIMBAL_RAD2DEG;
                    float world_err_rad = wrap_rad(autotune_target_yaw_rad - yaw_world_rad);
                    float pd_w = world_kp * world_err_rad - world_kd * omega_world_meas;
                    if (fabsf(pd_w + g_gimbal_diag.yaw_world_integral) < 9.0f ||
                        world_err_rad * g_gimbal_diag.yaw_world_integral < 0.0f) {
                        g_gimbal_diag.yaw_world_integral = clampf_sym(
                            g_gimbal_diag.yaw_world_integral + world_ki * world_err_rad * dt_s, 1.5f);
                    }
                    omega_world_ref = clampf_sym(pd_w + g_gimbal_diag.yaw_world_integral, 9.0f);
                } else if (yaw_vis_mode) {
                    if (yaw_vis_trk) {
                        if (!y_ctx.prev_vis_trk) {
                            g_gimbal_diag.yaw_world_integral = 0.0f;
                        }
                        g_gimbal_diag.yaw_world_hold_deg = g_vision_state.target_yaw_rad * GIMBAL_RAD2DEG;
                        yaw_rate_ff   = clampf_sym(g_gimbal_cfg.yaw_vis_vel_ff_gain * g_vision_state.yaw_vel_ff_rads,
                                                   VISION_YAW_VEL_MAX);
                        accel_ref_yaw = g_vision_state.yaw_accel_ff_rad_s2;
                        float world_err_rad = wrap_rad(g_vision_state.target_yaw_rad - yaw_world_rad);
                        /* 阻尼作用于速度跟踪误差 (omega_meas - yaw_rate_ff)，完整保留速度前馈 + 抗饱和积分 */
                        float pd_w = world_kp * world_err_rad + yaw_rate_ff -
                                     world_kd * (omega_world_meas - yaw_rate_ff);
                        if (fabsf(pd_w + g_gimbal_diag.yaw_world_integral) < 9.0f ||
                            world_err_rad * g_gimbal_diag.yaw_world_integral < 0.0f) {
                            g_gimbal_diag.yaw_world_integral = clampf_sym(
                                g_gimbal_diag.yaw_world_integral + world_ki * world_err_rad * dt_s, 1.5f);
                        }
                        omega_world_ref = clampf_sym(pd_w + g_gimbal_diag.yaw_world_integral, 9.0f);
                    } else if (g_gimbal_diag.cruise_phase == CRUISE_SWEEP) {
                        const float ramp_s = 0.2f;
                        float t    = fminf(1.0f, (float)(now_ms - g_gimbal_diag.cruise_phase_ms) * 0.001f / ramp_s);
                        float rate = 120.0f * GIMBAL_DEG2RAD;
                        yaw_rate_ff   = rate * t * t * (3.0f - 2.0f * t);
                        accel_ref_yaw = rate * (6.0f / ramp_s) * t * (1.0f - t);
                        omega_world_ref = yaw_rate_ff;
                        g_gimbal_diag.yaw_world_hold_deg = yaw_world_deg;
                        g_gimbal_diag.yaw_world_integral = 0.0f;
                    } else {
                        if (!y_ctx.prev_vis_mode || y_ctx.prev_vis_motion) {
                            g_gimbal_diag.yaw_world_hold_deg = yaw_world_deg;
                            g_gimbal_diag.yaw_world_integral = 0.0f;
                        }
                        float world_err_rad = wrap_deg(g_gimbal_diag.yaw_world_hold_deg - yaw_world_deg) * GIMBAL_DEG2RAD;
                        float pd_w = world_kp * world_err_rad - world_kd * omega_world_meas;
                        if (fabsf(pd_w + g_gimbal_diag.yaw_world_integral) < 9.0f ||
                            world_err_rad * g_gimbal_diag.yaw_world_integral < 0.0f) {
                            g_gimbal_diag.yaw_world_integral = clampf_sym(
                                g_gimbal_diag.yaw_world_integral + world_ki * world_err_rad * dt_s, 1.5f);
                        }
                        omega_world_ref = clampf_sym(pd_w + g_gimbal_diag.yaw_world_integral, 9.0f);
                    }
                    y_ctx.moving            = 0U;
                    y_ctx.prev_radar_patrol = 0U;
                } else if (yaw_radar_mode) {
                    if (Radar_IsMotionActive() && g_radar_state.active_mode == RADAR_MODE_PATROL) {
                        omega_world_ref = clampf_sym(g_radar_state.patrol_rate_rads, 9.0f);
                        yaw_rate_ff     = omega_world_ref;
                        g_gimbal_diag.yaw_world_hold_deg = yaw_world_deg;
                        g_gimbal_diag.yaw_world_integral = 0.0f;
                        y_ctx.prev_radar_patrol          = 1U;
                    } else {
                        if (!y_ctx.prev_radar_mode || y_ctx.prev_radar_patrol || Radar_ConsumeHoldLatch()) {
                            g_gimbal_diag.yaw_world_hold_deg = yaw_world_deg;
                            g_gimbal_diag.yaw_world_integral = 0.0f;
                        }
                        y_ctx.prev_radar_patrol = 0U;
                        float world_err_rad = wrap_deg(g_gimbal_diag.yaw_world_hold_deg - yaw_world_deg) * GIMBAL_DEG2RAD;
                        float pd_w = world_kp * world_err_rad - world_kd * omega_world_meas;
                        if (fabsf(pd_w + g_gimbal_diag.yaw_world_integral) < 9.0f ||
                            world_err_rad * g_gimbal_diag.yaw_world_integral < 0.0f) {
                            g_gimbal_diag.yaw_world_integral = clampf_sym(
                                g_gimbal_diag.yaw_world_integral + world_ki * world_err_rad * dt_s, 1.5f);
                        }
                        omega_world_ref = clampf_sym(pd_w + g_gimbal_diag.yaw_world_integral, 9.0f);
                    }
                    y_ctx.moving = 0U;
                } else {
                    if (y_ctx.prev_vis_mode || y_ctx.prev_radar_mode) {
                        g_gimbal_diag.yaw_world_hold_deg = yaw_world_deg;
                        g_gimbal_diag.yaw_world_integral = 0.0f;
                    }
                    y_ctx.prev_radar_patrol = 0U;
                    if (yaw_stick) {
                        omega_world_ref = -(float)yaw_stick * g_gimbal_cfg.yaw_stick_dps * GIMBAL_DEG2RAD /
                                          (float)RC_DBUS_STICK_SPAN;
                        yaw_rate_ff = omega_world_ref;
                        g_gimbal_diag.yaw_world_hold_deg = yaw_world_deg;
                        g_gimbal_diag.yaw_world_integral = 0.0f;
                        y_ctx.moving                     = 1U;
                    } else {
                        if (y_ctx.moving) {
                            g_gimbal_diag.yaw_world_hold_deg = yaw_world_deg;
                            g_gimbal_diag.yaw_integral       = 0.0f;
                            g_gimbal_diag.yaw_world_integral = 0.0f;
                            y_ctx.moving                     = 0U;
                        }
                        float world_err_rad = wrap_deg(g_gimbal_diag.yaw_world_hold_deg - yaw_world_deg) * GIMBAL_DEG2RAD;
                        yaw_stationary_hold = (rmode == ROBOT_MODE_NORMAL ||
                                               rmode == ROBOT_MODE_MANUAL_FRIC ||
                                               rmode == ROBOT_MODE_MANUAL_FEED) &&
                            chassis_wheels_online && (now_ms - chassis_stable_ms) >= 80U &&
                            !rc_dbus_apply_deadband(rc->channel[RC_DBUS_CH_FORWARD]) &&
                            !rc_dbus_apply_deadband(rc->channel[RC_DBUS_CH_RIGHT]) &&
                            fabsf(world_err_rad) < 2.0f * GIMBAL_DEG2RAD;
                        float pd_w = world_kp * world_err_rad - world_kd * omega_world_meas;
                        if (yaw_stationary_hold) {
                            g_gimbal_diag.yaw_world_integral -= g_gimbal_diag.yaw_world_integral *
                                                                (dt_s / (0.080f + dt_s));
                            if (fabsf(g_gimbal_diag.yaw_world_integral) < 0.0001f) {
                                g_gimbal_diag.yaw_world_integral = 0.0f;
                            }
                        } else if (fabsf(pd_w + g_gimbal_diag.yaw_world_integral) < 9.0f ||
                                   world_err_rad * g_gimbal_diag.yaw_world_integral < 0.0f) {
                            g_gimbal_diag.yaw_world_integral = clampf_sym(
                                g_gimbal_diag.yaw_world_integral + world_ki * world_err_rad * dt_s, 1.5f);
                        }
                        omega_world_ref = clampf_sym(pd_w + g_gimbal_diag.yaw_world_integral, 9.0f);
                    }
                }

                y_ctx.prev_vis_mode   = (uint8_t)yaw_vis_mode;
                y_ctx.prev_vis_trk    = yaw_vis_trk;
                y_ctx.prev_vis_motion = (uint8_t)(yaw_vis_trk || g_gimbal_diag.cruise_phase == CRUISE_SWEEP);
                y_ctx.prev_radar_mode = yaw_radar_mode;

                /* 1. 快速四轮正运动学角速度（4 ms 单级低通，去除原三级滤波 ~20 ms 滞后） */
                y_ctx.ch_kin_lpf += (chassis_omega_kin_rads - y_ctx.ch_kin_lpf) *
                                    (dt_s / (YAW_CH_KIN_LPF_S + dt_s));

                /* 2. 时延对齐二阶低通滑移观测器：仅在底盘轮子明确自转时修正打滑与轮径误差；
                 *    静止转云台时严格归零，且二阶 150 ms 低通将 6~10 Hz 结构扭转衰减 >30 dB */
                uint32_t step_ms = y_ctx.obs_hist_count ? (now_ms - y_ctx.obs_last_ms) : 1U;
                if (step_ms >= 1U) {
                    if (step_ms > 4U) {
                        y_ctx.obs_hist_idx   = 0U;
                        y_ctx.obs_hist_count = 0U;
                        step_ms              = 1U;
                    } else {
#ifndef MC02_GIMBAL_CALIBRATION
                        float obs_dt  = (float)step_ms * 0.001f;
                        float abs_kin = fabsf(y_ctx.ch_kin_lpf);
                        if (yaw_stationary_hold || abs_kin < YAW_OBS_ACTIVE_RADS) {
                            float decay = obs_dt / (YAW_OBS_DECAY_TAU_S + obs_dt);
                            y_ctx.ch_slip_s1   -= y_ctx.ch_slip_s1 * decay;
                            y_ctx.ch_slip_bias -= y_ctx.ch_slip_bias * decay;
                            if (fabsf(y_ctx.ch_slip_s1) < 0.0001f)   { y_ctx.ch_slip_s1   = 0.0f; }
                            if (fabsf(y_ctx.ch_slip_bias) < 0.0001f) { y_ctx.ch_slip_bias = 0.0f; }
                        } else if (y_ctx.obs_hist_count >= YAW_OBS_IMU_DELAY_MS) {
                            uint8_t idx_ym  = (uint8_t)((y_ctx.obs_hist_idx + YAW_OBS_HIST_LEN - YAW_OBS_IMU_DELAY_MS) %
                                                        YAW_OBS_HIST_LEN);
                            uint8_t idx_kin = (uint8_t)((y_ctx.obs_hist_idx + YAW_OBS_HIST_LEN - YAW_OBS_KIN_DELAY_MS) %
                                                        YAW_OBS_HIST_LEN);
                            float omega_ch_imu_del = omega_world_meas - y_ctx.obs_ym_hist[idx_ym];
                            float slip_err         = omega_ch_imu_del - y_ctx.obs_kin_hist[idx_kin];
                            float alpha            = obs_dt / (YAW_OBS_TAU_S + obs_dt);
                            float bias_lo = (y_ctx.ch_kin_lpf >= 0.0f)
                                ? (-YAW_OBS_SLIP_DEC_MAX * abs_kin) : (-YAW_OBS_SLIP_INC_MAX * abs_kin);
                            float bias_hi = (y_ctx.ch_kin_lpf >= 0.0f)
                                ? (YAW_OBS_SLIP_INC_MAX * abs_kin)  : (YAW_OBS_SLIP_DEC_MAX * abs_kin);
                            y_ctx.ch_slip_s1 = clampf(
                                y_ctx.ch_slip_s1 + (slip_err - y_ctx.ch_slip_s1) * alpha,
                                bias_lo, bias_hi);
                            y_ctx.ch_slip_bias = clampf(
                                y_ctx.ch_slip_bias + (y_ctx.ch_slip_s1 - y_ctx.ch_slip_bias) * alpha,
                                bias_lo, bias_hi);
                        }
#else
                        y_ctx.ch_slip_s1   = 0.0f;
                        y_ctx.ch_slip_bias = 0.0f;
#endif
                    }
                    for (uint32_t k = 0U; k < step_ms; ++k) {
                        y_ctx.obs_ym_hist[y_ctx.obs_hist_idx]  = ym->speed;
                        y_ctx.obs_kin_hist[y_ctx.obs_hist_idx] = y_ctx.ch_kin_lpf;
                        y_ctx.obs_hist_idx = (uint8_t)((y_ctx.obs_hist_idx + 1U) % YAW_OBS_HIST_LEN);
                        if (y_ctx.obs_hist_count < YAW_OBS_HIST_LEN) {
                            y_ctx.obs_hist_count++;
                        }
                    }
                    y_ctx.obs_last_ms = now_ms;
                }

                g_gimbal_diag.yaw_chassis_omega_lpf = y_ctx.ch_kin_lpf + y_ctx.ch_slip_bias;
                g_gimbal_diag.yaw_world_ref_rads    = omega_world_ref;
                g_gimbal_diag.yaw_world_rate_valid  = 1U;
                g_gimbal_diag.yaw_ref_rads = clampf_sym(
                    omega_world_ref - g_gimbal_cfg.yaw_chassis_ff_gain * g_gimbal_diag.yaw_chassis_omega_lpf,
                    12.0f);
            } else {
                reset_yaw_chassis_observer();
                g_gimbal_diag.yaw_world_ref_rads   = 0.0f;
                g_gimbal_diag.yaw_world_rate_valid = 0U;
                if (yaw_stick) {
                    g_gimbal_diag.yaw_ref_rads = -(float)yaw_stick * g_gimbal_cfg.yaw_stick_dps *
                                                 GIMBAL_DEG2RAD / (float)RC_DBUS_STICK_SPAN;
                    y_ctx.moving = 1U;
                } else {
                    if (y_ctx.moving) {
                        g_gimbal_diag.yaw_hold_deg = g_gimbal_diag.yaw_rel_deg;
                        g_gimbal_diag.yaw_integral = 0.0f;
                        y_ctx.moving               = 0U;
                    }
                    g_gimbal_diag.yaw_ref_rads = clampf_sym(
                        18.0f * wrap_deg(g_gimbal_diag.yaw_hold_deg - g_gimbal_diag.yaw_rel_deg) * GIMBAL_DEG2RAD,
                        12.0f);
                }
            }
#endif

            float error = g_gimbal_diag.yaw_ref_rads - ym->speed;
            float t_lim = clampf(g_gimbal_cfg.yaw_torque_max, 0.5f, ym->tmax);
#ifdef MC02_GIMBAL_CALIBRATION
            t_lim = fminf(t_lim, 1.5f);
#endif
            /* 非跟踪模式保留连续带限微分（含松手归零的减速惯量前馈） */
            if (yaw_vis_mode || y_ctx.ff_mode != rmode || dt_s > 0.004f) {
                y_ctx.ff_rate_lpf = yaw_rate_ff;
            } else {
                accel_ref_yaw = (yaw_rate_ff - y_ctx.ff_rate_lpf) / (GIMBAL_FF_TAU_S + dt_s);
                y_ctx.ff_rate_lpf += accel_ref_yaw * dt_s;
            }
            y_ctx.ff_mode = rmode;

            float motion_ff = g_gimbal_cfg.yaw_inertia_kgm2 * accel_ref_yaw +
                              g_gimbal_cfg.yaw_viscous_nms * g_gimbal_diag.yaw_ref_rads +
                              g_gimbal_cfg.yaw_friction_nm *
                              clampf_sym(g_gimbal_diag.yaw_ref_rads / GIMBAL_FRICTION_RADS, 1.0f);
            if (!isfinite(motion_ff)) { motion_ff = 0.0f; }
            motion_ff = clampf_sym(motion_ff, GIMBAL_MOTION_FF_RATIO * t_lim);
            g_gimbal_diag.yaw_accel_ref    = accel_ref_yaw;
            g_gimbal_diag.yaw_motion_ff_nm = motion_ff;

            float pd     = g_gimbal_cfg.yaw_vel_kp * error + motion_ff;
            float demand = pd + g_gimbal_diag.yaw_integral;
            if (yaw_stationary_hold &&
                (fabsf(g_gimbal_diag.yaw_ref_rads) < 0.014f ||
                 error * g_gimbal_diag.yaw_ref_rads < 0.0f ||
                 error * g_gimbal_diag.yaw_integral < 0.0f)) {
                g_gimbal_diag.yaw_integral -= g_gimbal_diag.yaw_integral * (dt_s / (0.025f + dt_s));
                if (fabsf(g_gimbal_diag.yaw_integral) < ym->tmax / 4095.0f) {
                    g_gimbal_diag.yaw_integral = 0.0f;
                }
            } else if ((!yaw_stationary_hold || fabsf(g_gimbal_diag.yaw_ref_rads) >= 0.022f) &&
                       fabsf(error) < 3.0f &&
                       ((demand < t_lim && error > 0.0f) || (demand > -t_lim && error < 0.0f))) {
                g_gimbal_diag.yaw_integral = clampf_sym(
                    g_gimbal_diag.yaw_integral + g_gimbal_cfg.yaw_vel_ki * error * dt_s,
                    g_gimbal_cfg.yaw_vel_imax);
            }
            g_gimbal_diag.yaw_torque_cmd = clampf_sym(pd + g_gimbal_diag.yaw_integral, t_lim);

            (void)DM_Motor_SendMit(ym, can1, now_ms, bus_off,
                                   g_gimbal_diag.yaw_ref_rads,
                                   motor_damping,
                                   g_gimbal_diag.yaw_torque_cmd);
        }
    } else {
        DM_Motor_ServiceIdleTx(ym, can1, now_ms, bus_off, want_yaw);
    }
}
