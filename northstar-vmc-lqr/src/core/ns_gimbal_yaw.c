#include "northstar/ns_gimbal_yaw.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define NS_YAW_PI             3.14159265359f
#define NS_YAW_TWO_PI         6.28318530718f
#define NS_YAW_DEG2RAD        0.01745329252f
#define NS_YAW_FF_TAU_S       0.035f
#define NS_YAW_FRIC_RADS      0.60f
#define NS_YAW_FF_RATIO       0.25f
#define NS_YAW_CH_LPF_S       0.004f

static float yaw_clampf(float v, float lo, float hi) {
    if (!isfinite(v)) return 0.0f;
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static float yaw_clamp_sym(float v, float lim) {
    return yaw_clampf(v, -lim, lim);
}

static float yaw_wrap_rad(float a) {
    if (!isfinite(a)) return 0.0f;
    while (a >  NS_YAW_PI) a -= NS_YAW_TWO_PI;
    while (a < -NS_YAW_PI) a += NS_YAW_TWO_PI;
    return a;
}

static uint16_t yaw_float_to_u12(float v, float lim) {
    float norm = (yaw_clamp_sym(v, lim) + lim) * (4095.0f / (2.0f * lim));
    int32_t q = (int32_t)(norm + 0.5f);
    if (q < 0) q = 0;
    if (q > 4095) q = 4095;
    return (uint16_t)q;
}

static uint16_t yaw_kd_to_u12(float kd) {
    float norm = yaw_clampf(kd, 0.0f, 5.0f) * (4095.0f / 5.0f);
    int32_t q = (int32_t)(norm + 0.5f);
    if (q < 0) q = 0;
    if (q > 4095) q = 4095;
    return (uint16_t)q;
}

static void encode_dm_cmd(uint16_t esc_id, uint8_t cmd_byte, ns_can_frame_t *out) {
    memset(out, 0, sizeof(*out));
    out->can_id = esc_id;
    out->dlc = 8U;
    memset(out->data, 0xFF, 7U);
    out->data[7] = cmd_byte;
}

static void encode_dm_reg_read(uint16_t esc_id, uint8_t rid, ns_can_frame_t *out) {
    memset(out, 0, sizeof(*out));
    out->can_id = 0x7FFU;
    out->dlc = 8U;
    out->data[0] = (uint8_t)(esc_id & 0xFFU);
    out->data[1] = (uint8_t)(esc_id >> 8U);
    out->data[2] = 0x33U;
    out->data[3] = rid;
}

static void encode_dm_poll(uint16_t esc_id, ns_can_frame_t *out) {
    memset(out, 0, sizeof(*out));
    out->can_id = 0x7FFU;
    out->dlc = 8U;
    out->data[0] = (uint8_t)(esc_id & 0xFFU);
    out->data[1] = (uint8_t)(esc_id >> 8U);
    out->data[2] = 0xCCU;
}

static void encode_dm_mit_vel(uint16_t esc_id,
                              float v_des,
                              float kd,
                              float t_ff,
                              float vmax,
                              float tmax,
                              ns_can_frame_t *out) {
    uint16_t vel_u    = yaw_float_to_u12(v_des, vmax);
    uint16_t kd_u     = yaw_kd_to_u12(kd);
    uint16_t torque_u = yaw_float_to_u12(t_ff, tmax);

    memset(out, 0, sizeof(*out));
    out->can_id  = esc_id;
    out->dlc     = 8U;
    out->data[0] = 0x80U; /* Kp=0, p_des=0 midcode */
    out->data[1] = 0x00U;
    out->data[2] = (uint8_t)(vel_u >> 4U);
    out->data[3] = (uint8_t)((vel_u & 0x0FU) << 4U);
    out->data[4] = 0x00U;
    out->data[5] = (uint8_t)(kd_u >> 4U);
    out->data[6] = (uint8_t)(((kd_u & 0x0FU) << 4U) | (torque_u >> 8U));
    out->data[7] = (uint8_t)(torque_u & 0xFFU);
}

void ns_gimbal_yaw_init(ns_gimbal_yaw_t *y) {
    if (y == NULL) return;
    memset(y, 0, sizeof(*y));

    /* Outer loop, friction and viscous terms: Falcon_sentry values.
     * Velocity loop and inertia FF rescaled for the Northstar head (2027-01-02):
     * replaying the 2027-01-02 vision tracking log through this controller fits
     * J ~= 0.030 kg*m^2 (sentry 0.0127). With the sentry gains the velocity loop
     * (mit_kd + vel_kp) / J fell from ~11.5 Hz to ~4.9 Hz, too close to the 2.5 Hz
     * outer loop; the head overshot 2x at 4.4 Hz while chasing a spinning target.
     * mit_kd and vel_kp are scaled by 0.030 / 0.0127 to restore ~11.5 Hz; vel_ki is
     * doubled (the low end of the 0.025..0.035 fit; the model shows no difference).
     * Sentry values: vel_kp 0.32, vel_ki 8.0, mit_kd 0.60, inertia 0.0127170544. */
    y->cfg.world_kp        = 16.0f;
    y->cfg.world_ki        = 0.8f;
    y->cfg.world_kd        = 0.18f;
    y->cfg.stick_dps       = 235.0f;
    y->cfg.chassis_ff_gain = 1.00f;
    y->cfg.vel_kp          = 0.77f;
    y->cfg.vel_ki          = 16.0f;
    y->cfg.vel_imax        = 1.0f;
    y->cfg.mit_kd          = 1.45f;
    y->cfg.torque_max      = 4.5f;
    y->cfg.inertia_kgm2    = 0.030f;
    y->cfg.friction_nm     = 0.270447529f;
    y->cfg.viscous_nms     = 0.069239715f;
    y->cfg.forward_raw     = NS_YAW_FORWARD_RAW;

    y->pmax = NS_YAW_DEFAULT_PMAX;
    y->vmax = NS_YAW_DEFAULT_VMAX;
    y->tmax = NS_YAW_DEFAULT_TMAX;
}

bool ns_gimbal_yaw_on_can_rx(ns_gimbal_yaw_t *y,
                             const uint8_t data[8],
                             uint32_t now_ms) {
    if (y == NULL || data == NULL) return false;

    /* Check Damiao parameter read reply (data[0]=ESC_L, data[1]=ESC_H, data[2]=0x33) */
    if (data[0] == (uint8_t)NS_YAW_ESC_ID && data[1] == 0U && data[2] == 0x33U) {
        uint8_t rid = data[3];
        uint32_t bits = (uint32_t)data[4] | ((uint32_t)data[5] << 8U) |
                        ((uint32_t)data[6] << 16U) | ((uint32_t)data[7] << 24U);
        float val;
        memcpy(&val, &bits, sizeof(val));
        if (rid == 0x15U && isfinite(val) && val >= 1.0f && val <= 100.0f) {
            y->pmax = val;
            if (y->reg_step == 0U) y->reg_step = 1U;
            return true;
        }
        if (rid == 0x16U && isfinite(val) && val >= 5.0f && val <= 100.0f) {
            y->vmax = val;
            if (y->reg_step == 1U) y->reg_step = 2U;
            return true;
        }
        if (rid == 0x17U && isfinite(val) && val >= 5.0f && val <= 50.0f) {
            y->tmax = val;
            if (y->reg_step == 2U) y->reg_step = 3U;
            return true;
        }
        return true;
    }

    if ((data[0] & 0x0FU) != (NS_YAW_ESC_ID & 0x0FU)) {
        y->bad_frames++;
        return false;
    }

    uint8_t st = (uint8_t)(data[0] >> 4U);
    y->motor_state = st;
    if (st != 1U) {
        y->disable_req = 0U;
    }

    uint16_t pos_raw  = (uint16_t)(((uint16_t)data[1] << 8U) | data[2]);
    int32_t speed_raw = ((int32_t)data[3] << 4) | (data[4] >> 4);
    int32_t torq_raw  = (((int32_t)data[4] & 0x0F) << 8) | data[5];

    y->pos_raw    = pos_raw;
    y->vel_raw    = (uint16_t)speed_raw;
    y->torque_raw = (uint16_t)torq_raw;
    y->mos_temp   = data[6];
    y->coil_temp  = data[7];
    y->speed_rads = (speed_raw == 2047 || speed_raw == 2048)
                        ? 0.0f
                        : ((float)speed_raw * (2.0f * y->vmax / 4095.0f) - y->vmax);
    y->torque_nm  = (float)torq_raw * (2.0f * y->tmax / 4095.0f) - y->tmax;
    y->status_ms  = now_ms;
    y->status_seen = true;
    y->online     = true;
    y->rx_frames++;

    if (y->pmax > 0.0f) {
        float scale = 2.0f * y->pmax / 65535.0f;
        int32_t delta = (int32_t)pos_raw - (int32_t)y->prev_pos_raw;
        if (y->angle_frames > 0U && abs(delta) > 32767) {
            y->wrap_offset_rad = yaw_wrap_rad(
                y->wrap_offset_rad + ((delta < 0) ? 2.0f : -2.0f) * y->pmax);
        }
        y->yaw_rel_rad = yaw_wrap_rad(
            (float)((int32_t)pos_raw - y->cfg.forward_raw) * scale + y->wrap_offset_rad);
        y->angle_frames++;
    }
    y->prev_pos_raw = pos_raw;
    return true;
}

static void reset_ctrl_states(ns_gimbal_yaw_t *y) {
    y->moving            = false;
    y->world_integral    = 0.0f;
    y->world_ref_rads    = 0.0f;
    y->vel_integral      = 0.0f;
    y->ref_rads          = 0.0f;
    y->torque_cmd_nm     = 0.0f;
    y->accel_ref_rads2   = 0.0f;
    y->motion_ff_nm      = 0.0f;
    y->chassis_omega_lpf = 0.0f;
    y->ff_rate_lpf       = 0.0f;
    y->ff_mode           = (uint8_t)NS_RMODE_SAFE;
    y->prev_cmd_mode     = (uint8_t)NS_YAW_CMD_DISABLE;
}

bool ns_gimbal_yaw_step(ns_gimbal_yaw_t *y,
                        const ns_gimbal_yaw_in_t *in,
                        ns_can_frame_t *out_tx) {
    bool head_imu_ok;
    bool want_yaw;
    bool drive_yaw;
    bool just_enabled = false;

    if (y == NULL || in == NULL || out_tx == NULL) {
        return false;
    }

    /* 1. Feedback timeout check */
    if (in->bus_off || !y->status_seen || (in->now_ms - y->status_ms) >= NS_YAW_FEEDBACK_MS) {
        y->status_seen = false;
        y->online      = false;
        y->ok          = false;
        if (y->phase == NS_YAW_PHASE_RUNNING) {
            y->phase = NS_YAW_PHASE_OFF;
        }
    }

    /* 2. Motor enable state machine (matches Falcon_sentry DM_Motor_EvalState) */
    {
        bool ok = y->online && (y->motor_state <= 1U) && (y->disable_req == 0U);
        if (y->phase == NS_YAW_PHASE_ENABLING) {
            if (ok && y->motor_state == 1U) {
                y->phase      = NS_YAW_PHASE_RUNNING;
                y->control_ms = in->now_ms;
                just_enabled  = true;
            } else if (!y->online || y->motor_state > 1U || (in->now_ms - y->start_ms) >= NS_YAW_ENABLE_MS) {
                y->phase = NS_YAW_PHASE_OFF;
                ok = false;
            }
        } else if (y->phase == NS_YAW_PHASE_RUNNING) {
            if (!ok || y->motor_state != 1U) {
                y->phase = NS_YAW_PHASE_OFF;
                ok = false;
            }
        } else {
            if (ok && y->motor_state == 1U) {
                y->phase      = NS_YAW_PHASE_RUNNING;
                y->control_ms = in->now_ms;
                just_enabled  = true;
            } else {
                ok = ok && (y->motor_state == 0U);
            }
        }
        y->ok = ok;
    }

    head_imu_ok = in->upper_online &&
                  ((in->upper.upper_flags & NS_UFLAG_IMU_VALID) != 0U) &&
                  ((in->upper.upper_flags & NS_UFLAG_UPPER_ESTOP) == 0U);

    if (just_enabled) {
        y->world_hold_rad = head_imu_ok ? in->upper.head_yaw_rad : 0.0f;
        y->world_integral = 0.0f;
        y->vel_integral   = 0.0f;
        y->prev_cmd_mode  = (uint8_t)NS_YAW_CMD_DISABLE;
        y->moving         = false;
    }

    /* Require valid Upper RS485 + Head HI14R3 to drive Yaw (matches Falcon_sentry safety rule) */
    want_yaw = in->allow_enable && !in->bus_off &&
               (in->robot_mode != NS_RMODE_SAFE) &&
               head_imu_ok &&
               (in->upper.yaw_cmd_mode != (uint8_t)NS_YAW_CMD_DISABLE);
    drive_yaw = want_yaw && y->ok;

    if (!want_yaw && (y->phase != NS_YAW_PHASE_OFF || (y->status_seen && y->motor_state == 1U))) {
        y->phase       = NS_YAW_PHASE_OFF;
        y->disable_req = 1U;
    }
    if (!drive_yaw) {
        reset_ctrl_states(y);
    }

    /* 3. Running state: 500 Hz world stabilization + dynamics FF + hardware MIT */
    if (drive_yaw && y->phase == NS_YAW_PHASE_RUNNING) {
        float dt_s = (float)(in->now_ms - y->control_ms) * 0.001f;
        if (dt_s <= 0.0f || dt_s > 0.02f) {
            dt_s = 0.002f;
        }
        y->control_ms = in->now_ms;

        float yaw_world_rad    = yaw_wrap_rad(in->upper.head_yaw_rad);
        float omega_world_meas = in->upper.head_yaw_rate_rads;
        float omega_world_ref  = 0.0f;
        float yaw_rate_ff      = 0.0f;
        float accel_ref_yaw    = 0.0f;
        uint8_t cmd_mode       = in->upper.yaw_cmd_mode;
        bool stationary_hold   = false;
        bool is_vis_path       = (cmd_mode == (uint8_t)NS_YAW_CMD_WORLD_TRACK ||
                                  cmd_mode == (uint8_t)NS_YAW_CMD_WORLD_CRUISE);

        if (cmd_mode == (uint8_t)NS_YAW_CMD_WORLD_TRACK) {
            if (y->prev_cmd_mode != (uint8_t)NS_YAW_CMD_WORLD_TRACK) {
                y->world_integral = 0.0f;
            }
            y->world_hold_rad = yaw_wrap_rad(in->upper.yaw_target_rad);
            yaw_rate_ff       = yaw_clamp_sym(in->upper.yaw_vel_ff_rads, 8.0f);
            accel_ref_yaw     = yaw_clamp_sym(in->upper.yaw_acc_ff_rads2, 50.0f);
            float err_rad     = yaw_wrap_rad(y->world_hold_rad - yaw_world_rad);
            float pd_w        = y->cfg.world_kp * err_rad + yaw_rate_ff -
                                y->cfg.world_kd * (omega_world_meas - yaw_rate_ff);
            if (fabsf(pd_w + y->world_integral) < 9.0f || err_rad * y->world_integral < 0.0f) {
                y->world_integral = yaw_clamp_sym(
                    y->world_integral + y->cfg.world_ki * err_rad * dt_s, 1.5f);
            }
            omega_world_ref = yaw_clamp_sym(pd_w + y->world_integral, 9.0f);
            y->moving = false;
        } else if (cmd_mode == (uint8_t)NS_YAW_CMD_WORLD_CRUISE) {
            yaw_rate_ff       = yaw_clamp_sym(in->upper.yaw_vel_ff_rads, 9.0f);
            accel_ref_yaw     = yaw_clamp_sym(in->upper.yaw_acc_ff_rads2, 50.0f);
            omega_world_ref   = yaw_rate_ff;
            y->world_hold_rad = yaw_world_rad;
            y->world_integral = 0.0f;
            y->moving         = false;
        } else if (cmd_mode == (uint8_t)NS_YAW_CMD_WORLD_HOLD) {
            if (y->prev_cmd_mode != (uint8_t)NS_YAW_CMD_WORLD_HOLD) {
                y->world_hold_rad = yaw_world_rad;
                y->world_integral = 0.0f;
            }
            float err_rad = yaw_wrap_rad(y->world_hold_rad - yaw_world_rad);
            float pd_w    = y->cfg.world_kp * err_rad - y->cfg.world_kd * omega_world_meas;
            if (fabsf(pd_w + y->world_integral) < 9.0f || err_rad * y->world_integral < 0.0f) {
                y->world_integral = yaw_clamp_sym(
                    y->world_integral + y->cfg.world_ki * err_rad * dt_s, 1.5f);
            }
            omega_world_ref = yaw_clamp_sym(pd_w + y->world_integral, 9.0f);
            y->moving = false;
        } else {
            /* WORLD_MANUAL */
            if (y->prev_cmd_mode != (uint8_t)NS_YAW_CMD_WORLD_MANUAL) {
                y->world_hold_rad = yaw_world_rad;
                y->world_integral = 0.0f;
            }
            if (in->rc_yaw_stick != 0) {
                omega_world_ref = -(float)in->rc_yaw_stick * y->cfg.stick_dps * NS_YAW_DEG2RAD / 660.0f;
                yaw_rate_ff     = omega_world_ref;
                y->world_hold_rad = yaw_world_rad;
                y->world_integral = 0.0f;
                y->moving         = true;
            } else {
                if (y->moving) {
                    y->world_hold_rad = yaw_world_rad;
                    y->vel_integral   = 0.0f;
                    y->world_integral = 0.0f;
                    y->moving         = false;
                }
                float err_rad = yaw_wrap_rad(y->world_hold_rad - yaw_world_rad);
                stationary_hold = in->chassis_stationary &&
                                  (in->robot_mode == NS_RMODE_NORMAL ||
                                   in->robot_mode == NS_RMODE_MANUAL_FRIC ||
                                   in->robot_mode == NS_RMODE_MANUAL_FEED) &&
                                  fabsf(err_rad) < (2.0f * NS_YAW_DEG2RAD);
                float pd_w = y->cfg.world_kp * err_rad - y->cfg.world_kd * omega_world_meas;
                if (stationary_hold) {
                    y->world_integral -= y->world_integral * (dt_s / (0.080f + dt_s));
                    if (fabsf(y->world_integral) < 0.0001f) y->world_integral = 0.0f;
                } else if (fabsf(pd_w + y->world_integral) < 9.0f || err_rad * y->world_integral < 0.0f) {
                    y->world_integral = yaw_clamp_sym(
                        y->world_integral + y->cfg.world_ki * err_rad * dt_s, 1.5f);
                }
                omega_world_ref = yaw_clamp_sym(pd_w + y->world_integral, 9.0f);
            }
        }
        y->prev_cmd_mode = cmd_mode;

        /* Chassis yaw-rate feedforward decoupling (4 ms LPF on Lower's direct chassis IMU yaw rate) */
        y->chassis_omega_lpf += (in->chassis_omega_rads - y->chassis_omega_lpf) *
                                (dt_s / (NS_YAW_CH_LPF_S + dt_s));
        y->world_ref_rads = omega_world_ref;
        y->ref_rads = yaw_clamp_sym(
            omega_world_ref - y->cfg.chassis_ff_gain * y->chassis_omega_lpf, 12.0f);

        /* Non-tracking band-limited derivative for inertia FF */
        if (is_vis_path || y->ff_mode != (uint8_t)in->robot_mode || dt_s > 0.008f) {
            y->ff_rate_lpf = yaw_rate_ff;
        } else {
            accel_ref_yaw = (yaw_rate_ff - y->ff_rate_lpf) / (NS_YAW_FF_TAU_S + dt_s);
            y->ff_rate_lpf += accel_ref_yaw * dt_s;
        }
        y->ff_mode = (uint8_t)in->robot_mode;

        float t_lim = yaw_clampf(y->cfg.torque_max, 0.5f, y->tmax);
        float motion_ff = y->cfg.inertia_kgm2 * accel_ref_yaw +
                          y->cfg.viscous_nms * y->ref_rads +
                          y->cfg.friction_nm * yaw_clamp_sym(y->ref_rads / NS_YAW_FRIC_RADS, 1.0f);
        motion_ff = yaw_clamp_sym(motion_ff, NS_YAW_FF_RATIO * t_lim);
        y->accel_ref_rads2 = accel_ref_yaw;
        y->motion_ff_nm    = motion_ff;

        float err_vel = y->ref_rads - y->speed_rads;
        float pd      = y->cfg.vel_kp * err_vel + motion_ff;
        float demand  = pd + y->vel_integral;
        if (stationary_hold &&
            (fabsf(y->ref_rads) < 0.014f ||
             err_vel * y->ref_rads < 0.0f ||
             err_vel * y->vel_integral < 0.0f)) {
            y->vel_integral -= y->vel_integral * (dt_s / (0.025f + dt_s));
            if (fabsf(y->vel_integral) < (y->tmax / 4095.0f)) y->vel_integral = 0.0f;
        } else if ((!stationary_hold || fabsf(y->ref_rads) >= 0.022f) &&
                   fabsf(err_vel) < 3.0f &&
                   ((demand < t_lim && err_vel > 0.0f) || (demand > -t_lim && err_vel < 0.0f))) {
            y->vel_integral = yaw_clamp_sym(
                y->vel_integral + y->cfg.vel_ki * err_vel * dt_s, y->cfg.vel_imax);
        }
        y->torque_cmd_nm = yaw_clamp_sym(pd + y->vel_integral, t_lim);

        y->tx_ms = in->now_ms;
        encode_dm_mit_vel(NS_YAW_ESC_ID, y->ref_rads, y->cfg.mit_kd, y->torque_cmd_nm,
                          y->vmax, y->tmax, out_tx);
        return true;
    }

    /* 4. Idle / Disable / Clear-Fault / Enable / Startup Range Query */
    if (in->bus_off) {
        return false;
    }
    {
        uint32_t tx_age = in->now_ms - y->tx_ms;
        bool send_disable = (y->disable_req == 1U) ||
                            (y->disable_req != 0U && (in->now_ms - y->disable_ms) >= NS_YAW_STATUS_MS);

        if (send_disable) {
            y->tx_ms       = in->now_ms;
            y->disable_ms  = in->now_ms;
            y->disable_req = 2U;
            encode_dm_cmd(NS_YAW_ESC_ID, 0xFDU, out_tx);
            return true;
        }
        if (want_yaw) {
            if (y->status_seen && y->motor_state > 1U) {
                if (tx_age >= NS_YAW_STATUS_MS) {
                    y->tx_ms = in->now_ms;
                    encode_dm_cmd(NS_YAW_ESC_ID, 0xFBU, out_tx);
                    return true;
                }
            } else if (y->phase == NS_YAW_PHASE_OFF || tx_age >= NS_YAW_STATUS_MS) {
                y->tx_ms = in->now_ms;
                if (y->phase == NS_YAW_PHASE_OFF) {
                    y->start_ms = in->now_ms;
                    y->phase    = NS_YAW_PHASE_ENABLING;
                }
                encode_dm_cmd(NS_YAW_ESC_ID, 0xFCU, out_tx);
                return true;
            }
        } else if (tx_age >= NS_YAW_STATUS_MS) {
            y->tx_ms = in->now_ms;
            /* When disabled and idle, read PMAX/VMAX/TMAX once to match motor Flash */
            if (y->status_seen && y->motor_state == 0U && y->reg_step < 3U) {
                static const uint8_t k_rids[3] = { 0x15U, 0x16U, 0x17U };
                encode_dm_reg_read(NS_YAW_ESC_ID, k_rids[y->reg_step], out_tx);
                return true;
            }
            if (!y->status_seen || (in->now_ms - y->status_ms) >= NS_YAW_STATUS_MS) {
                encode_dm_poll(NS_YAW_ESC_ID, out_tx);
                return true;
            }
        }
    }
    return false;
}
